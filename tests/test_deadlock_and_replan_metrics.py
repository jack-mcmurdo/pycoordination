"""Deadlock and replan metrics: the distinct-deadlock counter and the time
spent replanning."""

from __future__ import annotations

import time

import pytest

from coordination_oru.dependency import Dependency
from coordination_oru.metacsp.spatial.pose import Pose
from coordination_oru.motionplanning.abstract_motion_planner import AbstractMotionPlanner
from coordination_oru.robot_report import RobotReport
from coordination_oru.simulation2D.trajectory_envelope_coordinator_simulation import (
    TrajectoryEnvelopeCoordinatorSimulation,
)
from coordination_oru.trajectory_envelope_coordinator import _cycleKey
from coordination_oru.util.geometry import footprint_coords
from tests.paths import two_robot_cross


class _FakeTracker:
    def __init__(self, rr: RobotReport) -> None:
        self._rr = rr

    def getLastRobotReport(self) -> RobotReport:
        return self._rr


def _two_agent_deadlock() -> tuple[TrajectoryEnvelopeCoordinatorSimulation, _FakeTracker, _FakeTracker]:
    """Two robots waiting for each other, both at rest at their communicated
    critical points: a nonlive 2-cycle that is a deadlock."""
    tec = TrajectoryEnvelopeCoordinatorSimulation()
    tec.setupSolver()
    fp = footprint_coords(1.0, 0.6)
    tec.setFootprint(1, *fp)
    tec.setFootprint(2, *fp)
    path_a, path_b = two_robot_cross()
    te1 = tec.solver.createEnvelopeNoParking(1, path_a, "Driving", tec.getFootprint(1))
    te2 = tec.solver.createEnvelopeNoParking(2, path_b, "Driving", tec.getFootprint(2))
    tec.currentDependencies = {
        1: Dependency(te1, te2, waitingPoint=5, thresholdPoint=10),
        2: Dependency(te2, te1, waitingPoint=3, thresholdPoint=20),
    }
    tracker1 = _FakeTracker(RobotReport(1, Pose(0.0, 0.0, 0.0), 5, 0.0, 0.0, 5))
    tracker2 = _FakeTracker(RobotReport(2, Pose(1.0, 1.0, 0.0), 3, 0.0, 0.0, 3))
    tec.trackers = {1: tracker1, 2: tracker2}
    tec.communicatedCPs = {tracker1: (5, 0), tracker2: (3, 0)}
    return tec, tracker1, tracker2


def test_deadlock_held_for_five_control_periods_counts_once() -> None:
    tec, tracker1, _ = _two_agent_deadlock()
    callback_calls = 0

    def on_deadlock() -> None:
        nonlocal callback_calls
        callback_calls += 1

    tec.setDeadlockedCallback(on_deadlock)
    assert tec.getDeadlocksCounter() == 0

    # isDeadlocked() is what every control period ends with.
    for _ in range(5):
        assert tec.isDeadlocked() is True
    assert callback_calls == 5  # the callback repeats every period ...
    assert tec.getDeadlocksCounter() == 1  # ... the counter does not

    # Polling in between (a viewer does) changes nothing.
    assert tec.computeIsDeadlocked() is True
    assert tec.getDeadlocksCounter() == 1

    # The deadlock dissolves (robot 1 moves again) and later forms anew:
    # that is a second deadlock.
    stopped = tracker1._rr
    tracker1._rr = RobotReport(1, Pose(0.0, 0.0, 0.0), 2, 0.4, 0.0, 5)
    assert tec.isDeadlocked() is False
    assert tec.getDeadlocksCounter() == 1
    tracker1._rr = stopped
    for _ in range(3):
        assert tec.isDeadlocked() is True
    assert tec.getDeadlocksCounter() == 2


def test_cycle_key_ignores_the_starting_robot() -> None:
    assert _cycleKey([7, 3, 5]) == _cycleKey([3, 5, 7]) == _cycleKey([5, 7, 3]) == (3, 5, 7)
    assert _cycleKey([3, 7, 5]) != _cycleKey([3, 5, 7])  # the other direction is another cycle


@pytest.mark.asyncio
async def test_replanning_time_covers_the_planner_call(
    coordinator: TrajectoryEnvelopeCoordinatorSimulation, footprint: tuple[tuple[float, float], ...]
) -> None:
    class _SlowFailingPlanner(AbstractMotionPlanner):
        def doPlanning(self) -> bool:
            time.sleep(0.3)
            return False

    coordinator.setFootprint(1, *footprint)
    path_a, _ = two_robot_cross()
    te1 = coordinator.solver.createEnvelopeNoParking(1, path_a, "Driving", coordinator.getFootprint(1))
    coordinator.setMotionPlanner(1, _SlowFailingPlanner())
    assert coordinator.getReplanningTime() == 0.0

    for attempt in (1, 2):
        coordinator.replanningStoppingPoints[1] = Dependency(te1, None, 5, 0)
        assert await coordinator.rePlanPath({1}, {1}) is False
        assert coordinator.replanningTrialsCounter == attempt
        assert coordinator.successfulReplanningTrialsCounter == 0
        assert coordinator.getReplanningTime() == pytest.approx(0.3 * attempt, abs=0.1 * attempt)
