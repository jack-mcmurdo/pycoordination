"""Stoppage metrics: ``getRobotStoppageTime`` / ``getRobotStops`` /
``getElapsedTrackingTime`` / ``getTotalStoppageTime``.

A robot is forced to wait behind a parked one; the wait is timed from the
outside (first report at rest until first report moving again) and compared
with what the tracker accounted for.
"""

from __future__ import annotations

import asyncio

import pytest

from coordination_oru.mission import Mission
from coordination_oru.simulation2D.trajectory_envelope_coordinator_simulation import (
    TrajectoryEnvelopeCoordinatorSimulation,
)
from coordination_oru.trajectory_envelope_tracker_dummy import TrajectoryEnvelopeTrackerDummy
from tests.conftest import wait_until_idle
from tests.paths import line_path

CONTROL_PERIOD_S = 0.1
HOLD_S = 1.0


async def _until(predicate, timeout: float = 20.0) -> float:
    loop = asyncio.get_running_loop()
    deadline = loop.time() + timeout
    while not predicate():
        assert loop.time() < deadline, "condition not reached in time"
        await asyncio.sleep(0.002)
    return loop.time()


@pytest.mark.asyncio
async def test_forced_wait_is_reported_as_one_stop(footprint: tuple[tuple[float, float], ...]) -> None:
    tec = TrajectoryEnvelopeCoordinatorSimulation(
        CONTROL_PERIOD=int(CONTROL_PERIOD_S * 1000), MAX_VELOCITY=1.5, MAX_ACCELERATION=1.0
    )
    tec.setupSolver()
    tec.setUseInternalCriticalPoints(False)
    await tec.startInference()
    try:
        for robotID in (1, 2):
            tec.setFootprint(robotID, *footprint)

        # Robot 2 is parked on robot 1's path and leaves sideways later.
        path_1 = line_path(0.0, 0.0, 12.0, 0.0, step=0.25)
        path_2 = line_path(8.0, 0.0, 8.0, 6.0, step=0.25)
        tec.placeRobot(1, path_1[0].getPose())
        tec.placeRobot(2, path_2[0].getPose())

        assert tec.getRobotStoppageTime(1) == 0.0
        assert tec.getRobotStops(1) == 0
        assert tec.getRobotStoppageTime(99) == 0.0  # unknown robot
        assert tec.getRobotStops(99) == 0

        assert tec.addMissions(Mission(1, path_1))

        def velocity() -> float:
            return tec.getRobotReport(1).getVelocity()

        await _until(lambda: velocity() > 0.5)
        stopped_at = await _until(lambda: velocity() <= 0.0)
        assert tec.getRobotStops(1) == 0  # a stop counts when the robot resumes

        await asyncio.sleep(HOLD_S)
        assert tec.addMissions(Mission(2, path_2))
        resumed_at = await _until(lambda: velocity() > 0.0)
        waited = resumed_at - stopped_at
        assert waited >= HOLD_S

        assert tec.getRobotStops(1) == 1
        assert tec.getRobotStoppageTime(1) == pytest.approx(waited, abs=CONTROL_PERIOD_S)
        assert tec.getElapsedTrackingTime(1) > tec.getRobotStoppageTime(1)

        await wait_until_idle(tec, timeout=30.0)

        # Both missions are over: the trackers are parking trackers again,
        # and the metrics of the finished missions are still there.
        assert isinstance(tec.trackers[1], TrajectoryEnvelopeTrackerDummy)
        assert tec.getRobotStops(1) == 1
        assert tec.getRobotStoppageTime(1) == pytest.approx(waited, abs=CONTROL_PERIOD_S)
        assert tec.getRobotStops(2) == 0
        assert tec.getRobotStoppageTime(2) == 0.0
        assert tec.getElapsedTrackingTime(2) > 0.0
        assert tec.getTotalStoppageTime() == pytest.approx(tec.getRobotStoppageTime(1))
    finally:
        await tec.stopInference()
