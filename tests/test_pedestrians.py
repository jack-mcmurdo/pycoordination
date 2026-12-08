"""Pedestrian replay: one robot and two recorded pedestrians crossing its path.

The robot drives along the x axis. Pedestrian A reaches the robot's path
while the robot is passing and has to stand and wait; pedestrian B crosses
far ahead of the robot and is never stopped. Both must replay their
recorded track: the pose shown is the track's pose at the pedestrian's own
clock, and that clock runs behind the recording by no more than the
dispatch delay (about one control period) plus the time spent standing.
"""

from __future__ import annotations

import asyncio
import math
import pathlib
import time
from typing import AsyncIterator

import pytest

from coordination_oru.metacsp.spatial.pose import Pose, PoseSteering
from coordination_oru.mission import Mission
from coordination_oru.robot_at_critical_section import RobotAtCriticalSection
from coordination_oru.simulation2D.pedestrian_forward_model import PedestrianForwardModel
from coordination_oru.simulation2D.pedestrian_trajectory import PedestrianTrajectory
from coordination_oru.simulation2D.trajectory_envelope_coordinator_simulation_with_pedestrians import (
    TrajectoryEnvelopeCoordinatorSimulationWithPedestrians,
)
from coordination_oru.simulation2D.trajectory_envelope_tracker_pedestrian import (
    TrajectoryEnvelopeTrackerPedestrian,
)

CONTROL_PERIOD_MILLIS = 200
ROBOT, PED_A, PED_B = 1729, 5, 9
ROBOT_FOOTPRINT = ((0.5, 0.2), (0.5, -0.2), (-0.2, -0.2), (-0.2, 0.2))
PEDESTRIAN_FOOTPRINT = tuple(
    (0.375 * math.cos(2.0 * math.pi * i / 10), 0.375 * math.sin(2.0 * math.pi * i / 10)) for i in range(10)
)


def walk_north(x: float, y0: float, y1: float, dt: float, start_time: float) -> PedestrianTrajectory:
    """A pedestrian walking at 1 m/s along +y, one sample every ``dt`` seconds."""
    n = round((y1 - y0) / dt)
    return PedestrianTrajectory.fromSamples(
        (x, y0 + i * dt, math.pi / 2, 0.0, 1.0, start_time + i * dt) for i in range(n + 1)
    )


def closest_first(o1: RobotAtCriticalSection, o2: RobotAtCriticalSection) -> int:
    cs = o1.getCriticalSection()
    return (cs.getTe1Start() - o1.getRobotReport().getPathIndex()) - (
        cs.getTe2Start() - o2.getRobotReport().getPathIndex()
    )


@pytest.fixture
async def tec() -> AsyncIterator[TrajectoryEnvelopeCoordinatorSimulationWithPedestrians]:
    tec = TrajectoryEnvelopeCoordinatorSimulationWithPedestrians(
        CONTROL_PERIOD=CONTROL_PERIOD_MILLIS, TEMPORAL_RESOLUTION=1000.0, MAX_VELOCITY=1.0, MAX_ACCELERATION=1.0
    )
    tec.setupSolver()
    tec.addComparator(closest_first)
    tec.setUseInternalCriticalPoints(False)
    await tec.startInference()
    try:
        yield tec
    finally:
        await tec.stopInference()


def test_trajectory_file(tmp_path: pathlib.Path) -> None:
    file = tmp_path / "person7.txt"
    file.write_text(
        "1.0 2.0 0.5 0.3 0.4 10.0\n"
        "1.3\t2.4\t0.5\t0.6\t0.8\t11.0\n"
        "a broken line\n"
        "2.5 4.0 0.5 0.0 0.0 13.0\n"
    )
    traj = PedestrianTrajectory(file)
    assert traj.size() == 3
    assert traj.getStartTime() == 10.0
    assert traj.getTimeStamps() == [0.0, 1.0, 3.0]
    assert traj.getDTs() == [1.0, 2.0, 0.0]
    assert traj.getSpeeds() == pytest.approx([0.5, 1.0, 0.0])
    assert traj.getDuration() == 3.0
    assert len(traj.getPoseSteeringAsArray()) == 3
    # interpolated between samples, clamped at the ends
    assert traj.getPoseAt(2.0).getX() == pytest.approx(1.9)
    assert traj.getPoseAt(2.0).getY() == pytest.approx(3.2)
    assert traj.getPoseAt(-1.0) == traj.getPose(0)
    assert traj.getPoseAt(99.0) == traj.getPose(2)


def test_forward_model_can_always_stop() -> None:
    fm = PedestrianForwardModel()
    assert fm.canStop(None, None, 3, False)  # type: ignore[arg-type]
    assert fm.getEarliestStoppingPathIndex(None, None) == 0  # type: ignore[arg-type]


@pytest.mark.asyncio
async def test_robot_and_two_pedestrians(tec: TrajectoryEnvelopeCoordinatorSimulationWithPedestrians) -> None:
    # robot: (0, 0) -> (12, 0), a waypoint every 0.25 m; at 1 m/s it is over
    # x = 6 from about 5.7 s to 7.4 s after the start
    robot_path = tuple(PoseSteering(Pose(0.25 * i, 0.0, 0.0), 0.0) for i in range(49))
    tec.setFootprint(ROBOT, *ROBOT_FOOTPRINT)
    tec.placeRobot(ROBOT, robot_path[0].getPose())

    # A walks up x = 6 and would be on the robot's path at about 5.5 s
    trajs = {
        PED_A: walk_north(6.0, -5.1, 3.0, 0.05, start_time=1.0),
        # B crosses x = 10 at about 4 s, long before the robot is there
        PED_B: walk_north(10.0, -2.0, 2.0, 1.0, start_time=2.0),
    }
    for robotID, traj in trajs.items():
        tec.addPedestrian(robotID, traj, PEDESTRIAN_FOOTPRINT)
    assert tec.isUncontrollable(PED_A) and tec.isPedestrian(PED_B) and not tec.isPedestrian(ROBOT)
    assert isinstance(tec.getForwardModel(PED_A), PedestrianForwardModel)

    origin = time.monotonic()
    tec.dispatchPedestrians()
    assert tec.addMissions(Mission(ROBOT, robot_path))

    lag = dict.fromkeys(trajs, 0.0)  # largest delay behind the recording, standing time excluded
    seen: set[int] = set()
    finished: set[int] = set()
    async with asyncio.timeout(40.0):
        while len(finished) < 2 or tec.isDrivingRobot(ROBOT) or ROBOT not in seen:
            if tec.isDrivingRobot(ROBOT):
                seen.add(ROBOT)
            robot_tracker = tec.trackers[ROBOT]
            robot_index = robot_tracker.getRobotReport().getPathIndex()
            for robotID, traj in trajs.items():
                tracker = tec.trackers.get(robotID)
                if not isinstance(tracker, TrajectoryEnvelopeTrackerPedestrian):
                    if robotID in seen:
                        finished.add(robotID)
                    continue
                report = tracker.getRobotReport()
                if report.getPathIndex() < 0:
                    continue
                seen.add(robotID)
                clock = tracker.getPedestrianTime()
                behind = (time.monotonic() - origin) - traj.getStartTime() - tracker.getStoppageTime() - clock
                assert behind > -0.01, f"pedestrian {robotID} is ahead of its recording"
                lag[robotID] = max(lag[robotID], behind)
                if report.getVelocity() > 0.0:
                    # walking: the pose is the recording's at the pedestrian's clock
                    assert report.getPose().distanceTo(traj.getPoseAt(clock)) < 1e-6
                if robot_index >= 0:
                    robot_shape = robot_tracker.getTrajectoryEnvelope().getSpatialEnvelope().footprints[robot_index]
                    shape = tracker.getTrajectoryEnvelope().getSpatialEnvelope().footprints[report.getPathIndex()]
                    assert not robot_shape.intersects(shape), f"robot and pedestrian {robotID} overlap"
            await asyncio.sleep(0.005)

    # dispatched at their start times, give or take the control period
    for robotID, traj in trajs.items():
        dispatched = tec.getPedestrianDispatchTime(robotID)
        assert dispatched is not None and 0.0 <= dispatched - traj.getStartTime() < 0.1
        # the delay behind the recording is the dispatch delay; a stop adds
        # the tracking period in which the pedestrian comes to a halt
        assert lag[robotID] < 2 * CONTROL_PERIOD_MILLIS / 1000.0 + 0.2, f"pedestrian {robotID} lags {lag[robotID]:.2f} s"

    # A stood and waited for the robot (the coordinator may let it move up
    # behind the robot first, which makes two stops); B and the robot never stopped
    assert tec.getRobotStops(PED_A) in (1, 2)
    assert tec.getRobotStoppageTime(PED_A) > 0.5
    assert tec.getRobotStops(PED_B) == 0 and tec.getRobotStoppageTime(PED_B) == 0.0
    assert tec.getRobotStops(ROBOT) == 0
    assert tec.getTotalStoppageTime() == pytest.approx(tec.getRobotStoppageTime(PED_A))

    # everyone is at the end of its path
    assert tec.getRobotReport(ROBOT).getPose().distanceTo(robot_path[-1].getPose()) < 0.05
    for robotID, traj in trajs.items():
        assert tec.getRobotReport(robotID).getPose().distanceTo(traj.getPose(traj.size() - 1)) < 1e-6
