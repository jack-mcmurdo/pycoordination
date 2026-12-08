"""Uncontrollable agents: port of Java's ``MinimalExampleWithUncontrollableAgents``.

Six robots with non-sequential ids drive Reeds-Shepp paths back and forth
between random cells of a grid; three of them (22, 7, 1) are uncontrollable.
As in Java, each robot gets its next mission as soon as it is idle. No
critical section may ever exist between two uncontrollable agents, while
every pair with a controllable robot is still coordinated.

Unlike the Java example, the random footprints are at most 1 m in radius
(Java: 2 m) so that two robots in neighbouring grid cells never overlap and
the collision check below is meaningful.
"""

from __future__ import annotations

import asyncio
import math
import random

import pytest

from coordination_oru.metacsp.spatial.pose import Pose, PoseSteering
from coordination_oru.mission import Mission
from coordination_oru.motionplanning import reeds_shepp
from coordination_oru.robot_at_critical_section import RobotAtCriticalSection
from coordination_oru.simulation2D.trajectory_envelope_coordinator_simulation import (
    TrajectoryEnvelopeCoordinatorSimulation,
)
from coordination_oru.trajectory_envelope_tracker_dummy import (
    TrajectoryEnvelopeTrackerDummy,
)

pytestmark = pytest.mark.asyncio

ROBOT_IDS = (22, 7, 54, 13, 1, 14)
UNCONTROLLABLE = (22, 7, 1)
MAX_ACCEL = 1.0
MAX_VEL = 4.0
MIN_ROBOT_RADIUS = 0.2
MAX_ROBOT_RADIUS = 1.0
CELL = 3.0
TURNING_RADIUS = 4.0
DISTANCE_BETWEEN_PATH_POINTS = 0.5


def make_random_footprint(rand: random.Random) -> tuple[tuple[float, float], ...]:
    """A random polygon around the origin with 3 to 6 vertices (Java's
    ``makeRandomFootprint``)."""
    verts = 3 + rand.randrange(4)
    angle_step = 2.0 * math.pi / verts
    coords = []
    for i in range(verts):
        angle = angle_step * i + (rand.random() - 0.5) * angle_step * 0.25
        radius = MIN_ROBOT_RADIUS + rand.random() * (MAX_ROBOT_RADIUS - MIN_ROBOT_RADIUS)
        coords.append((math.cos(angle) * radius, math.sin(angle) * radius))
    return tuple(coords)


def make_random_start_goal_pair(rand: random.Random, taken: set[tuple[int, int]]) -> tuple[Pose, Pose]:
    """Two poses in free cells of the grid (Java's ``makeRandomStartGoalPair``)."""
    poses = []
    for _ in range(2):
        cell = (rand.randrange(len(ROBOT_IDS)), rand.randrange(len(ROBOT_IDS)))
        while cell in taken:
            cell = (rand.randrange(len(ROBOT_IDS)), rand.randrange(len(ROBOT_IDS)))
        taken.add(cell)
        poses.append(Pose(cell[0] * CELL, cell[1] * CELL, 2.0 * math.pi * rand.random()))
    return poses[0], poses[1]


def plan(start: Pose, goal: Pose) -> tuple[PoseSteering, ...]:
    q0 = (start.getX(), start.getY(), start.getTheta())
    q1 = (goal.getX(), goal.getY(), goal.getTheta())
    rs_path = reeds_shepp.solve(q0, q1, TURNING_RADIUS)
    samples = reeds_shepp.sample_path(q0, rs_path, TURNING_RADIUS, DISTANCE_BETWEEN_PATH_POINTS)
    return tuple(PoseSteering(Pose(x, y, theta), 0.0) for x, y, theta, _ in samples)


def closest_first(o1: RobotAtCriticalSection, o2: RobotAtCriticalSection) -> int:
    cs = o1.getCriticalSection()
    return (cs.getTe1Start() - o1.getRobotReport().getPathIndex()) - (
        cs.getTe2Start() - o2.getRobotReport().getPathIndex()
    )


async def watch(tec: TrajectoryEnvelopeCoordinatorSimulation, stop: asyncio.Event, seen: set[frozenset[int]]) -> None:
    """Every tick: record the robot pairs that share a critical section, and
    check that no pair with a controllable robot overlaps."""
    while not stop.is_set():
        for cs in list(tec.allCriticalSections):
            seen.add(frozenset((cs.getTe1().getRobotID(), cs.getTe2().getRobotID())))
        driving = [
            (robotID, tracker)
            for robotID, tracker in tec.trackers.items()
            if not isinstance(tracker, TrajectoryEnvelopeTrackerDummy)
        ]
        for i, (id_a, tracker_a) in enumerate(driving):
            index_a = tracker_a.getRobotReport().getPathIndex()
            if index_a < 0:
                continue
            shape_a = tracker_a.getTrajectoryEnvelope().getSpatialEnvelope().footprints[index_a]
            for id_b, tracker_b in driving[i + 1 :]:
                if tec.isUncontrollable(id_a) and tec.isUncontrollable(id_b):
                    continue
                index_b = tracker_b.getRobotReport().getPathIndex()
                if index_b < 0:
                    continue
                shape_b = tracker_b.getTrajectoryEnvelope().getSpatialEnvelope().footprints[index_b]
                assert not shape_a.intersects(shape_b), f"robots {id_a} and {id_b} overlap"
        await asyncio.sleep(0.002)


async def test_uncontrollable_set(coordinator: TrajectoryEnvelopeCoordinatorSimulation) -> None:
    coordinator.addUncontrollableRobots(22, 7, 1)
    assert [coordinator.isUncontrollable(robotID) for robotID in (22, 7, 1, 54)] == [True, True, True, False]
    coordinator.removeUncontrollableRobots(7)
    assert not coordinator.isUncontrollable(7) and coordinator.isUncontrollable(22)
    coordinator.resetUncontrollableRobots()
    assert not coordinator.isUncontrollable(22)


async def test_no_critical_sections_between_uncontrollable_agents(
    coordinator: TrajectoryEnvelopeCoordinatorSimulation,
) -> None:
    rand = random.Random(4)
    tec = coordinator
    tec.addComparator(closest_first)
    tec.setBreakDeadlocks(True, False, False)
    tec.addUncontrollableRobots(*UNCONTROLLABLE)

    taken: set[tuple[int, int]] = set()
    paths: dict[int, tuple[PoseSteering, ...]] = {}
    for robotID in ROBOT_IDS:
        tec.setFootprint(robotID, *make_random_footprint(rand))
        tec.setRobotMaxVelocity(robotID, MAX_VEL)
        tec.setRobotMaxAcceleration(robotID, MAX_ACCEL)
        start, goal = make_random_start_goal_pair(rand, taken)
        tec.placeRobot(robotID, start)
        paths[robotID] = plan(start, goal)

    # one dispatcher per robot: the next mission (forward, back, forward, ...)
    # goes out as soon as the robot is idle
    done = dict.fromkeys(ROBOT_IDS, 0)

    async def dispatch(robotID: int) -> None:
        legs = (paths[robotID], tuple(reversed(paths[robotID])))
        sent = 0
        while True:
            if tec.isFree(robotID):
                done[robotID] = sent
                if tec.addMissions(Mission(robotID, legs[sent % 2])):
                    sent += 1
            await asyncio.sleep(0.01)

    seen: set[frozenset[int]] = set()
    stop = asyncio.Event()
    monitor = asyncio.create_task(watch(tec, stop, seen))
    dispatchers = [asyncio.create_task(dispatch(robotID)) for robotID in ROBOT_IDS]
    try:
        # until every robot has driven there and back
        async with asyncio.timeout(120.0):
            while min(done.values()) < 2:
                assert not monitor.done(), "the monitor stopped"
                await asyncio.sleep(0.05)
    finally:
        for task in dispatchers:
            task.cancel()
        stop.set()
        await monitor

    uncontrollable_pairs = [pair for pair in seen if all(tec.isUncontrollable(robotID) for robotID in pair)]
    assert not uncontrollable_pairs, f"critical sections between uncontrollable agents: {uncontrollable_pairs}"
    assert any(not all(tec.isUncontrollable(robotID) for robotID in pair) for pair in seen), (
        "the scenario has no critical section with a controllable robot"
    )
