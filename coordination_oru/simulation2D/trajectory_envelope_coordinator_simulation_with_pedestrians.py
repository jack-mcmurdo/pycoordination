"""``TrajectoryEnvelopeCoordinatorSimulationWithPedestrians``: robots among
replayed pedestrians.

Ported from Java's class of the same name (branch
``uncontrollable-robots-pedestrians``). A robot id that has a
``PedestrianTrajectory`` gets a ``TrajectoryEnvelopeTrackerPedestrian``,
which replays the recorded track; every other id gets the RK4 tracker.

Java left the set-up of a pedestrian and its timed dispatch to the
experiment's ``main`` (``MultiplePedestriansAndRobot``); here they are two
calls:

* ``addPedestrian(id, trajectory, footprint)`` does what Java's ``main``
  did per pedestrian: footprint, uncontrollable agent,
  ``PedestrianForwardModel``, the trajectory;
* ``dispatchPedestrians()`` starts the clock: each pedestrian is placed at
  its first pose and sent on its way when its track's start time comes.
  Java truncated the start time to whole seconds; here it is used as is.

A pedestrian is an uncontrollable agent, not an obstacle: it is given
critical points like any robot and stops for them (the time it stands is
its stoppage time), but pedestrians are not coordinated with each other.
"""

from __future__ import annotations

import asyncio
import time
from typing import TYPE_CHECKING

from coordination_oru.abstract_trajectory_envelope_tracker import (
    AbstractTrajectoryEnvelopeTracker,
)
from coordination_oru.mission import Mission
from coordination_oru.simulation2D.pedestrian_forward_model import PedestrianForwardModel
from coordination_oru.simulation2D.pedestrian_trajectory import PedestrianTrajectory
from coordination_oru.simulation2D.trajectory_envelope_coordinator_simulation import (
    TrajectoryEnvelopeCoordinatorSimulation,
)
from coordination_oru.simulation2D.trajectory_envelope_tracker_pedestrian import (
    TrajectoryEnvelopeTrackerPedestrian,
)
from coordination_oru.util.logging import get_logger

if TYPE_CHECKING:
    from coordination_oru.metacsp.spatial.trajectory_envelope import TrajectoryEnvelope
    from coordination_oru.tracking_callback import TrackingCallback

log = get_logger(__name__)


class TrajectoryEnvelopeCoordinatorSimulationWithPedestrians(TrajectoryEnvelopeCoordinatorSimulation):
    def __init__(
        self,
        CONTROL_PERIOD: int = 1000,
        TEMPORAL_RESOLUTION: float = 1000.0,
        MAX_VELOCITY: float = 10.0,
        MAX_ACCELERATION: float = 1.0,
        DEFAULT_ROBOT_TRACKING_PERIOD: int = 30,
    ) -> None:
        super().__init__(CONTROL_PERIOD, TEMPORAL_RESOLUTION, MAX_VELOCITY, MAX_ACCELERATION, DEFAULT_ROBOT_TRACKING_PERIOD)
        self.pedestrianTrajectoryMap: dict[int, PedestrianTrajectory] = {}
        self._pedestrianDispatchTasks: dict[int, asyncio.Task[None]] = {}
        self._pedestrianDispatchTimes: dict[int, float] = {}

    # ------------------------------------------------------------- pedestrians

    def addPedestrianTrajectory(self, robotID: int, traj: PedestrianTrajectory) -> None:
        """Robot ``robotID`` replays ``traj``: its missions get the pedestrian tracker."""
        self.pedestrianTrajectoryMap[robotID] = traj

    def addPedestrian(
        self, robotID: int, traj: PedestrianTrajectory, footprint: tuple[tuple[float, float], ...] | None = None
    ) -> None:
        """Set ``robotID`` up as a replayed pedestrian: an uncontrollable agent
        with the ``PedestrianForwardModel`` and, if given, its own footprint."""
        if footprint is not None:
            self.setFootprint(robotID, *footprint)
        self.addUncontrollableRobots(robotID)
        self.setForwardModel(robotID, PedestrianForwardModel())
        self.addPedestrianTrajectory(robotID, traj)

    def isPedestrian(self, robotID: int) -> bool:
        return robotID in self.pedestrianTrajectoryMap

    def getPedestrianTrajectory(self, robotID: int) -> PedestrianTrajectory:
        return self.pedestrianTrajectoryMap[robotID]

    def getNewTracker(self, te: "TrajectoryEnvelope", cb: "TrackingCallback") -> AbstractTrajectoryEnvelopeTracker:
        robotID = te.getRobotID()
        traj = self.pedestrianTrajectoryMap.get(robotID)
        if traj is None:
            return super().getNewTracker(te, cb)
        return TrajectoryEnvelopeTrackerPedestrian(
            te, self.getRobotTrackingPeriodInMillis(robotID), self.TEMPORAL_RESOLUTION, self, cb, traj
        )

    # ---------------------------------------------------------------- dispatch

    def dispatchPedestrians(self, *robotIDs: int) -> None:
        """Start the pedestrians' clock now. Each pedestrian (all of them, or
        the given ids) is placed at its first pose when its track's start
        time has passed, counted from this call, and its mission is added as
        soon as the coordinator takes it. Must be called on the event loop."""
        origin = time.monotonic()
        for robotID in robotIDs or tuple(self.pedestrianTrajectoryMap):
            if robotID in self._pedestrianDispatchTasks:
                continue
            self._pedestrianDispatchTasks[robotID] = asyncio.create_task(
                self._dispatchPedestrian(robotID, origin), name=f"pedestrian-dispatch-Robot{robotID}"
            )

    async def _dispatchPedestrian(self, robotID: int, origin: float) -> None:
        traj = self.pedestrianTrajectoryMap[robotID]
        delay = origin + traj.getStartTime() - time.monotonic()
        if delay > 0.0:
            await asyncio.sleep(delay)
        if traj.size() < 2:
            # seen once: nothing to replay
            log.warning("pedestrian_without_track", robotID=robotID)
        else:
            self.placeRobot(robotID, traj.getPose(0))
            mission = Mission(robotID, traj.getPoseSteeringAsArray())
            while not self.addMissions(mission):
                await asyncio.sleep(0.01)
        self._pedestrianDispatchTimes[robotID] = time.monotonic() - origin
        log.info("pedestrian_dispatched", robotID=robotID, startTime=traj.getStartTime())

    def getPedestrianDispatchTime(self, robotID: int) -> float | None:
        """Seconds from ``dispatchPedestrians`` to the moment the pedestrian's
        mission was handed to the coordinator; None while it has not been."""
        return self._pedestrianDispatchTimes.get(robotID)

    def allPedestriansDispatched(self) -> bool:
        return len(self._pedestrianDispatchTimes) == len(self._pedestrianDispatchTasks)

    def cancelPedestrianDispatch(self) -> None:
        """Pedestrians not yet dispatched never appear."""
        for task in self._pedestrianDispatchTasks.values():
            task.cancel()

    async def stopInference(self) -> None:
        self.cancelPedestrianDispatch()
        await super().stopInference()
