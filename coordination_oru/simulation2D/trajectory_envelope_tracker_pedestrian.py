"""``TrajectoryEnvelopeTrackerPedestrian``: replays a recorded pedestrian track.

Ported from Java's ``TrajectoryEnvelopeTrackerPedestrian`` (branch
``uncontrollable-robots-pedestrians``). The envelope's path is the track's
poses, one waypoint per sample, so a path index is a sample index.

The pedestrian's own clock is the tracking time minus the time it has spent
stopped. Every tracking period the pose is read from the track at that
clock, interpolated between the two samples around it. A critical point
stops the pedestrian on the spot once it has walked as far as that
waypoint; while it stands, its clock stands too, so on release it walks on
from where it stopped. The stop and yield rules are Java's:

* a critical point is accepted only if it lies strictly ahead of the current
  path index and not behind the distance already walked;
* the stop takes one period to register (speed set to zero), the next
  period is the first one counted as stoppage;
* a stop is counted when the pedestrian resumes.

As in the RK4 tracker of this port, simulated network delay and packet loss
on reports are not modelled.
"""

from __future__ import annotations

import asyncio
import time
from typing import TYPE_CHECKING

from coordination_oru.abstract_trajectory_envelope_tracker import (
    AbstractTrajectoryEnvelopeTracker,
)
from coordination_oru.robot_report import RobotReport
from coordination_oru.simulation2D.pedestrian_trajectory import PedestrianTrajectory
from coordination_oru.tracking_callback import TrackingCallback
from coordination_oru.util.logging import get_logger

if TYPE_CHECKING:
    from coordination_oru.abstract_trajectory_envelope_coordinator import (
        AbstractTrajectoryEnvelopeCoordinator,
    )
    from coordination_oru.metacsp.spatial.trajectory_envelope import TrajectoryEnvelope

log = get_logger(__name__)

WAIT_AMOUNT_AT_END_MILLIS = 3000


class TrajectoryEnvelopeTrackerPedestrian(AbstractTrajectoryEnvelopeTracker):
    def __init__(
        self,
        te: "TrajectoryEnvelope",
        timeStep: int,
        temporalResolution: float,
        tec: "AbstractTrajectoryEnvelopeCoordinator",
        cb: TrackingCallback | None,
        pedestrianTraj: PedestrianTrajectory,
    ) -> None:
        self.pedestrianTraj = pedestrianTraj
        self.currentPose = pedestrianTraj.getPose(0)
        self.currentPathIndex = 0
        self.currentSpeed = 0.0
        self.elapsedTrackingTime = 0.0
        self.stoppageTime = 0.0
        self.stops = 0
        self._run_task: asyncio.Task[None] | None = None
        # As in the RK4 tracker: the base constructor schedules the monitor
        # task but nothing runs before this constructor returns.
        super().__init__(te, temporalResolution, tec, timeStep, cb)
        self._precompute()

    def _precompute(self) -> None:
        poses = self.traj.getPose()
        # _distanceTo[i]: path length from waypoint 0 to waypoint i
        self._distanceTo = [0.0]
        for a, b in zip(poses, poses[1:]):
            self._distanceTo.append(self._distanceTo[-1] + a.distanceTo(b))
        self.totalDistance = self._distanceTo[-1]
        self.positionToStop = self.totalDistance

    def onTrajectoryEnvelopeUpdate(self) -> None:
        self._precompute()

    # ---------------------------------------------------------------- distances

    def computeDistance(self, startIndex: int, endIndex: int) -> float:
        last = len(self._distanceTo) - 1
        return self._distanceTo[min(max(endIndex, startIndex), last)] - self._distanceTo[min(startIndex, last)]

    def computeCurrentDistanceFromStart(self) -> float:
        return self._distanceTo[self.currentPathIndex]

    # ----------------------------------------------------------- critical point

    def setCriticalPoint(self, criticalPointToSet: int) -> None:
        if self.criticalPoint == criticalPointToSet:
            return
        current_path_index = self.getRobotReport().getPathIndex()
        if criticalPointToSet != -1 and criticalPointToSet > current_path_index:
            position_to_stop = self.computeDistance(0, criticalPointToSet)
            if position_to_stop < self.computeCurrentDistanceFromStart():
                log.warning(
                    "ignored_late_critical_point",
                    robotID=self.te.getRobotID(),
                    criticalPoint=criticalPointToSet,
                    pathIndex=current_path_index,
                )
                return
            self.criticalPoint = criticalPointToSet
            self.positionToStop = position_to_stop
        elif criticalPointToSet != -1:
            log.warning(
                "ignored_late_critical_point",
                robotID=self.te.getRobotID(),
                criticalPoint=criticalPointToSet,
                pathIndex=current_path_index,
            )
        else:
            self.criticalPoint = -1
            self.positionToStop = self.computeDistance(0, len(self._distanceTo) - 1)

    def setCriticalPointWithCounter(self, criticalPointToSet: int, externalCPCounter: int) -> None:
        # As in the RK4 tracker: the first delivered critical point is what
        # lets tracking start.
        super().setCriticalPointWithCounter(criticalPointToSet, externalCPCounter)
        if not self.canStartTracking():
            self.setCanStartTracking()

    # -------------------------------------------------------------------- state

    def getRobotReport(self) -> RobotReport:
        if self._run_task is None or self._run_task.done():
            # not walking (yet, or any more): Java reports the first pose at index -1
            return RobotReport(self.te.getRobotID(), self.traj.getPose()[0], -1, 0.0, 0.0, -1)
        return RobotReport(
            self.te.getRobotID(),
            self.currentPose,
            self.currentPathIndex,
            self.currentSpeed,
            self.computeCurrentDistanceFromStart(),
            self.criticalPoint,
        )

    def getCurrentTimeInMillis(self) -> int:
        return self.tec.getCurrentTimeInMillis()

    def getStoppageTime(self) -> float:
        return self.stoppageTime

    def getStops(self) -> int:
        return self.stops

    def getElapsedTrackingTime(self) -> float:
        return self.elapsedTrackingTime

    def getPedestrianTime(self) -> float:
        """The pedestrian's own clock: seconds of its track replayed so far."""
        return self.elapsedTrackingTime - self.stoppageTime

    def updatePedestrianState(self, stopping: bool) -> None:
        traj = self.pedestrianTraj
        time_passed = self.getPedestrianTime()
        if time_passed < traj.getTimeStamp(0) or stopping:
            self.currentSpeed = 0.0
            return

        # the last sample at or before time_passed (samples are replayed in order)
        index = self.currentPathIndex
        while index + 1 < traj.size() and traj.getTimeStamp(index + 1) < time_passed:
            index += 1
        self.currentPathIndex = index
        self.currentSpeed = traj.getSpeed(index)

        if index == traj.size() - 1:  # the track is over
            self.currentPose = traj.getPose(index)
            return

        span = traj.getTimeStamp(index + 1) - traj.getTimeStamp(index)
        ratio = (time_passed - traj.getTimeStamp(index)) / span if span > 0.0 else 0.0
        self.currentPose = traj.getPose(index).interpolate(traj.getPose(index + 1), ratio)

    # ---------------------------------------------------------------- main loop

    def startTracking(self) -> None:
        self._run_task = asyncio.create_task(self._run(), name=f"pedestrian-Robot{self.te.getRobotID()}")

    async def _run(self) -> None:
        self.elapsedTrackingTime = self.pedestrianTraj.getTimeStamp(0)
        at_cp = False

        while True:
            skip_integration = False
            if self.computeCurrentDistanceFromStart() >= self.positionToStop and self.currentSpeed == 0.0:
                if self.criticalPoint == -1 and not at_cp:
                    # at the end of the track
                    self.currentPose = self.pedestrianTraj.getPose(self.pedestrianTraj.size() - 1)
                    self.currentPathIndex = self.pedestrianTraj.size() - 1
                    self.onPositionUpdate()
                    break
                at_cp = True
                skip_integration = True

            time_start = time.monotonic()

            if not skip_integration:
                if at_cp:
                    # resuming from the critical point: that was one stop
                    self.stops += 1
                    at_cp = False
                stopping = self.computeCurrentDistanceFromStart() >= self.positionToStop
                self.updatePedestrianState(stopping)

            self.onPositionUpdate()

            await asyncio.sleep(self.trackingPeriodInMillis / 1000.0)

            delta_time = time.monotonic() - time_start
            self.elapsedTrackingTime += delta_time
            # a period spent standing at the critical point is stoppage time
            if skip_integration:
                self.stoppageTime += delta_time

        # Keep reporting the final waypoint until the monitor has seen it.
        await asyncio.sleep(WAIT_AMOUNT_AT_END_MILLIS / 1000.0)

    def cancel(self) -> None:
        super().cancel()
        if self._run_task is not None:
            self._run_task.cancel()
