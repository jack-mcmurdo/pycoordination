"""``PedestrianForwardModel``: a pedestrian can stop where it stands.

Ported from Java's ``PedestrianForwardModel``: ``canStop`` is always true
and the earliest stopping path index is 0, so the coordinator treats a
pedestrian as able to yield before any critical section it has not entered.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from coordination_oru.forward_model import ForwardModel

if TYPE_CHECKING:
    from coordination_oru.metacsp.spatial.trajectory_envelope import TrajectoryEnvelope
    from coordination_oru.robot_report import RobotReport


class PedestrianForwardModel(ForwardModel):
    def canStop(
        self, te: "TrajectoryEnvelope", currentState: "RobotReport", targetPathIndex: int, useVelocity: bool
    ) -> bool:
        del te, currentState, targetPathIndex, useVelocity
        return True

    def getEarliestStoppingPathIndex(self, te: "TrajectoryEnvelope", currentState: "RobotReport") -> int:
        del te, currentState
        return 0
