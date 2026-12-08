"""``PedestrianTrajectory``: a recorded pedestrian track, one timed pose per sample.

Ported from Java's ``PedestrianTrajectory`` (branch
``uncontrollable-robots-pedestrians``). A track file has one sample per line,

    x y theta u v timestamp

separated by spaces or tabs: the pose, the velocity components (m/s) and the
time in seconds. Lines with another number of fields are skipped, as in
Java. Timestamps are stored relative to the first sample; the first
sample's own time is the track's start time.
"""

from __future__ import annotations

import math
import pathlib
from typing import Iterable

from coordination_oru.metacsp.spatial.pose import Pose, PoseSteering
from coordination_oru.util.logging import get_logger

log = get_logger(__name__)


class PedestrianTrajectory:
    def __init__(self, fileName: str | pathlib.Path | None = None) -> None:
        self.poses: list[Pose] = []
        self.speeds: list[float] = []
        self.timeStamps: list[float] = []
        self.dts: list[float] = []
        self.us: list[float] = []
        self.vs: list[float] = []
        self.startTime = 0.0
        if fileName is not None:
            with pathlib.Path(fileName).open() as f:
                self._load(f, str(fileName))

    @classmethod
    def fromSamples(
        cls, samples: Iterable[tuple[float, float, float, float, float, float]]
    ) -> "PedestrianTrajectory":
        """Build a track from ``(x, y, theta, u, v, timestamp)`` tuples."""
        traj = cls()
        traj._load((" ".join(repr(float(v)) for v in sample) for sample in samples), "samples")
        return traj

    def _load(self, lines: Iterable[str], source: str) -> None:
        for line in lines:
            fields = line.split()
            if len(fields) != 6:
                if fields:
                    log.warning("skipped_pedestrian_line", source=source, fields=len(fields))
                continue
            x, y, theta, u, v, t = (float(value) for value in fields)
            self.poses.append(Pose(x, y, theta))
            self.us.append(u)
            self.vs.append(v)
            self.speeds.append(math.hypot(u, v))
            self.timeStamps.append(t)
        if not self.poses:
            raise ValueError(f"no pedestrian samples parsed from {source}")
        self.startTime = self.timeStamps[0]
        self.timeStamps = [t - self.startTime for t in self.timeStamps]
        self.dts = [b - a for a, b in zip(self.timeStamps, self.timeStamps[1:])] + [0.0]

    # ---------------------------------------------------------------- getters

    def getStartTime(self) -> float:
        """Time of the first sample, in the file's clock (seconds)."""
        return self.startTime

    def getDuration(self) -> float:
        """Seconds from the first to the last sample."""
        return self.timeStamps[-1]

    def size(self) -> int:
        return len(self.poses)

    def getPoses(self) -> list[Pose]:
        return self.poses

    def getPose(self, index: int) -> Pose:
        return self.poses[index]

    def getTimeStamps(self) -> list[float]:
        return self.timeStamps

    def getTimeStamp(self, index: int) -> float:
        """Seconds from the first sample to sample ``index``."""
        return self.timeStamps[index]

    def getDTs(self) -> list[float]:
        return self.dts

    def getDT(self, index: int) -> float:
        return self.dts[index]

    def getSpeeds(self) -> list[float]:
        return self.speeds

    def getSpeed(self, index: int) -> float:
        return self.speeds[index]

    def getUs(self) -> list[float]:
        return self.us

    def getU(self, index: int) -> float:
        return self.us[index]

    def getVs(self) -> list[float]:
        return self.vs

    def getV(self, index: int) -> float:
        return self.vs[index]

    def getPoseSteeringAsArray(self) -> tuple[PoseSteering, ...]:
        """The poses as a path, one waypoint per sample, for a ``Mission``."""
        return tuple(PoseSteering(pose, 0.0) for pose in self.poses)

    def getPoseAt(self, time_: float) -> Pose:
        """The pose ``time_`` seconds after the first sample, interpolated
        between the two samples around it (clamped to the track's ends)."""
        if time_ <= 0.0:
            return self.poses[0]
        if time_ >= self.timeStamps[-1]:
            return self.poses[-1]
        index = 0
        while self.timeStamps[index + 1] < time_:
            index += 1
        span = self.timeStamps[index + 1] - self.timeStamps[index]
        ratio = (time_ - self.timeStamps[index]) / span if span > 0.0 else 0.0
        return self.poses[index].interpolate(self.poses[index + 1], ratio)
