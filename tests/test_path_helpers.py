"""Path helpers: the comma-separated path format and resampling."""

from __future__ import annotations

import math
import pathlib

import pytest

from coordination_oru.metacsp.spatial.pose import Pose, PoseSteering
from tests.paths import line_path, load_path, resample_path


def test_load_path_reads_comma_separated_poses(tmp_path: pathlib.Path) -> None:
    file = tmp_path / "commas.path"
    file.write_text("-0.133, -8.555, 2.604\n-0.211867, -8.4968, 2.40765\n\n# a comment\n1.0,2.0,0.5,0.25\n")
    path = load_path(file)
    assert len(path) == 3
    first, second, third = (ps.getPose() for ps in path)
    assert (first.getX(), first.getY(), first.getTheta()) == (-0.133, -8.555, 2.604)
    assert (second.getX(), second.getY(), second.getTheta()) == (-0.211867, -8.4968, 2.40765)
    assert (third.getX(), third.getY(), third.getTheta()) == (1.0, 2.0, 0.5)
    assert path[2].getSteering() == 0.25
    assert path[0].getSteering() == 0.0


def test_load_path_still_reads_whitespace_separated_poses(tmp_path: pathlib.Path) -> None:
    file = tmp_path / "spaces.path"
    file.write_text("0.0 0.0 0.0\n1.0\t0.5 0.1 0.2\n")
    path = load_path(file)
    assert [(ps.getPose().getX(), ps.getPose().getY()) for ps in path] == [(0.0, 0.0), (1.0, 0.5)]
    assert path[1].getSteering() == 0.2


def test_load_path_rejects_a_file_without_poses(tmp_path: pathlib.Path) -> None:
    file = tmp_path / "empty.path"
    file.write_text("# nothing here\n")
    with pytest.raises(ValueError):
        load_path(file)


def _spacings(path: tuple[PoseSteering, ...]) -> list[float]:
    return [a.getPose().distanceTo(b.getPose()) for a, b in zip(path, path[1:])]


def test_resample_path_enforces_the_minimum_spacing() -> None:
    dense = line_path(0.0, 0.0, 10.0, 0.0, step=0.05)
    resampled = resample_path(dense, 0.2)

    assert resampled[0] is dense[0]
    assert resampled[-1] is dense[-1]  # the goal stays
    spacings = _spacings(resampled)
    assert all(s > 0.2 for s in spacings[:-1])  # every kept pose is more than 0.2 m on
    assert all(s <= 0.2 + 0.05 + 1e-9 for s in spacings)  # and no further than one input step beyond
    assert 0.0 < spacings[-1] <= 0.25 + 1e-9  # the last segment may be short
    assert len(resampled) < len(dense) / 3
    assert set(resampled) <= set(dense)  # poses are picked, never invented


def test_resample_path_java_behaviour_drops_a_close_final_pose() -> None:
    path = tuple(PoseSteering(Pose(x, 0.0, 0.0)) for x in (0.0, 0.1, 0.25, 0.3, 0.55, 0.6))
    assert [ps.getPose().getX() for ps in resample_path(path, 0.2, keep_last=False)] == [0.0, 0.25, 0.55]
    assert [ps.getPose().getX() for ps in resample_path(path, 0.2)] == [0.0, 0.25, 0.55, 0.6]


def test_resample_path_edge_cases() -> None:
    path = line_path(0.0, 0.0, 1.0, 0.0, step=0.1)
    assert resample_path(path, -1.0) == path  # Java: negative spacing leaves the path alone
    assert resample_path((), 0.2) == ()
    single = (PoseSteering(Pose(1.0, 1.0, 0.0)),)
    assert resample_path(single, 0.2) == single
    # spacing longer than the whole path: start and goal remain
    assert resample_path(path, 5.0) == (path[0], path[-1])
    assert resample_path(path, 5.0, keep_last=False) == (path[0],)
    # a curve is measured along straight lines between kept poses
    arc = tuple(PoseSteering(Pose(math.cos(a / 100), math.sin(a / 100), 0.0)) for a in range(158))
    assert all(s > 0.2 for s in _spacings(resample_path(arc, 0.2))[:-1])
