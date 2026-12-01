"""地図がたまる動画の部品と、録画の録り始めのずれを合わせる部品の試し（GPU・スマホは要らない）

    cd ~/work_inoue/phone_slam/phone_vslam
    ~/miniforge3/envs/mast3r/bin/python -m pytest -q tests/test_growth.py
"""

from __future__ import annotations

import pathlib
import sys
import types

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

HERE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))

from growth_log import GrowthLog, save_growth  # noqa: E402
from render_growth import View, look_at, sim3_apply, splat, track_segments, world_up  # noqa: E402
from run_multicam_slam import earliest_camera, recording_offsets, recording_start  # noqa: E402


class TestRecordingStart:
    def test_reads_the_mediamtx_name(self) -> None:
        a = recording_start("/x/rec/cam2_20261201_084204_985491.mp4")
        b = recording_start("/x/rec/cam1_20261201_084212_899293.mp4")
        assert b - a == pytest.approx(7.913802, abs=1e-6)

    def test_other_names_are_none(self) -> None:
        assert recording_start("movie.mov") is None
        assert recording_start("rtsp://127.0.0.1:8554/cam1") is None

    def test_offsets_are_from_the_earliest(self) -> None:
        offs = recording_offsets(["r/cam1_20261201_083230_041092.mp4", "r/cam2_20261201_083213_472995.mp4"])
        assert offs[1] == 0.0
        assert offs[0] == pytest.approx(16.568097, abs=1e-6)  # 12-01 の 1 回目: iPhone が 16.6 秒遅れて始めた

    def test_offsets_are_zero_when_any_name_is_unknown(self) -> None:
        assert recording_offsets(["r/cam1_20261201_083230_041092.mp4", "r/other.mp4"]) == [0.0, 0.0]
        assert recording_offsets(["rtsp://h/cam1", "rtsp://h/cam2"]) == [0.0, 0.0]


class TestEarliestCamera:
    @staticmethod
    def cam(t, ended=False):
        return types.SimpleNamespace(ended=ended, feed=types.SimpleNamespace(next_t=lambda: t))

    def test_picks_the_earliest_next_frame(self) -> None:
        a, b = self.cam(5.0), self.cam(3.0)
        assert earliest_camera([a, b]) is b

    def test_skips_ended_cameras(self) -> None:
        a, b = self.cam(5.0), self.cam(3.0, ended=True)
        assert earliest_camera([a, b]) is a

    def test_finished_camera_is_still_returned_so_poll_can_say_it_ended(self) -> None:
        a = self.cam(None)
        assert earliest_camera([a]) is a
        assert earliest_camera([]) is None


class TestGrowthLog:
    def test_due_add_and_padding(self, tmp_path) -> None:
        log = GrowthLog(period_s=0.5)
        assert log.due(0.0)
        log.add(0.0, np.zeros((1, 8)), np.array([1, 0]))
        assert not log.due(0.4) and log.due(0.5)
        log.add(0.5, np.ones((3, 8)), np.array([1, 2]))
        a = log.arrays()
        assert a["snap_n"].tolist() == [1, 3]
        assert a["snap_poses"].shape == (2, 3, 8)
        assert np.isnan(a["snap_poses"][0, 1:]).all() and not np.isnan(a["snap_poses"][1]).any()
        assert a["snap_modes"].tolist() == [[1, 0], [1, 2]]
        save_growth(tmp_path / "g.npz", log, {"kf_t": np.array([0.0, 0.3, 0.6])}, {"names": ["cam1", "cam2"], "live": False})
        d = np.load(tmp_path / "g.npz")  # allow_pickle なしで読める形
        assert [str(x) for x in d["meta_names"]] == ["cam1", "cam2"] and not bool(d["meta_live"])

    def test_clear_after_map_reset(self) -> None:
        log = GrowthLog(period_s=0.5)
        log.add(3.0, np.zeros((2, 8)), np.array([2, 2]))
        log.clear()
        assert log.due(3.1) and log.arrays()["snap_t"].size == 0


class TestGeometry:
    def test_sim3_apply_is_scale_rotate_translate(self) -> None:
        q = Rotation.from_euler("z", 90, degrees=True).as_quat()  # x y z w
        pose = np.array([1.0, 2.0, 3.0, *q, 2.0])
        out = sim3_apply(pose, np.array([[1.0, 0.0, 0.0]]))
        assert out[0] == pytest.approx([1.0, 4.0, 3.0])  # (1,0,0) → 回して (0,1,0) → 2 倍 → 足す

    def test_up_is_against_the_camera_down_axis(self) -> None:
        # カメラの「下」（画の y）が世界の -z を向く姿勢 → 上は +z
        R = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], dtype=float)  # 列が右・下・前
        q = Rotation.from_matrix(R).as_quat()
        poses = np.array([[0, 0, 0, *q, 1.0], [1, 0, 0, *q, 1.0]])
        assert world_up(poses) == pytest.approx([0.0, 0.0, 1.0])

    def test_view_projects_right_and_up_on_screen(self) -> None:
        view = look_at(np.array([0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0]), (200, 100))
        u, v, z = view.project(np.array([[5.0, 0.0, 0.0], [5.0, -1.0, 0.0], [5.0, 0.0, 1.0], [-5.0, 0.0, 0.0]]))
        assert (u[0], v[0]) == (100, 50)  # 真ん前は画の真ん中
        assert u[1] > 100  # x 前・z 上なら -y は右
        assert v[2] < 50  # 上は画の上
        assert z[3] < 0  # 後ろ

    def test_splat_nearest_point_wins(self) -> None:
        view = look_at(np.zeros(3), np.array([1.0, 0, 0]), np.array([0, 0, 1.0]), (20, 10))
        img = np.zeros((10, 20, 3), np.uint8)
        pts = np.array([[2.0, 0, 0], [1.0, 0, 0], [3.0, 0, 0]])  # 同じ画素に 3 つ。いちばん近いのは 2 番目
        rgb = np.array([[255, 0, 0], [0, 255, 0], [0, 0, 255]], np.uint8)
        splat(img, view, pts, rgb, 1)
        assert img[5, 10].tolist() == [0, 255, 0]


def test_track_is_cut_where_the_camera_was_lost() -> None:
    kf_t = np.array([0.0, 0.5, 1.0, 9.0, 9.4, 30.0])
    assert track_segments(kf_t, [0, 1, 2, 3, 4]) == [[0, 1, 2], [3, 4]]  # 1.0 → 9.0 秒は見失っていた
    assert track_segments(kf_t, [5]) == [[5]]
    assert track_segments(kf_t, []) == []


def test_view_type_is_frozen() -> None:
    v = look_at(np.zeros(3), np.array([1.0, 0, 0]), np.array([0, 0, 1.0]), (10, 10))
    assert isinstance(v, View)
    with pytest.raises(Exception):
        v.f = 2.0  # type: ignore[misc]
