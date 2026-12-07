"""3D で回す地図の書き出し（export_map3d.py）の部品の試し（GPU・スマホは要らない）

    cd ~/work_inoue/phone_slam/phone_vslam
    ~/miniforge3/envs/mast3r/bin/python -m pytest -q tests/test_export_map3d.py
"""

from __future__ import annotations

import pathlib
import sys

import numpy as np
import pytest

HERE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))

from export_map3d import box_trim, pack_rgb, to_frame, tube, voxel_cap, write_pcd_rgb  # noqa: E402


class TestToFrame:
    def test_up_becomes_z_and_center_the_origin(self) -> None:
        # 世界の上が -y（カメラの座標の癖）でも、書き出しでは z が上になる
        up = np.array([0.0, -1.0, 0.0])
        e1 = np.array([1.0, 0.0, 0.0])
        e2 = np.cross(up, e1)
        center = np.array([5.0, 2.0, 1.0])
        pts = np.array([center, center + 2 * up, center + 3 * e1])
        out = to_frame(pts, center, e1, e2, up)
        np.testing.assert_allclose(out, [[0, 0, 0], [0, 0, 2], [3, 0, 0]], atol=1e-12)

    def test_keeps_handedness(self) -> None:
        up = np.array([0.0, 0.0, 1.0])
        e1 = np.array([0.0, 1.0, 0.0])
        e2 = np.cross(up, e1)
        basis = np.stack([e1, e2, up], axis=1)
        assert np.linalg.det(basis) == pytest.approx(1.0)


class TestBoxTrim:
    def test_drops_a_far_outlier(self) -> None:
        rng = np.random.default_rng(0)
        pts = np.concatenate([rng.uniform(-1, 1, (1000, 3)), [[100.0, 0.0, 0.0]]])
        keep = box_trim(pts, 1.0)
        assert not keep[-1]
        assert keep.sum() > 900

    def test_zero_percent_keeps_all(self) -> None:
        pts = np.array([[0.0, 0, 0], [100.0, 0, 0]])
        assert box_trim(pts, 0.0).all()


class TestVoxelCap:
    def test_under_the_cap_keeps_every_point_in_order(self) -> None:
        pts = np.random.default_rng(1).uniform(0, 1, (50, 3))
        np.testing.assert_array_equal(voxel_cap(pts, 100, 0.001), np.arange(50))

    def test_over_the_cap_keeps_the_first_point_of_each_voxel(self) -> None:
        rng = np.random.default_rng(2)
        pts = rng.uniform(0, 10, (5000, 3))
        idx = voxel_cap(pts, 500, 0.01)
        assert len(idx) <= 500
        assert np.all(np.diff(idx) > 0)  # 元の並びのまま（先に並べた軌跡の点が残る）

    def test_earlier_point_wins_a_shared_voxel(self) -> None:
        pts = np.array([[0.10, 0.10, 0.10], [0.11, 0.11, 0.11], [5.0, 5.0, 5.0]])
        idx = voxel_cap(pts, 2, 1.0)
        assert list(idx) == [0, 2]


class TestTube:
    def test_points_stay_within_the_radius_of_the_line(self) -> None:
        line = np.array([[0.0, 0, 0], [1.0, 0, 0], [1.0, 1.0, 0]])
        pts = tube(line, 0.05, 0.02)
        # 折れ線の各辺までの距離の小さいほう
        d1 = np.hypot(pts[:, 1], pts[:, 2]) + np.where(pts[:, 0] > 1.0 + 1e-9, np.inf, 0) + np.where(pts[:, 0] < -1e-9, np.inf, 0)
        d2 = np.hypot(pts[:, 0] - 1.0, pts[:, 2]) + np.where(pts[:, 1] < -1e-9, np.inf, 0)
        assert np.all(np.minimum(d1, d2) <= 0.02 + 1e-9)

    def test_spacing_follows_step(self) -> None:
        line = np.array([[0.0, 0, 0], [1.0, 0, 0]])
        pts = tube(line, 0.1, 0.01, ring=6)
        assert len(pts) == 10 * 7 + 1  # 10 の輪（芯 1＋輪 6）と終わりの点

    def test_single_point_is_kept(self) -> None:
        assert tube(np.array([[1.0, 2.0, 3.0]]), 0.1, 0.01).shape == (1, 3)


class TestPcd:
    def test_rgb_is_packed_as_0x00rrggbb(self) -> None:
        assert pack_rgb(np.array([[0xE6, 0x3C, 0x3C]]))[0] == 0x00E63C3C

    def test_open3d_reads_points_and_colors_back(self, tmp_path: pathlib.Path) -> None:
        o3d = pytest.importorskip("open3d")
        xyz = np.array([[0.0, 1.0, 2.0], [-1.5, 0.25, 3.0]], np.float32)
        rgb = np.array([[230, 60, 60], [40, 140, 255]], np.uint8)
        path = tmp_path / "m.pcd"
        write_pcd_rgb(path, xyz, rgb)
        pc = o3d.io.read_point_cloud(str(path))
        np.testing.assert_allclose(np.asarray(pc.points), xyz, atol=1e-6)
        np.testing.assert_allclose(np.asarray(pc.colors) * 255, rgb, atol=0.6)
