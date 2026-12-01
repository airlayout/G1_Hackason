"""地図がたまっていく様子の記録（資料の動画 render_growth.py の元）。

map.ply には「どのキーフレームの点か」も「いつ足されたか」も残らない（確からしさの低い点を落として詰めるので）。
そこで保存のときに growth.npz を書く:

- 一定の間隔（録画の中の時刻・生なら受けた時刻）ごとの、全部のキーフレームの姿勢（Sim3）と各カメラの状態
  → 後から動画で、キーフレームが増え、最適化やループの閉じで位置が直る様子をそのまま描ける
- キーフレームごとの、カメラから見た点（間引き）・色・確からしさ・カメラの番号・こまの時刻・最後の姿勢

地図を作り直したら（全部の台が見失った小さな地図を捨てたら）記録も捨てる。動画は最後の地図の始まりから描く。
"""

from __future__ import annotations

import dataclasses
import pathlib

import numpy as np

SNAP_PERIOD_S = 0.5  # 姿勢を写す間隔（キーフレーム 300 枚でも 1 回 10 kB）
SIM3_DIM = 8  # lietorch の Sim3: tx ty tz qx qy qz qw s


@dataclasses.dataclass
class GrowthLog:
    """姿勢の写しを溜める。写すかどうかは主ループが due() で決める"""

    period_s: float = SNAP_PERIOD_S
    times: list[float] = dataclasses.field(default_factory=list)
    poses: list[np.ndarray] = dataclasses.field(default_factory=list)  # 写しごとに (キーフレームの数, 8)
    modes: list[np.ndarray] = dataclasses.field(default_factory=list)  # 写しごとに (カメラの数,)。Mode の値
    last_t: float = float("-inf")

    def due(self, t: float) -> bool:
        return t - self.last_t >= self.period_s

    def add(self, t: float, poses: np.ndarray, modes: np.ndarray) -> None:
        poses = np.asarray(poses, dtype=np.float32).reshape(-1, SIM3_DIM)
        self.times.append(float(t))
        self.poses.append(poses.copy())
        self.modes.append(np.asarray(modes, dtype=np.int8).copy())
        self.last_t = float(t)

    def clear(self) -> None:
        self.times.clear()
        self.poses.clear()
        self.modes.clear()
        self.last_t = float("-inf")

    def arrays(self) -> dict[str, np.ndarray]:
        """写しを詰めた配列。キーフレームの数が足りない所は NaN"""
        s = len(self.times)
        n_max = max((len(p) for p in self.poses), default=0)
        snap_poses = np.full((s, n_max, SIM3_DIM), np.nan, dtype=np.float32)
        for i, p in enumerate(self.poses):
            snap_poses[i, : len(p)] = p
        n_cams = max((len(m) for m in self.modes), default=0)
        snap_modes = np.full((s, n_cams), -1, dtype=np.int8)
        for i, m in enumerate(self.modes):
            snap_modes[i, : len(m)] = m
        return {
            "snap_t": np.asarray(self.times, dtype=np.float64),
            "snap_n": np.asarray([len(p) for p in self.poses], dtype=np.int32),
            "snap_poses": snap_poses,
            "snap_modes": snap_modes,
        }


def save_growth(path: pathlib.Path, log: GrowthLog, static: dict[str, np.ndarray], meta: dict[str, object]) -> None:
    """growth.npz を書く。meta の値は文字列・数の並びにして入れる（読むときに allow_pickle が要らない形）"""
    out = dict(log.arrays())
    out.update(static)
    for k, v in meta.items():
        out[f"meta_{k}"] = np.asarray(v)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, **out)


def keyframe_static(keyframes, timestamps: list[float], stride: int) -> dict[str, np.ndarray]:
    """キーフレームごとの変わらない物（カメラから見た点・色・確からしさ・番号・時刻）と最後の姿勢。

    点はカメラの座標（X_canon）のまま入れる。世界の座標は、その時々の姿勢で動かして描く。
    """
    import torch

    s = max(1, int(stride))
    with keyframes.lock:
        n = int(keyframes.n_size.value)
        h, w = keyframes.h, keyframes.w
        X = keyframes.X[:n].reshape(n, h, w, 3)[:, ::s, ::s].cpu().numpy().astype(np.float32)
        N = keyframes.N[:n].clamp(min=1).to(torch.float32).reshape(n, 1)
        conf = (keyframes.C[:n, :, 0] / N).reshape(n, h, w)[:, ::s, ::s].cpu().numpy().astype(np.float32)
        rgb = (keyframes.uimg[:n, ::s, ::s] * 255).clamp(0, 255).to(torch.uint8).numpy()
        fid = keyframes.dataset_idx[:n].cpu().numpy().astype(np.int64)
        cam = keyframes.cam_id[:n].cpu().numpy().astype(np.int16)
        pose = keyframes.T_WC[:n, 0].cpu().numpy().astype(np.float32)
    ts = np.asarray(timestamps, dtype=np.float64)
    kf_t = np.where(fid < len(ts), ts[np.clip(fid, 0, max(len(ts) - 1, 0))], np.nan) if len(ts) else np.full(n, np.nan)
    return {
        "kf_X": X,
        "kf_conf": conf,
        "kf_rgb": rgb,
        "kf_cam": cam,
        "kf_t": kf_t,
        "kf_pose": pose,
    }
