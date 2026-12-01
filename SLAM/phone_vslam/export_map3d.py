"""growth.npz（run_multicam_slam.py の保存）の最後の地図を、3D で回して見る用の PCD に書き出す（資料用）。

    python export_map3d.py results/1201_xxxx_slammc --out map3d.pcd

書く物（render_growth.py の静止画と同じ選び方）:
- 確からしさ --conf より上の点を、最後の姿勢で世界の座標へ。天井は胸の高さと天井の間の --ceiling-cut の所で切る
- 2 台の軌跡（キーフレームの位置をカメラごとに結ぶ）を細い管の点にして、カメラの色で足す。見失って戻った所は結ばない

座標: x＝歩いた向きのいちばん長い水平の軸、y＝それと直交する水平、z＝上（カメラの「下」の平均の逆）。原点は点の広がりの箱の真ん中。
大きさは SLAM の単位のまま（単眼なので実寸ではない）。

形式: binary の PCD（FIELDS x y z rgb、rgb は 0x00RRGGBB の uint32）。軌跡の点を先に並べる
（pcd_to_glb.py のボクセルの間引きは各ボクセルの最初の点を残すので、軌跡が地図の点に負けない）。
読み手: docs/スライド/pcd_to_glb.py --rgb（PowerPoint の 3D モデル）と Mapping/real/quickstart/pcd_to_html.py --rgb（WebGL）。
"""

from __future__ import annotations

import argparse
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

TRIM_PCT = 1.0  # 各軸の両端から外す割合（部屋の外へ抜けた数点で全体が小さく映るのを防ぐ）
VOXEL_START = 0.001  # 間引きのボクセルの始め（広がりの半径に対する割合）。点が上限に収まるまで広げる
VOXEL_GROW = 1.15


def to_frame(pts: np.ndarray, center: np.ndarray, e1: np.ndarray, e2: np.ndarray, up: np.ndarray) -> np.ndarray:
    """世界の点を（歩いた向き・水平の直交・上）の座標へ。原点は center"""
    basis = np.stack([e1, e2, up], axis=1)
    return (pts - center) @ basis


def box_trim(pts: np.ndarray, pct: float) -> np.ndarray:
    """各軸の両端 pct % より外の点を外す印（True が残す）"""
    if pct <= 0 or len(pts) == 0:
        return np.ones(len(pts), bool)
    lo, hi = np.percentile(pts, [pct, 100.0 - pct], axis=0)
    return np.all((pts >= lo) & (pts <= hi), axis=1)


def voxel_cap(pts: np.ndarray, target: int, start: float) -> np.ndarray:
    """点が target 以下になるまでボクセルを広げ、各ボクセルの最初の点の番号を返す（元の並びのまま）"""
    if len(pts) <= target:
        return np.arange(len(pts))
    voxel = start
    while True:
        keys = np.floor(pts / voxel).astype(np.int64)
        _, first = np.unique(keys, axis=0, return_index=True)
        if len(first) <= target:
            return np.sort(first)
        voxel *= VOXEL_GROW


def tube(polyline: np.ndarray, step: float, radius: float, ring: int = 6) -> np.ndarray:
    """折れ線を、step おきの輪（半径 radius・ring 点）と芯の点で囲んだ管の点にする"""
    if len(polyline) < 2:
        return polyline.reshape(-1, 3)[:1].copy()
    out = []
    for a, b in zip(polyline[:-1], polyline[1:]):
        d = b - a
        length = float(np.linalg.norm(d))
        if length < 1e-9:
            continue
        t = d / length
        helper = np.array([0.0, 0.0, 1.0]) if abs(t[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
        u = np.cross(t, helper)
        u /= np.linalg.norm(u)
        v = np.cross(t, u)
        k = max(int(np.ceil(length / step)), 1)
        centers = a + np.outer(np.arange(k) / k, d)
        ang = 2 * np.pi * np.arange(ring) / ring
        offs = radius * (np.outer(np.cos(ang), u) + np.outer(np.sin(ang), v))
        out.append(centers)
        out.append((centers[:, None, :] + offs[None]).reshape(-1, 3))
    out.append(polyline[-1:])
    return np.concatenate(out)


def pack_rgb(rgb: np.ndarray) -> np.ndarray:
    c = np.asarray(rgb, np.uint32)
    return (c[:, 0] << 16) | (c[:, 1] << 8) | c[:, 2]


def write_pcd_rgb(path: pathlib.Path, xyz: np.ndarray, rgb: np.ndarray) -> None:
    n = len(xyz)
    head = ("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F U\nCOUNT 1 1 1 1\n"
            f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n")
    rows = np.zeros(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
    rows["x"], rows["y"], rows["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    rows["rgb"] = pack_rgb(rgb)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(head.encode("ascii") + rows.tobytes())


def track_points(scene, poses: np.ndarray, step: float, radius: float) -> tuple[np.ndarray, np.ndarray]:
    """カメラごとの軌跡の管の点とその色（世界の座標）"""
    from render_growth import track_segments

    pts, cols = [], []
    n = len(poses)
    for c, color in enumerate(scene.colors):
        idx = [i for i in range(n) if scene.g.kf_cam[i] == c and np.all(np.isfinite(poses[i]))]
        for seg in track_segments(scene.kf_t, idx):
            p = tube(poses[seg, :3], step, radius)
            pts.append(p)
            cols.append(np.tile(np.asarray(color, np.uint8), (len(p), 1)))
    if not pts:
        return np.zeros((0, 3)), np.zeros((0, 3), np.uint8)
    return np.concatenate(pts), np.concatenate(cols)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("results", help="growth.npz のある保存先（results/<日時>_slammc）")
    p.add_argument("--out", required=True, help="書き出す .pcd")
    p.add_argument("--conf", type=float, default=3.0, help="点の確からしさの下限（render_growth.py の静止画と同じ既定値）")
    p.add_argument("--points", type=int, default=250_000, help="地図の点の上限（ボクセルで間引く）")
    p.add_argument("--ceiling-cut", type=float, default=0.4,
                   help="胸の高さと天井の間のこの割合より上の点を書かない（1 で切らない）")
    p.add_argument("--tube", type=float, default=0.006, help="軌跡の管の半径（広がりの半径に対する割合）")
    p.add_argument("--labels", default="iPhone 11 Pro,Pixel 7a", help="カメラの名前（cam1,cam2 の順。表示だけ）")
    return p.parse_args()


def main() -> None:
    from render_growth import load_growth, make_scene, world_points

    args = parse_args()
    path = pathlib.Path(args.results) / "growth.npz"
    if not path.exists():
        raise SystemExit(f"[3D] {path} が無い（growth.npz を書く前の版で保存した結果。録画から回し直す）")
    g = load_growth(path, args.conf, budget=10**9)
    kf_t = np.load(path)["kf_t"]
    labels = [s.strip() for s in args.labels.split(",")][: len(g.names)]
    scene = make_scene(g, kf_t, labels + g.names[len(labels):], args.ceiling_cut)
    f3 = scene.frame3d
    n = len(g.kf_pose)

    pts, cols = scene.below_cut(*world_points(g, g.kf_pose, n))
    local = to_frame(pts, f3.center, f3.e1, f3.e2, f3.up)
    keep = box_trim(local, TRIM_PCT)
    local, cols = local[keep], cols[keep]
    idx = voxel_cap(local, args.points, VOXEL_START * f3.radius)
    local, cols = local[idx], cols[idx]

    radius = args.tube * f3.radius
    tr_pts, tr_cols = track_points(scene, g.kf_pose, radius / 2, radius)
    tr_local = to_frame(tr_pts, f3.center, f3.e1, f3.e2, f3.up)

    xyz = np.concatenate([tr_local, local]).astype(np.float32)
    rgb = np.concatenate([tr_cols, cols]).astype(np.uint8)
    out = pathlib.Path(args.out)
    write_pcd_rgb(out, xyz, rgb)
    span = xyz.max(axis=0) - xyz.min(axis=0)
    print(f"[3D] キーフレーム {n}・地図の点 {len(local):,}（確からしさ {args.conf} 以上・天井は切った）"
          f"・軌跡の点 {len(tr_local):,}・広がり {span[0]:.1f} × {span[1]:.1f} × {span[2]:.1f}（SLAM の単位）", flush=True)
    print(f"[3D] 書いた: {out}（{out.stat().st_size / 1e6:.1f} MB）", flush=True)


if __name__ == "__main__":
    main()
