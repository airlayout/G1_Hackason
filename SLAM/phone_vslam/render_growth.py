"""growth.npz（run_multicam_slam.py の保存）から、地図がたまっていく動画と結果の地図の静止画を作る（資料用）。

    # 動画（左に実際の様子とスマホ 2 台の画、右に地図）。実際の様子の動画は無くてもよい
    python render_growth.py results/1201_xxxx_slammc --real movie.mov --out slam.mp4
    # 結果の地図の静止画（上から・斜めから）
    python render_growth.py results/1201_xxxx_slammc --still-prefix slam_map

描く物:
- キーフレームの点（カメラから見た点を、その時々の姿勢で世界の座標へ。後から最適化やループの閉じで直る様子もそのまま）
- 2 台の軌跡（キーフレームの位置をカメラごとに結ぶ）と、いまの向き（最新のキーフレームの四角錐）
- スマホ 2 台の録画のその時刻のこまと、実際の様子の動画（撮り始めの時刻で重ねる）

時刻: growth.npz の時刻は、録画なら「いちばん早い録画の録り始め」を 0 とした秒（run_multicam_slam.recording_offsets）。
録画の名前から録り始めの時刻を読むので、実際の様子の動画は撮り始めの時刻（--real-start、既定は動画の creation_time）で重なる。
"""

from __future__ import annotations

import argparse
import dataclasses
import datetime
import json
import pathlib
import subprocess
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

W, H = 1920, 1080
LEFT_W = 720  # 左の列（実際の様子・スマホ 2 台）
BG = (18, 20, 24)
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
FONT_BOLD = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
MODE_LABEL = {0: "合流を待つ", 1: "追跡中", 2: "見失い中", 3: "止めた", 4: "合流を待つ", 5: "追跡中"}
FOV_DEG = 50.0
MAX_POINTS = 700_000  # 1 こまに描く点の上限（多いと 1 こまが遅い）


# ---------------------------------------------------------------- 幾何


def sim3_apply(pose: np.ndarray, pts: np.ndarray) -> np.ndarray:
    """lietorch の Sim3（tx ty tz qx qy qz qw s）で点を動かす: s·R·p + t"""
    from scipy.spatial.transform import Rotation

    R = Rotation.from_quat(pose[3:7]).as_matrix()
    return pose[7] * pts @ R.T + pose[:3]


def sim3_axes(pose: np.ndarray) -> np.ndarray:
    """カメラの軸（列が右・下・前）"""
    from scipy.spatial.transform import Rotation

    return Rotation.from_quat(pose[3:7]).as_matrix()


def world_up(poses: np.ndarray) -> np.ndarray:
    """上の向き。スマホは縦に起こして持つので、カメラの「下」（画の y）の平均の逆"""
    downs = np.stack([sim3_axes(p)[:, 1] for p in poses])
    up = -downs.mean(axis=0)
    return up / max(np.linalg.norm(up), 1e-9)


def horizontal_axis(centers: np.ndarray, up: np.ndarray) -> np.ndarray:
    """歩いた向きのいちばん長い水平の軸（軌跡の主成分）。短ければ上に直交する何かの向き"""
    flat = centers - np.outer(centers @ up, up)
    flat = flat - flat.mean(axis=0)
    if len(flat) >= 2 and np.linalg.norm(flat) > 1e-6:
        e = np.linalg.svd(flat, full_matrices=False)[2][0]
    else:
        e = np.cross(up, [1.0, 0.0, 0.0])
        if np.linalg.norm(e) < 1e-6:
            e = np.cross(up, [0.0, 1.0, 0.0])
    e = e - (e @ up) * up
    return e / np.linalg.norm(e)


@dataclasses.dataclass(frozen=True)
class View:
    eye: np.ndarray
    right: np.ndarray
    down: np.ndarray
    fwd: np.ndarray
    f: float
    cx: float
    cy: float

    def project(self, pts: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(画素 u, v（int）, 奥行き)。カメラの後ろの点は奥行きが負"""
        d = pts - self.eye
        z = d @ self.fwd
        zs = np.where(z > 1e-6, z, 1e-6)
        u = self.f * (d @ self.right) / zs + self.cx
        v = self.f * (d @ self.down) / zs + self.cy
        return np.round(u).astype(np.int32), np.round(v).astype(np.int32), z


def look_at(eye: np.ndarray, target: np.ndarray, up: np.ndarray, size: tuple[int, int], fov_deg: float = FOV_DEG) -> View:
    fwd = target - eye
    fwd = fwd / np.linalg.norm(fwd)
    right = np.cross(fwd, up)
    if np.linalg.norm(right) < 1e-6:  # 真上・真下から見るとき
        right = np.cross(fwd, horizontal_axis(np.zeros((1, 3)), up))
    right = right / np.linalg.norm(right)
    down = np.cross(fwd, right)
    w, h = size
    f = 0.5 * h / np.tan(np.radians(fov_deg) / 2)
    return View(eye, right, down, fwd, f, w / 2, h / 2)


@dataclasses.dataclass(frozen=True)
class Frame3D:
    """地図の見方の元（上・歩いた向き・真ん中・広がり）"""

    up: np.ndarray
    e1: np.ndarray
    e2: np.ndarray
    center: np.ndarray
    radius: float

    def view(self, size: tuple[int, int], azim_deg: float, elev_deg: float, zoom: float = 1.0) -> View:
        a, e = np.radians(azim_deg), np.radians(elev_deg)
        horiz = np.cos(a) * self.e2 + np.sin(a) * self.e1
        dirv = np.cos(e) * horiz + np.sin(e) * self.up
        dist = self.radius / np.tan(np.radians(FOV_DEG) / 2) * zoom
        up = self.up if elev_deg < 89 else self.e1
        return look_at(self.center + dirv * dist, self.center, up, size)


def map_frame(points: np.ndarray, poses: np.ndarray) -> Frame3D:
    up = world_up(poses)
    centers = poses[:, :3]
    e1 = horizontal_axis(centers, up)
    e2 = np.cross(up, e1)
    # 真ん中は点の広がりの箱（外れの 3% を除く）の真ん中。中央値だと点の多い側（天井・近くの机）に寄る
    lo, hi = np.percentile(points, [3, 97], axis=0)
    inner = points[np.all((points >= lo) & (points <= hi), axis=1)]
    if len(inner) == 0:
        return Frame3D(up, e1, e2, points.mean(axis=0), 1.0)
    center = (inner.min(axis=0) + inner.max(axis=0)) / 2
    radius = float(np.percentile(np.linalg.norm(inner - center, axis=1), 95))
    return Frame3D(up, e1, e2, center, max(radius, 1e-3))


# ---------------------------------------------------------------- 描く


def splat(img: np.ndarray, view: View, pts: np.ndarray, rgb: np.ndarray, size: int) -> None:
    """点を近い物が勝つように描く（遠い順に並べ、画素ごとにいちばん近い点の色）"""
    h, w = img.shape[:2]
    u, v, z = view.project(pts)
    ok = (z > 1e-3) & (u >= 0) & (u < w) & (v >= 0) & (v < h)
    u, v, z, c = u[ok], v[ok], z[ok], rgb[ok]
    if len(z) == 0:
        return
    order = np.argsort(z)  # 近い順
    u, v, c = u[order], v[order], c[order]
    for du in range(size):
        for dv in range(size):
            uu, vv = u + du, v + dv
            m = (uu < w) & (vv < h)
            idx = vv[m] * w + uu[m]
            first = np.unique(idx, return_index=True)[1]  # 近い順なので最初がいちばん近い
            flat = img.reshape(-1, 3)
            flat[idx[first]] = c[m][first]


def draw_polyline(img: np.ndarray, view: View, pts: np.ndarray, color: tuple[int, int, int], thickness: int) -> None:
    import cv2

    if len(pts) < 2:
        return
    u, v, z = view.project(pts)
    for i in range(len(pts) - 1):
        if z[i] > 1e-3 and z[i + 1] > 1e-3:
            cv2.line(img, (int(u[i]), int(v[i])), (int(u[i + 1]), int(v[i + 1])), color, thickness, cv2.LINE_AA)


def draw_frustum(img: np.ndarray, view: View, pose: np.ndarray, scale: float, color: tuple[int, int, int]) -> None:
    import cv2

    R = sim3_axes(pose)
    c = pose[:3]
    corners = [c + scale * R @ np.array([x * 0.5625, y, 1.0]) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]  # 縦の 9:16
    pts = np.stack([c] + corners)
    u, v, z = view.project(pts)
    if np.any(z <= 1e-3):
        return
    p = [(int(a), int(b)) for a, b in zip(u, v)]
    for i in range(1, 5):
        cv2.line(img, p[0], p[i], color, 2, cv2.LINE_AA)
        cv2.line(img, p[i], p[1 + i % 4], color, 2, cv2.LINE_AA)


class Text:
    """日本語の字を PIL で描く（cv2.putText は日本語を描けない）"""

    def __init__(self) -> None:
        from PIL import ImageFont

        self.fonts = {}
        self.ImageFont = ImageFont

    def font(self, size: int, bold: bool):
        key = (size, bold)
        if key not in self.fonts:
            self.fonts[key] = self.ImageFont.truetype(FONT_BOLD if bold else FONT, size)
        return self.fonts[key]

    def draw(self, img: np.ndarray, items: list[tuple[str, tuple[int, int], int, tuple[int, int, int], bool]]) -> np.ndarray:
        from PIL import Image, ImageDraw

        pil = Image.fromarray(img)
        d = ImageDraw.Draw(pil)
        for text, xy, size, color, bold in items:
            d.text(xy, text, font=self.font(size, bold), fill=color)
        return np.asarray(pil).copy()


# ---------------------------------------------------------------- 記録を読む


@dataclasses.dataclass
class Growth:
    snap_t: np.ndarray
    snap_n: np.ndarray
    snap_poses: np.ndarray
    snap_modes: np.ndarray
    kf_pts: list[np.ndarray]  # キーフレームごとのカメラから見た点（確からしさで絞った後）
    kf_rgb: list[np.ndarray]
    kf_cam: np.ndarray
    kf_pose: np.ndarray
    names: list[str]
    sources: list[str]
    offsets: list[float]
    live: bool


def load_growth(path: pathlib.Path, conf_min: float, budget: int = MAX_POINTS) -> Growth:
    d = np.load(path)
    X, conf, rgb = d["kf_X"], d["kf_conf"], d["kf_rgb"]
    n = len(X)
    keep = [conf[i] > conf_min for i in range(n)]
    total = sum(int(k.sum()) for k in keep)
    step = max(1, int(np.ceil(total / budget)))  # 全部のキーフレームを描いても点が上限に収まるよう間引く
    kf_pts = [X[i][keep[i]][::step] for i in range(n)]
    kf_rgb = [rgb[i][keep[i]][::step] for i in range(n)]
    return Growth(
        d["snap_t"], d["snap_n"], d["snap_poses"], d["snap_modes"], kf_pts, kf_rgb, d["kf_cam"], d["kf_pose"],
        [str(x) for x in d["meta_names"]], [str(x) for x in d["meta_sources"]], [float(x) for x in d["meta_offsets"]],
        bool(d["meta_live"]),
    )


def world_points(g: Growth, poses: np.ndarray, n: int) -> tuple[np.ndarray, np.ndarray]:
    if n == 0:
        return np.zeros((0, 3), np.float32), np.zeros((0, 3), np.uint8)
    pts = [sim3_apply(poses[i], g.kf_pts[i]) for i in range(n) if np.all(np.isfinite(poses[i]))]
    cols = [g.kf_rgb[i] for i in range(n) if np.all(np.isfinite(poses[i]))]
    return np.concatenate(pts), np.concatenate(cols)


def recording_epoch0(g: Growth) -> float:
    """growth.npz の時刻 0 に当たる時計の時刻（録画なら、いちばん早い録画の録り始め）"""
    if g.live:
        return 0.0
    from run_multicam_slam import recording_start

    starts = [recording_start(s) for s in g.sources]
    if any(s is None for s in starts):
        raise SystemExit("[動画] 録画の名前から録り始めの時刻を読めない（MediaMTX の録画の名前でない）")
    return min(starts) - 0.0


def movie_creation_epoch(path: str) -> float:
    """動画の creation_time（QuickTime の録画は撮り始めの時刻）"""
    from rtsp_grabber import _env_tool

    r = subprocess.run([_env_tool("ffprobe"), "-v", "error", "-show_entries", "format_tags=creation_time", "-of", "json", path],
                       capture_output=True, text=True, timeout=60)
    tag = json.loads(r.stdout or "{}").get("format", {}).get("tags", {}).get("creation_time")
    if not tag:
        raise SystemExit(f"[動画] {path} に creation_time が無い。--real-start で撮り始めの時刻を渡す")
    return datetime.datetime.fromisoformat(tag.replace("Z", "+00:00")).timestamp()


class TimedVideo:
    """動画を頭から順に読み、時計の時刻のこまを返す（巻き戻しはしない）"""

    def __init__(self, path: str, epoch0: float, long_side: int) -> None:
        from video_file import FfmpegVideoReader

        self.reader = FfmpegVideoReader(path, long_side=long_side)
        self.epoch0 = epoch0
        self.cur = None
        self.nxt = self.reader.read()
        self.last_t = self.reader.pts[-1] - self.reader.t0 if self.reader.pts else 0.0

    def at(self, epoch: float) -> np.ndarray | None:
        t = epoch - self.epoch0
        if t < 0:
            return None
        while self.nxt is not None and self.nxt[0] <= t:
            self.cur, self.nxt = self.nxt, self.reader.read()
        return None if self.cur is None else self.cur[1]

    @property
    def end_epoch(self) -> float:
        return self.epoch0 + self.last_t

    def close(self) -> None:
        self.reader.close()


# ---------------------------------------------------------------- 1 こまを組む

GAP_S = 2.5  # 同じカメラのキーフレームの間がこれより空いたら軌跡の線を切る（見失って戻った所を直線で結ばない）
PHONE_BOX = (270, 480)  # スマホ 1 台の画（縦）
REAL_BOX = (LEFT_W, 480)


@dataclasses.dataclass
class Scene:
    g: Growth
    kf_t: np.ndarray
    frame3d: Frame3D
    colors: list[tuple[int, int, int]]
    labels: list[str]
    kf_scale: float
    text: Text
    cut_h: float = float("inf")  # これより高い点（上の向きの座標）は描かない（天井が床と机を隠すので）

    def below_cut(self, pts: np.ndarray, cols: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        keep = pts @ self.frame3d.up <= self.cut_h
        return pts[keep], cols[keep]


def ceiling_cut(points: np.ndarray, poses: np.ndarray, up: np.ndarray, frac: float) -> float:
    """天井を切る高さ。カメラ（胸）の高さと天井（点の高さの 97%）の間の frac の所。frac が 1 以上なら切らない"""
    if frac >= 1.0 or len(points) == 0:
        return float("inf")
    h_cam = float(np.median(poses[:, :3] @ up))
    h_ceil = float(np.percentile(points @ up, 97))
    return h_cam + frac * max(h_ceil - h_cam, 0.0)


def snapshot_at(g: Growth, t: float) -> int:
    return int(np.searchsorted(g.snap_t, t, side="right")) - 1


def track_segments(kf_t: np.ndarray, idx: list[int]) -> list[list[int]]:
    """カメラごとのキーフレームの並びを、時刻の間が GAP_S より空いた所で切る"""
    segs: list[list[int]] = []
    for i in idx:
        if segs and np.isfinite(kf_t[i]) and np.isfinite(kf_t[segs[-1][-1]]) and kf_t[i] - kf_t[segs[-1][-1]] <= GAP_S:
            segs[-1].append(i)
        else:
            segs.append([i])
    return segs


def draw_tracks(img: np.ndarray, view: View, scene: Scene, poses: np.ndarray, n: int, frustum: bool) -> None:
    for c, color in enumerate(scene.colors):
        idx = [i for i in range(n) if scene.g.kf_cam[i] == c and np.all(np.isfinite(poses[i]))]
        for seg in track_segments(scene.kf_t, idx):
            draw_polyline(img, view, poses[seg, :3], color, 3)
        if idx and frustum:
            draw_frustum(img, view, poses[idx[-1]], scene.kf_scale, color)


def render_map(scene: Scene, t: float, view: View, size: tuple[int, int], pt_size: int) -> tuple[np.ndarray, int, np.ndarray | None]:
    """(地図の画, キーフレームの数, カメラごとの状態)。まだ地図が無ければ空の画"""
    img = np.full((size[1], size[0], 3), BG, np.uint8)
    s = snapshot_at(scene.g, t)
    if s < 0:
        return img, 0, None
    n = int(scene.g.snap_n[s])
    poses = scene.g.snap_poses[s, :n]
    pts, cols = scene.below_cut(*world_points(scene.g, poses, n))
    splat(img, view, pts, cols, pt_size)
    draw_tracks(img, view, scene, poses, n, frustum=True)
    return img, n, scene.g.snap_modes[s]


def place(canvas: np.ndarray, img: np.ndarray | None, xy: tuple[int, int], box: tuple[int, int]) -> None:
    """縦横比を保って box に収める（余りは黒）。img が無ければ暗い灰色"""
    import cv2

    x, y = xy
    bw, bh = box
    if img is None:
        canvas[y:y + bh, x:x + bw] = (40, 42, 46)
        return
    h, w = img.shape[:2]
    k = min(bw / w, bh / h)
    nw, nh = max(1, int(w * k)), max(1, int(h * k))
    small = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_AREA)
    ox, oy = x + (bw - nw) // 2, y + (bh - nh) // 2
    canvas[y:y + bh, x:x + bw] = 0
    canvas[oy:oy + nh, ox:ox + nw] = small


def compose(scene: Scene, clock: str, t_rel: float, map_img: np.ndarray, n: int, modes, real_img, phone_imgs, has_real: bool) -> np.ndarray:
    import cv2

    canvas = np.full((H, W, 3), (10, 11, 13), np.uint8)
    canvas[:, LEFT_W:] = map_img
    place(canvas, real_img if has_real else None, (0, 56), REAL_BOX)
    xs = [(LEFT_W - 2 * PHONE_BOX[0]) // 3, 2 * (LEFT_W - 2 * PHONE_BOX[0]) // 3 + PHONE_BOX[0]]
    items = [("実際の様子" if has_real else "（実際の様子の動画なし）", (16, 10), 28, (235, 235, 235), True)]
    for c, label in enumerate(scene.labels[:2]):
        x = xs[c]
        place(canvas, phone_imgs[c], (x, 590), PHONE_BOX)
        cv2.rectangle(canvas, (x - 3, 587), (x + PHONE_BOX[0] + 2, 590 + PHONE_BOX[1] + 2), scene.colors[c], 3)
        state = "送信前" if phone_imgs[c] is None else (MODE_LABEL.get(int(modes[c]), "") if modes is not None and c < len(modes) else "地図を待つ")
        items.append((f"{label}・{state}", (x, 548), 22, scene.colors[c], True))
    per_cam = [int((scene.g.kf_cam[:n] == c).sum()) for c in range(len(scene.labels))]
    counts = "・".join(f"{lab.split()[0]} {k}" for lab, k in zip(scene.labels, per_cam))
    items += [
        ("2 台のスマホの映像から作る地図（Multicam-MASt3R-SLAM）", (LEFT_W + 24, 14), 30, (240, 240, 240), True),
        (f"{clock}　撮影開始から {t_rel:5.1f} 秒　キーフレーム {n} 枚（{counts}）", (LEFT_W + 24, 58), 24, (210, 210, 210), False),
        ("点の色は写った物の色・線は 2 台の軌跡（見失って戻った所は線を切る）・四角錐はいまの向き", (LEFT_W + 24, H - 40), 20, (150, 150, 150), False),
    ]
    if n == 0:
        items.append(("地図はまだ無い（スマホの送信を待っている）", (LEFT_W + 380, H // 2 - 16), 28, (170, 170, 170), False))
    return scene.text.draw(canvas, items)


# ---------------------------------------------------------------- 書き出す


def ffmpeg_writer(out: pathlib.Path, fps: float):
    from rtsp_grabber import _env_tool

    out.parent.mkdir(parents=True, exist_ok=True)
    cmd = [_env_tool("ffmpeg"), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", f"{fps}",
           "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)]
    return subprocess.Popen(cmd, stdin=subprocess.PIPE)


def make_scene(g: Growth, kf_t: np.ndarray, labels: list[str], cut_frac: float) -> Scene:
    from viewer_hub import cam_color

    n = len(g.kf_pose)
    pts, _ = world_points(g, g.kf_pose, n)
    f3 = map_frame(pts, g.kf_pose)
    colors = [cam_color(i) for i in range(len(g.names))]
    cut = ceiling_cut(pts, g.kf_pose, f3.up, cut_frac)
    return Scene(g, kf_t, f3, colors, labels, f3.radius * 0.07, Text(), cut)


def render_video(args, g: Growth, scene: Scene) -> None:
    epoch0 = recording_epoch0(g)
    phones = [TimedVideo(src, epoch0 + off, 480) for src, off in zip(g.sources, g.offsets)]
    real = None
    if args.real:
        real_start = float(args.real_start) if args.real_start else movie_creation_epoch(args.real)
        real = TimedVideo(args.real, real_start, LEFT_W)
    start = real.epoch0 if real else epoch0 + max(float(g.snap_t[0]) - 2.0, 0.0)
    end = max([p.end_epoch for p in phones] + ([real.end_epoch] if real else []))
    n_out = int((end - start) * args.fps / args.speed) + 1
    size = (W - LEFT_W, H)
    print(f"[動画] {n_out} こま（{(end - start):.1f} 秒・{args.fps} fps・{args.speed} 倍）→ {args.out}", flush=True)
    writer = ffmpeg_writer(pathlib.Path(args.out), args.fps)
    try:
        for k in range(n_out):
            epoch = start + k * args.speed / args.fps
            view = scene.frame3d.view(size, args.azim + args.orbit * (k / max(n_out - 1, 1) - 0.5), args.elev, args.zoom)
            map_img, n, modes = render_map(scene, epoch - epoch0, view, size, args.pt_size)
            clock = datetime.datetime.fromtimestamp(epoch).strftime("%H:%M:%S")
            frame = compose(scene, clock, epoch - start, map_img, n, modes, real.at(epoch) if real else None,
                            [p.at(epoch) for p in phones], real is not None)
            writer.stdin.write(frame.tobytes())
            if k % max(n_out // 10, 1) == 0:
                print(f"[動画] {k}/{n_out}（キーフレーム {n}）", flush=True)
    finally:
        writer.stdin.close()
        writer.wait()
        for v in phones + ([real] if real else []):
            v.close()
    print(f"[動画] 書いた: {args.out}", flush=True)


def render_stills(args, g: Growth, scene: Scene) -> None:
    import cv2

    size = (2400, 1600)
    n = len(g.kf_pose)
    gs = load_growth(pathlib.Path(args.results) / "growth.npz", args.still_conf, budget=args.max_points * 3)
    pts, cols = scene.below_cut(*world_points(gs, g.kf_pose, n))
    for name, elev, azim in (("top", 89.9, 0.0), ("oblique", args.elev, args.azim)):
        view = scene.frame3d.view(size, azim, elev, args.zoom)
        img = np.full((size[1], size[0], 3), BG, np.uint8)
        splat(img, view, pts, cols, args.pt_size + 1)
        draw_tracks(img, view, scene, g.kf_pose, n, frustum=False)
        legend = [(f"■ {lab} の軌跡", (40, 30 + 44 * c), 30, scene.colors[c], True) for c, lab in enumerate(scene.labels)]
        legend.append((f"キーフレーム {n} 枚・点 {len(pts):,}（確からしさ {args.still_conf} 以上）", (40, 30 + 44 * len(scene.labels)), 26, (200, 200, 200), False))
        img = scene.text.draw(img, legend)
        out = pathlib.Path(f"{args.still_prefix}_{name}.png")
        out.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out), img[:, :, ::-1])
        print(f"[静止画] 書いた: {out}", flush=True)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("results", help="growth.npz のある保存先（results/<日時>_slammc）")
    p.add_argument("--out", default="", help="動画（mp4）。無ければ動画は作らない")
    p.add_argument("--real", default="", help="実際の様子の動画（撮り始めの時刻で重ねる）")
    p.add_argument("--real-start", default="", help="実際の様子の動画の撮り始め（秒の時計の時刻）。既定は creation_time")
    p.add_argument("--still-prefix", default="", help="結果の地図の静止画の名前の頭（_top.png・_oblique.png を付ける）")
    p.add_argument("--labels", default="iPhone 11 Pro,Pixel 7a", help="カメラの名前（cam1,cam2 の順）")
    p.add_argument("--fps", type=float, default=30.0)
    p.add_argument("--speed", type=float, default=1.0, help="何倍の速さで描くか（実際の様子の動画と並べるなら 1）")
    p.add_argument("--conf", type=float, default=2.0, help="動画に描く点の確からしさの下限")
    p.add_argument("--still-conf", type=float, default=3.0, help="静止画に描く点の確からしさの下限")
    p.add_argument("--max-points", type=int, default=500_000, help="動画の 1 こまに描く点の上限")
    p.add_argument("--elev", type=float, default=35.0, help="斜めから見る高さの角（度）")
    p.add_argument("--azim", type=float, default=0.0, help="見る向き（度。0 は歩いた向きの真横）")
    p.add_argument("--orbit", type=float, default=30.0, help="動画の始めから終わりまでに見る向きを回す角（度）")
    p.add_argument("--zoom", type=float, default=1.0, help="大きいほど遠くから見る")
    p.add_argument("--pt-size", type=int, default=2)
    p.add_argument("--ceiling-cut", type=float, default=0.4,
                   help="胸の高さと天井の間のこの割合より上の点を描かない（天井が床と机を隠すので。1 で切らない）")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    path = pathlib.Path(args.results) / "growth.npz"
    if not path.exists():
        raise SystemExit(f"[動画] {path} が無い（growth.npz を書く前の版で保存した結果。録画から回し直す）")
    g = load_growth(path, args.conf, budget=args.max_points)
    kf_t = np.load(path)["kf_t"]
    labels = [s.strip() for s in args.labels.split(",")][: len(g.names)]
    labels += g.names[len(labels):]
    scene = make_scene(g, kf_t, labels, args.ceiling_cut)
    print(f"[動画] キーフレーム {len(g.kf_pose)}・姿勢の写し {len(g.snap_t)}・カメラ {g.names}・録画のずれ {g.offsets}", flush=True)
    if args.still_prefix:
        render_stills(args, g, scene)
    if args.out:
        render_video(args, g, scene)


if __name__ == "__main__":
    main()
