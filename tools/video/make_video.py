"""Build the project video: narrated, animated, with the simulated missions on the official field.

    pip install matplotlib pillow piper-tts pyyaml numpy
    PYTHONPATH=src python3 tools/video/record_sim.py 1 15 build/video/m1.json
    PYTHONPATH=src python3 tools/video/record_sim.py 2 2  build/video/m2.json
    bash tools/video/render_turntable.sh build/video/turn         # 300 CAD frames (OpenSCAD)
    python3 tools/video/make_video.py --work build/video --voice <piper .onnx> --out build/video/wro_fe_project.mp4

Options: --stills 12.5,80 renders single PNG frames at those video times (for checking layouts).

Pipeline: 1) every script line is spoken with Piper TTS -> durations; 2) a timeline is built: in
the mission scenes the simulation clock is time-warped so that each narration line starts when the
simulated robot reaches the event it talks about; 3) frames are drawn with matplotlib in parallel
and piped to ffmpeg together with the voice track; 4) an .srt subtitle file is written too.
"""
from __future__ import annotations

import argparse
import bisect
import hashlib
import json
import math
import multiprocessing as mp
import pathlib
import subprocess
import sys
import warnings
import wave

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "src"))

import yaml  # noqa: E402

from script import SCENES  # noqa: E402

W, H, FPS = 1920, 1080, 25
GAP = 0.35            # silence between lines (s)
SIM_SPEED = 2.6       # simulated seconds per video second when the narration allows it
BG, PANEL, PANEL2 = "#0b1324", "#142036", "#1c2b47"
ACC, ORANGE, GREEN, RED, YEL = "#38bdf8", "#fb923c", "#4ade80", "#f87171", "#facc15"
TXT, MUTED = "#e5e7eb", "#94a3b8"

FIELD = yaml.safe_load((ROOT / "config/field.yaml").read_text())
CARDS = yaml.safe_load((ROOT / "config/dot_cards.yaml").read_text())["patterns"]


# =============================================================================== audio
def synthesize(work: pathlib.Path, model: str) -> None:
    """Speak every line once (cached by text) and store its duration in the line dict."""
    warnings.filterwarnings("ignore", category=DeprecationWarning)
    from piper import PiperVoice

    voice = None
    adir = work / "audio"
    adir.mkdir(parents=True, exist_ok=True)
    for sc in SCENES:
        for i, ln in enumerate(sc["lines"]):
            say = ln.get("say", ln["text"])
            key = hashlib.sha1(say.encode()).hexdigest()[:10]
            path = adir / f"{sc['id']}_{i:02d}_{key}.wav"
            if not path.exists():
                voice = voice or PiperVoice.load(model)
                with wave.open(str(path), "wb") as wf:
                    voice.synthesize_wav(say, wf)
            with wave.open(str(path)) as wf:
                ln["wav"], ln["dur"], ln["rate"] = str(path), wf.getnframes() / wf.getframerate(), wf.getframerate()


# =============================================================================== timeline
def load_recs(work: pathlib.Path) -> dict:
    recs = {}
    for sc in SCENES:
        if "rec" in sc:
            r = json.loads((work / f"{sc['rec']}.json").read_text())
            r["ts"] = [f["t"] for f in r["frames"]]
            recs[sc["rec"]] = r
    return recs


def event_time(rec: dict, name: str, occ: int) -> float:
    hits = [e["t"] for e in rec["events"] if e["event"] == name]
    return hits[min(occ, len(hits) - 1)]


def build_timeline(recs: dict) -> list[dict]:
    """Scene start/duration, line start times, and the video->sim time map of mission scenes."""
    t0, out = 0.0, []
    for sc in SCENES:
        s = {"id": sc["id"], "start": t0, "lines": []}
        if "rec" in sc:
            rec = recs[sc["rec"]]
            end_sim = max(rec["frames"][-1]["t"], rec["events"][-1]["t"])
            vmap = [(0.0, 0.0)]          # (video t, sim t) knots
            v_free, last_a = 0.9, 0.0
            for ln in sc["lines"]:
                name, occ, lead = ln["at"]
                a = max(last_a, min(end_sim, event_time(rec, name, occ) + lead))
                v_anchor = vmap[-1][0] + (a - vmap[-1][1]) / SIM_SPEED
                v = max(v_free, v_anchor)
                if a > vmap[-1][1] or v > vmap[-1][0]:
                    vmap.append((v, a))
                s["lines"].append({**ln, "start": v})
                v_free = v + ln["dur"] + GAP
                last_a = a
            v_end = vmap[-1][0] + (end_sim - vmap[-1][1]) / SIM_SPEED
            vmap.append((v_end, end_sim))
            s["dur"] = max(v_end, v_free) + 2.5
            s["vmap"] = vmap
            s["rec"] = sc["rec"]
        else:
            v = 0.7
            for ln in sc["lines"]:
                s["lines"].append({**ln, "start": v})
                v += ln["dur"] + GAP
            s["dur"] = v + 0.9
        out.append(s)
        t0 += s["dur"]
    return out


def sim_time(scene: dict, t: float) -> tuple[float, float]:
    """Simulated time and current playback speed for scene time t."""
    vm = scene["vmap"]
    if t >= vm[-1][0]:
        return vm[-1][1], 0.0
    for (v0, s0), (v1, s1) in zip(vm, vm[1:]):
        if v0 <= t < v1:
            k = (s1 - s0) / (v1 - v0) if v1 > v0 else 0.0
            return s0 + (t - v0) * k, k
    return 0.0, 0.0


# =============================================================================== drawing helpers
G: dict = {}   # per-process globals (figure, recordings, timeline, CAD frames)


def _setup(timeline, recs, work):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    G["plt"] = plt
    G["fig"] = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    G["tl"], G["recs"], G["work"] = timeline, recs, pathlib.Path(work)
    G["turn"] = {}
    from wro_fe.planning.graph import FieldGraph

    G["nodes"] = {k: (p.x, p.y) for k, p in FieldGraph(FIELD).nodes.items()}


def _turn_img(i: int):
    i %= 300
    if i not in G["turn"]:
        if len(G["turn"]) > 40:
            G["turn"].clear()
        G["turn"][i] = G["plt"].imread(str(G["work"] / "turn" / f"f{i:03d}.png"))
    return G["turn"][i]


def base_axes():
    fig = G["fig"]
    fig.clf()
    fig.patch.set_facecolor(BG)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, W)
    ax.set_ylim(H, 0)
    ax.axis("off")
    return ax


def sub_axes(x, y, w, h):
    ax = G["fig"].add_axes([x / W, 1 - (y + h) / H, w / W, h / H])
    ax.axis("off")
    return ax


def rbox(ax, x, y, w, h, fc=PANEL, ec="none", lw=1.5, r=14, alpha=1.0, z=1):
    from matplotlib.patches import FancyBboxPatch

    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={r}",
                                fc=fc, ec=ec, lw=lw, alpha=alpha, zorder=z))


def header(ax, title, sub=None):
    ax.text(60, 52, "WRO 2027 · Future Engineers · Smart Warehouse", color=MUTED, fontsize=15, va="center")
    ax.text(W - 60, 52, title, color=ACC, fontsize=17, va="center", ha="right", weight="bold")
    if sub:
        ax.text(W - 60, 80, sub, color=MUTED, fontsize=12.5, va="center", ha="right")


def subtitle(ax, text):
    if not text:
        return
    rbox(ax, 160, 968, W - 320, 82, fc="#000000", alpha=0.62, r=18, z=20)
    ax.text(W / 2, 1009, text, color="white", fontsize=23, ha="center", va="center", zorder=21, wrap=True)


def pulse(t, lo=0.45, hi=1.0, f=1.6):
    return lo + (hi - lo) * (0.5 + 0.5 * math.sin(2 * math.pi * f * t))


def current_line(scene, t):
    cur = None
    for i, ln in enumerate(scene["lines"]):
        if t >= ln["start"] - 0.05:
            cur = i
    return cur


# =============================================================================== field drawing
def _rot(pts, x, y, th):
    c, s = math.cos(math.radians(th)), math.sin(math.radians(th))
    return [(x + px * c - py * s, y + px * s + py * c) for px, py in pts]


def _rect(cx0, cy0, cx1, cy1):
    return [(cx0, cy0), (cx1, cy0), (cx1, cy1), (cx0, cy1)]


BODY = ([(50, 118), (-math.sqrt(172**2 - 118**2), 118)]
        + [(172 * math.cos(a), 172 * math.sin(a))
           for a in np.linspace(math.pi - math.asin(118 / 172), math.pi + math.asin(118 / 172), 24)]
        + [(-math.sqrt(172**2 - 118**2), -118), (50, -118)])


def draw_robot(ax, x, y, th, lift=50.0, fov=0.0, circle=0.25, z=10):
    from matplotlib.patches import Circle, Polygon, Wedge

    if circle > 0:
        ax.add_patch(Circle((x, y), 180, fc="none", ec=ACC, lw=1.2, ls=(0, (3, 3)), alpha=circle, zorder=z))
    if fov > 0:
        cx, cy = _rot([(60, 0)], x, y, th)[0]
        # the axes are y-inverted, so a world heading th is drawn as a wedge between th-35 and th+35
        ax.add_patch(Wedge((cx, cy), 950, th - 33, th + 33, fc=YEL, ec="none", alpha=0.10 * fov, zorder=z - 1))
        ax.add_patch(Wedge((cx, cy), 950, th - 33, th + 33, fc="none", ec=YEL, lw=1, alpha=0.5 * fov, zorder=z - 1))
    ax.add_patch(Polygon(_rot(BODY, x, y, th), fc="#93c5fd", ec="#1e3a8a", lw=1.6, zorder=z))
    for s in (-1, 1):
        ax.add_patch(Polygon(_rot(_rect(-35, s * 92, 35, s * 116), x, y, th), fc="#1f2937", ec="none", zorder=z + 1))
    ax.add_patch(Polygon(_rot(_rect(-136, -52, -102, 53), x, y, th), fc="#f59e0b", ec="none", zorder=z + 1))
    ax.add_patch(Polygon(_rot(_rect(-93, -28, -8, 28), x, y, th), fc="#16a34a", ec="none", zorder=z + 1))
    ax.add_patch(Circle(_rot([(0, 0)], x, y, th)[0], 20, fc="#dc2626", ec="#7f1d1d", lw=1, zorder=z + 2))
    up = max(0.0, min(1.0, (lift - 45) / 200))
    ax.add_patch(Polygon(_rot(_rect(48, -34, 70, 34), x, y, th), fc="#d6b98c", ec="#6b4f2a", lw=1, zorder=z + 2))
    ax.add_patch(Polygon(_rot(_rect(70, -15, 170, 15), x, y, th), fc=(0.75 + 0.2 * up, 0.78 + 0.2 * up, 0.82),
                         ec="#334155", lw=1, zorder=z + 2))


def draw_box(ax, b, product=None, carried=False, z=6):
    from matplotlib.patches import Circle, Polygon

    x, y, zz, axis = b
    ax.add_patch(Polygon(_rot(_rect(-50, -40, 50, 40), x, y, axis), fc="#d9a066" if zz > 100 else "#e8b77d",
                         ec=ACC if carried else "#7c4a1d", lw=2.4 if carried else 1.1, zorder=z + (8 if carried else 0)))
    if product:
        zc = z + 9 if carried else z + 1
        if product == "block":
            ax.add_patch(Polygon(_rot(_rect(-17, -17, 17, 17), x, y, axis), fc="#1e293b", zorder=zc))
        elif product == "cylinder":
            ax.add_patch(Circle((x, y), 19, fc="#1e293b", zorder=zc))
        else:
            ax.add_patch(Polygon(_rot([(-18, -18), (18, -18), (0, 20)], x, y, 0), fc="#1e293b", zorder=zc))


def draw_card(ax, cx, cy, unit, w=80, h=120, z=5, lw=1.0):
    from matplotlib.patches import Circle, Polygon

    if unit is None:
        ax.add_patch(Polygon(_rect(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2), fc="none", ec="#94a3b8",
                             ls=(0, (2, 2)), lw=1, zorder=z))
        return
    ax.add_patch(Polygon(_rect(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2), fc="white", ec="#475569", lw=lw, zorder=z))
    pat = CARDS[int(unit)]
    for k, ch in enumerate(pat):
        if ch == "1":
            r, c = divmod(k, 3)
            ax.add_patch(Circle((cx + (c - 1) * w * 0.28, cy + (r - 1) * h * 0.27), w * 0.1, fc="#111827", zorder=z + 1))


def field_axes(x=40, y=95, h=860):
    w = h * (2286 + 120) / (2362 + 120)
    ax = sub_axes(x, y, w, h)
    ax.set_xlim(-60, 2346)
    ax.set_ylim(2422, -60)
    ax.set_aspect("equal")
    return ax


def draw_field(ax, rec, boxes, products, cards, cones, hl=None, t=0.0, blocked=()):
    from matplotlib.patches import Circle, Polygon, Rectangle

    X, Y = FIELD["mat"]["x_size"], FIELD["mat"]["y_size"]
    ax.add_patch(Rectangle((-45, -45), X + 90, Y + 90, fc="#334155", ec="none", zorder=0))
    ax.add_patch(Rectangle((0, 0), X, Y, fc="#eef2f7", ec="none", zorder=0))
    # aisles (light band) and blocked aisles
    for k, a in FIELD["aisles"].items():
        x0, x1 = max(a["x0"], 0), min(a["x1"], X)
        col = "#fecaca" if k in blocked else "#e0f2fe"
        alpha = 0.9 if (k in blocked or hl == "racks") else 0.45
        ax.add_patch(Rectangle((x0, 400), x1 - x0, 960, fc=col, ec="none", alpha=alpha, zorder=0.5))
        ax.text(a["travel_x"], 330, f"aisle {k}", color="#b91c1c" if k in blocked else "#475569",
                fontsize=10, ha="center", va="center", zorder=2, weight="bold" if k in blocked else None)
        for cy in FIELD["cone_squares_y"]:
            ax.add_patch(Rectangle((a["travel_x"] - 60, cy - 60), 120, 120, fc="none", ec="#fdba74", lw=0.8,
                                   ls=(0, (2, 2)), zorder=1))
    # zones
    zx0, zy0, zx1, zy1 = FIELD["zones"]["workbench"]
    ax.add_patch(Rectangle((zx0, zy0), zx1 - zx0, zy1 - zy0, fc="none", ec="#3b82f6", lw=1, ls=(0, (5, 4)), zorder=1))
    ax.plot([0, X], [FIELD["zones"]["storage_y_max"]] * 2, color="#94a3b8", lw=0.8, ls=(0, (5, 4)), zorder=1)
    # racks
    for r, row in FIELD["rows"].items():
        x = row["x"]
        ax.add_patch(Rectangle((x - 60, 400), 120, 960, fc="#cbd5e1", ec="#475569", lw=1.4, zorder=2))
        for yy in (720, 1040):
            ax.plot([x - 60, x + 60], [yy, yy], color="#475569", lw=1.2, zorder=2)
        for u, uy in zip(row["units"], FIELD["unit_y"]):
            ax.text(x, uy + 105, str(u), color="#334155", fontsize=9, ha="center", va="center", zorder=3)
        ax.text(x, 375, f"row {r}", color="#334155", fontsize=9, ha="center", va="bottom", zorder=3)
    # workbench
    wb = FIELD["workbench"]
    ax.add_patch(Rectangle((wb["x"] - wb["length"] / 2, wb["y_front"]), wb["length"], Y - wb["y_front"],
                           fc="#a16207", ec="#713f12", lw=1.4, zorder=2))
    # stations
    for name, st in FIELD["stations"].items():
        x0, y0, x1, y1 = st["pad"]
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#22c55e", ec="#15803d", alpha=0.55, zorder=1))
        ax.text((x0 + x1) / 2, y0 - 35, name, color="#15803d", fontsize=13, weight="bold", ha="center", zorder=3)
    # order cards
    for a, (cx, cy) in FIELD["order_areas"].items():
        draw_card(ax, cx, cy, cards.get(str(a)) if cards else None)
    # cones
    for cx, cy in cones:
        ax.add_patch(Circle((cx, cy), 42, fc="#f97316", ec="#9a3412", lw=1.3, zorder=7))
        ax.add_patch(Circle((cx, cy), 14, fc="#fed7aa", ec="none", zorder=7))
    # boxes
    for k, b in boxes.items():
        draw_box(ax, b, (products or {}).get(k))
    # highlight
    if hl:
        a = pulse(t)
        kw = dict(fc="none", ec=YEL, lw=4, alpha=a, zorder=15)
        if hl == "walls":
            ax.add_patch(Rectangle((-30, -30), X + 60, Y + 60, **kw))
        elif hl == "racks":
            for row in FIELD["rows"].values():
                ax.add_patch(Rectangle((row["x"] - 70, 390), 140, 980, **kw))
        elif hl == "workbench":
            ax.add_patch(Rectangle((wb["x"] - wb["length"] / 2 - 15, wb["y_front"] - 15), wb["length"] + 30, Y - wb["y_front"] + 10, **kw))
        elif hl == "stations":
            for st in FIELD["stations"].values():
                x0, y0, x1, y1 = st["pad"]
                ax.add_patch(Rectangle((x0 - 20, y0 - 20), x1 - x0 + 40, y1 - y0 + 40, **kw))
        elif hl == "cards":
            for cx, cy in FIELD["order_areas"].values():
                ax.add_patch(Rectangle((cx - 55, cy - 75), 110, 150, **kw))
        elif hl == "cones":
            for cx, cy in cones:
                ax.add_patch(Circle((cx, cy), 75, **kw))


# =============================================================================== scenes
def scene_title(ax, sc, t):
    img = _turn_img(int(t * 14))
    ia = sub_axes(1000, 120, 860, 782)
    ia.imshow(img)
    ax.text(110, 330, "Smart Warehouse", color="white", fontsize=64, weight="bold", va="center")
    ax.text(112, 420, "WRO 2027 · Future Engineers · Advanced (18–23)", color=ACC, fontsize=26, va="center")
    ax.text(112, 500, "An autonomous Raspberry Pi 5 forklift robot", color=TXT, fontsize=24, va="center")
    ax.text(112, 560, "Design · build · software · simulated missions", color=MUTED, fontsize=19, va="center")
    rbox(ax, 110, 640, 560, 64, fc=PANEL2, r=12)
    ax.text(130, 672, "Status: designed & simulated — not built yet", color=ORANGE, fontsize=17, va="center")


FIELD_BULLETS = {
    "walls": ("The field", "2286 × 2362 mm, 100 mm walls"),
    "racks": ("Racks and aisles", "3 rows × 3 units (1–9); aisles 400 mm wide"),
    "workbench": ("Workbench", "720 mm long, 45 mm high — deliveries and pick-ups"),
    "stations": ("Charging stations A and C", "start on one, park on one (unknown which)"),
    "cards": ("Dot cards = orders", "number of dots = rack unit (1–9)"),
    "cones": ("Cones", "block 2 aisles: {2,4} or {3,1}; touching one ends the run"),
    "missions": ("Two missions, 180 s each", "Route Replanning · Product Classification"),
}


def scene_field(ax, sc, t):
    rec = G["recs"]["m1"]
    f0 = rec["frames"][0]
    li = current_line(sc, t)
    hl = sc["lines"][li]["hl"] if li is not None else None
    header(ax, "The challenge", "official 2027 field (Game Rules, mat PDF)")
    fa = field_axes()
    draw_field(fa, rec, f0["boxes"], {}, rec["cards"], rec["cones"] if hl in ("cones", "missions") else [], hl, t,
               blocked=rec["blocked"] if hl in ("cones", "missions") else ())
    if hl in ("stations",):
        draw_robot(fa, *FIELD["stations"]["A"]["start"], circle=0)
    px, py = 960, 120
    keys = [ln["hl"] for ln in sc["lines"]][: (li or 0) + 1]
    for i, k in enumerate(keys):
        head, body = FIELD_BULLETS[k]
        y = py + i * 112
        cur = k == hl
        rbox(ax, px, y, 900, 96, fc=PANEL2 if cur else PANEL, ec=YEL if cur else "none", lw=2)
        ax.text(px + 26, y + 33, head, color="white" if cur else TXT, fontsize=20, weight="bold", va="center")
        ax.text(px + 26, y + 68, body, color=ACC if cur else MUTED, fontsize=16, va="center")
    if hl == "cards":
        ca = sub_axes(1480, 690, 200, 210)
        ca.set_xlim(-70, 70)
        ca.set_ylim(90, -90)
        ca.set_aspect("equal")
        draw_card(ca, 0, 0, 8, lw=2)
        ax.text(1580, 925, "8 dots → unit 8", color=TXT, fontsize=15, ha="center")


STRATS = [
    ("A", "Odometry + distance sensors", "open-loop fork: misses the 55 mm tunnel", 74.4, "+$0"),
    ("B", "Diff drive + camera-guided fork", "aligns to ±3 mm on every box", 150.1, "+$0"),
    ("C", "B + LiDAR SLAM", "+3 points on paper, more cost and risk", 153.7, "+$80"),
]


def scene_strategy(ax, sc, t):
    header(ax, "Strategy", "expected points with the official tables (docs/03)")
    li = current_line(sc, t)
    hl = sc["lines"][li]["hl"] if li is not None else "all"
    ax.text(W / 2, 175, "Three strategies, expected score of 200 (both missions)", color="white", fontsize=30,
            ha="center", weight="bold")
    for i, (k, name, note, pts, cost) in enumerate(STRATS):
        x, y, w, h = 150 + i * 560, 260, 500, 620
        on = hl in ("all", k)
        chosen = k == "B" and hl == "B"
        rbox(ax, x, y, w, h, fc=PANEL2 if on else PANEL, ec=GREEN if chosen else (YEL if hl == k else "none"), lw=3)
        a = 1.0 if on else 0.35
        ax.text(x + 30, y + 60, f"Strategy {k}", color=ACC, fontsize=30, weight="bold", va="center", alpha=a)
        ax.text(x + 30, y + 120, name, color="white", fontsize=19, va="center", alpha=a)
        ax.text(x + 30, y + 165, note, color=MUTED, fontsize=15, va="center", alpha=a, wrap=True)
        bh = 300 * pts / 200
        ax.add_patch(G["plt"].Rectangle((x + 180, y + 540 - bh), 140, bh, fc=GREEN if k == "B" else ACC, alpha=0.85 * a))
        ax.add_patch(G["plt"].Rectangle((x + 180, y + 240), 140, 300, fc="none", ec=MUTED, lw=1, alpha=a))
        ax.text(x + 250, y + 520 - bh, f"{pts:.1f}", color="white", fontsize=26, ha="center", weight="bold", alpha=a)
        ax.text(x + 250, y + 585, f"extra cost {cost}", color=MUTED, fontsize=15, ha="center", alpha=a)
        if chosen:
            rbox(ax, x + 330, y + 30, 150, 50, fc=GREEN, r=10)
            ax.text(x + 405, y + 55, "CHOSEN", color="#052e16", fontsize=17, weight="bold", ha="center", va="center")


BUILD_SPECS = {
    "size": ("Size and mass", "342 × 236 × 418 mm · ≈1.4 kg  (limit 500 mm, 6 kg)"),
    "drive": ("Drive", "2 × Pololu 25D 47:1 encoder motors · 70 mm wheels · 2 ball casters"),
    "radius": ("Turn-in-place rule", "everything within R = 180 mm → fits a 400 mm aisle"),
    "fork": ("Fork", "one 30 × 3 mm aluminium tine · ±12.5 mm in the 55 mm tunnel"),
    "lift": ("Lift", "NEMA17 stepper · GT2 belt · MGN9 rail · 200 mm travel"),
    "camera": ("Camera", "Camera Module 3 Wide · 400 mm mast · 45° down"),
    "cost": ("Cost", r"\$622 of the \$700 budget · OpenSCAD CAD + 9 printed parts"),
}


def scene_build(ax, sc, t):
    header(ax, "The robot", "cad/forklift.scad — rendered with OpenSCAD")
    li = current_line(sc, t)
    hl = sc["lines"][li]["hl"] if li is not None else "size"
    rbox(ax, 40, 100, 900, 850, fc="#eef0f3", r=18)
    ia = sub_axes(50, 110, 880, 830)
    ia.imshow(_turn_img(int(t * 20)))
    keys = []
    for ln in sc["lines"][: (li or 0) + 1]:
        if ln["hl"] not in keys:
            keys.append(ln["hl"])
    px = 980
    for i, k in enumerate(keys):
        head, body = BUILD_SPECS[k]
        y = 110 + i * 100
        cur = k == hl
        rbox(ax, px, y, 900, 86, fc=PANEL2 if cur else PANEL, ec=YEL if cur else "none", lw=2)
        ax.text(px + 24, y + 28, head, color="white", fontsize=19, weight="bold", va="center")
        ax.text(px + 24, y + 61, body, color=ACC if cur else MUTED, fontsize=15, va="center")
    if hl == "radius":
        # top-view inset: robot carrying a box spins inside a 400 mm aisle
        rbox(ax, 1240, 520, 640, 420, fc="#eef2f7", r=14, z=3)
        ia2 = sub_axes(1250, 530, 620, 400)
        ia2.set_xlim(-420, 420)
        ia2.set_ylim(270, -270)
        ia2.set_aspect("equal")
        from matplotlib.patches import Rectangle

        for s in (-1, 1):
            ia2.add_patch(Rectangle((-420, 200 if s > 0 else -260), 840, 60, fc="#cbd5e1", ec="#475569", zorder=2))
        th = (t * 70) % 360
        draw_robot(ia2, 0, 0, th, circle=1.0)
        bx, by = _rot([(125, 0)], 0, 0, th)[0]
        draw_box(ia2, (bx, by, 200, th), carried=True, z=13)
        ia2.text(0, 232, "rack fronts 400 mm apart · R 180 mm", color="#0f172a", fontsize=13, ha="center", va="center", zorder=20)


def _blk(ax, x, y, w, h, title, body, on, glow, t):
    rbox(ax, x, y, w, h, fc=PANEL2 if on else PANEL, ec=YEL if glow else ("#334155"), lw=3 if glow else 1.2,
         alpha=1.0, z=3)
    a = 1.0 if on else 0.55
    ax.text(x + w / 2, y + h * 0.38, title, color="white", fontsize=17, weight="bold", ha="center", va="center", alpha=a, zorder=4)
    if body:
        ax.text(x + w / 2, y + h * 0.72, body, color=MUTED, fontsize=13, ha="center", va="center", alpha=a, zorder=4)


def _arrow(ax, x0, y0, x1, y1, col=MUTED, lw=2.0, label=None):
    ax.annotate("", (x1, y1), (x0, y0), arrowprops=dict(arrowstyle="-|>", color=col, lw=lw, mutation_scale=18), zorder=2)
    if label:
        ax.text((x0 + x1) / 2, (y0 + y1) / 2 - 12, label, color=col, fontsize=12, ha="center", va="bottom", zorder=4)


def scene_electronics(ax, sc, t):
    header(ax, "Electronics", "docs/04_robot_design.md §3")
    li = current_line(sc, t)
    hl = sc["lines"][li]["hl"] if li is not None else "pi"
    g = lambda *ks: hl in ks  # noqa: E731
    B = {
        "bat": (110, 160, 300, 110, "3S LiPo battery", "11.1 V · 2200 mAh"),
        "reg": (110, 380, 300, 110, "5 V regulator", "5.5 A → Pi 5"),
        "estop": (110, 780, 300, 110, "E-STOP", "cuts motor power"),
        "pi": (620, 330, 360, 160, "Raspberry Pi 5 · 8 GB", "vision · planning · missions"),
        "cam": (620, 150, 360, 100, "Camera Module 3 Wide", "CSI · 45° down"),
        "pico": (620, 620, 360, 150, "Raspberry Pi Pico 2", "real-time I/O · watchdog"),
        "sens": (1180, 150, 560, 130, "Sensors (I²C)", "IMU BNO085 · 3 × laser ToF · INA219"),
        "drv": (1180, 600, 560, 110, "2 × DRV8874 → wheel motors", "with encoders (interrupts on the Pico)"),
        "stp": (1180, 760, 560, 110, "TMC2209 → lift stepper", "step pulses from Pico PIO"),
    }
    on = {
        "pi": {"pi", "cam"}, "pico": {"pico", "drv", "stp"}, "watchdog": {"pico", "pi"},
        "estop": {"estop", "drv", "stp", "bat"}, "sensors": {"sens", "pi"},
    }[hl]
    pc, plw = (RED, 3) if g("estop") else (MUTED, 2)
    _arrow(ax, 260, 270, 260, 380, MUTED)
    _arrow(ax, 410, 435, 620, 410, MUTED, label="5 V")
    ax.plot([110, 75, 75], [215, 215, 835], color=pc, lw=plw, zorder=2)
    _arrow(ax, 75, 835, 110, 835, pc, lw=plw)
    ax.plot([410, 1100, 1100], [835, 835, 655], color=pc, lw=plw, zorder=2)
    ax.text(760, 825, "motor power", color=pc, fontsize=12, ha="center", va="bottom")
    _arrow(ax, 1100, 655, 1180, 655, pc, lw=plw)
    _arrow(ax, 1100, 815, 1180, 815, pc, lw=plw)
    _arrow(ax, 800, 330, 800, 250, ACC, label="")
    _arrow(ax, 800, 490, 800, 620, ACC if g("pico", "watchdog") else MUTED, lw=3 if g("watchdog") else 2,
           label="USB serial: speed commands ↓ telemetry ↑")
    _arrow(ax, 980, 400, 1180, 215, ACC if g("sensors") else MUTED, label="I²C")
    _arrow(ax, 980, 650, 1180, 630, ACC if g("pico") else MUTED)
    _arrow(ax, 980, 740, 1180, 790, ACC if g("pico") else MUTED)
    for k, (x, y, w, h, ti, bo) in B.items():
        _blk(ax, x, y, w, h, ti, bo, k in on, k in on and pulse(t) > 0.7, t)
    if hl == "watchdog":
        rbox(ax, 620, 880, 360, 60, fc=ORANGE, r=10, z=5)
        ax.text(800, 910, "no command for 250 ms → motors off", color="#1c1917", fontsize=15, ha="center", va="center",
                weight="bold", zorder=6)
    if hl == "estop":
        rbox(ax, 110, 900, 300, 50, fc=RED, r=10, z=5)
        ax.text(260, 925, "hardware — no software", color="#1c1917", fontsize=15, ha="center", va="center", weight="bold", zorder=6)


def scene_software(ax, sc, t):
    header(ax, "Software", "src/wro_fe — Python 3 · OpenCV · picamera2")
    li = current_line(sc, t)
    hl = sc["lines"][li]["hl"] if li is not None else "missions"
    lay = [
        ("missions", 300, 160, 1320, 110, "Missions", "Route Replanning  ·  Product Classification"),
        ("missions", 300, 310, 1320, 110, "Actions (primitives)", "detect station · read cards · navigate · approach · pick · place · park"),
        ("planner", 300, 460, 420, 150, "Route planner", "A* on the field graph · blocked aisles removed"),
        ("vision", 750, 460, 420, 150, "Vision", "dot cards · cones · box faces · products"),
        ("motion", 1200, 460, 420, 150, "Motion + odometry", "turn on the spot · line following"),
        ("real", 300, 680, 640, 140, "Real robot", "pi_io.py → Pico 2, camera, sensors"),
        ("sim", 980, 680, 640, 140, "Simulator", "sim_io.py · same interface · official scorer"),
    ]
    for k, x, y, w, h, ti, bo in lay:
        on = (k == hl) or (hl == "missions" and k in ("missions",)) or (hl == "sim" and k == "sim")
        _blk(ax, x, y, w, h, ti, bo, on or hl in ("missions",) and k == "missions", on and pulse(t) > 0.6, t)
    for x in (510, 960, 1410):
        _arrow(ax, x, 420, x, 460)
    _arrow(ax, 960, 270, 960, 310)
    _arrow(ax, 960, 610, 620, 680)
    _arrow(ax, 960, 610, 1300, 680)
    ax.text(960, 870, "or", color=MUTED, fontsize=16, ha="center")
    if hl == "sim":
        rbox(ax, 1310, 860, 310, 54, fc=GREEN, r=10)
        ax.text(1465, 887, "61 automated tests pass", color="#052e16", fontsize=16, ha="center", va="center", weight="bold")


def _human_slot(s):
    if s.startswith("U"):
        return f"unit {s[1:]}"
    if s.startswith("WB"):
        return f"workbench slot {int(s[2:]) + 1}"
    if s.startswith("P"):
        return f"workbench box {int(s[1:]) + 1}"
    return s


def _activity(ev):
    e = ev["event"]
    return {
        "mission_start": "Starting: homing the lift",
        "lift_homed": "Detecting the start station",
        "station": "Start station found",
        "path": "Driving (planned route)",
        "cards": "Reading dot cards",
        "order_list": "Orders complete",
        "blocked": "Cones found: aisles removed",
        "products": "Products recognised",
        "at_slot": f"Aligning at {_human_slot(ev.get('slot', ''))}",
        "align": "Fine alignment (camera)",
        "reloc_x": "Re-localising from the box",
        "reloc_y_wb": "Re-localising from the workbench",
        "pick": f"Picked from {_human_slot(ev.get('slot', ''))}",
        "place": f"Placed on {_human_slot(ev.get('slot', ''))}",
        "unit_occupied": f"Unit {ev.get('unit')} occupied → next free unit",
        "time_check": "Checking the clock",
        "trip_skipped": "Not enough time for another trip",
        "parked": "Parked on a charging station",
        "mission_end": "Mission complete",
        "summary": "Mission complete",
    }.get(e, e)


def scene_mission(ax, sc, t):
    rec = G["recs"][sc["rec"]]
    st, speed = sim_time(sc, t)
    i = max(0, bisect.bisect_right(rec["ts"], st) - 1)
    f = rec["frames"][i]
    evs = [e for e in rec["events"] if e["t"] <= st + 1e-6]
    get = lambda name: [e for e in evs if e["event"] == name]  # noqa: E731
    m = rec["mission"]
    header(ax, f"Mission {m} · {'Route Replanning' if m == 1 else 'Product Classification'}",
           f"simulation · real mission code · seed {rec['seed']}")
    fa = field_axes()
    blocked = tuple(get("blocked")[-1]["aisles"]) if get("blocked") else ()
    known_cards = {}
    for e in get("cards"):
        known_cards.update({k: v for k, v in e["read"].items() if v is not None})
    cards = rec["cards"]
    draw_field(fa, rec, f["boxes"], rec["products"], cards, rec["cones"], None, t, blocked)
    # trail
    j = list(range(0, i + 1, 6))
    fa.plot([rec["frames"][k]["x"] for k in j], [rec["frames"][k]["y"] for k in j], color=ACC, lw=1.6, alpha=0.45, zorder=8)
    # planned path
    paths = get("path")
    if paths and not get("parked"):
        pts = [G["nodes"][n] for n in paths[-1]["nodes"] if n in G["nodes"]]
        if pts:
            fa.plot([p[0] for p in pts], [p[1] for p in pts], color="#7c3aed", lw=2, ls=(0, (4, 3)), alpha=0.7, zorder=8)
    look = 0.0
    for e in rec["events"]:
        if e["event"] in ("cards", "blocked", "products", "unit_occupied", "at_slot", "align"):
            d = e["t"] - st
            if -0.4 < d < 3.0:
                look = 1.0
    draw_robot(fa, f["x"], f["y"], f["th"], f["lift"], fov=0.35 + 0.65 * look, circle=0.35, z=10)
    if f["carry"]:
        draw_box(fa, f["boxes"][f["carry"]], rec["products"].get(f["carry"]), carried=True, z=11)
    # --------------------------------------------------------------- HUD
    px, py, pw = 960, 105, 920
    rbox(ax, px, py, pw, 845, fc=PANEL, r=18)
    ax.text(px + 200, py + 45, f"{st:.1f}", color="white", fontsize=40, weight="bold", va="center", ha="right")
    ax.text(px + 212, py + 52, "s  of 180 s", color=MUTED, fontsize=20, va="center")
    ax.add_patch(G["plt"].Rectangle((px + 30, py + 85), pw - 60, 10, fc="#1f2a44"))
    ax.add_patch(G["plt"].Rectangle((px + 30, py + 85), (pw - 60) * min(1, st / 180), 10, fc=ACC))
    if speed > 0:
        ax.text(px + pw - 30, py + 48, f"▶ {speed:.1f}× speed", color=MUTED, fontsize=16, ha="right", va="center")
    y = py + 140
    rows = []
    stn = get("station")
    rows.append(("Start station", f"{stn[0]['station']}  (side distance sensors)" if stn else "?  (unknown)",
                 GREEN if stn else MUTED))
    if m == 1:
        rows.append(("Orders (dot cards)", None, None))
    else:
        rows.append(("Products in the workbench boxes", None, None))
    rows.append(("Blocked aisles", " and ".join(map(str, blocked)) if blocked else "?  (not checked yet)",
                 RED if blocked else MUTED))
    done = len(get("place"))
    total = 5 if m == 1 else 4
    rows.append(("Delivered", f"{done} / {total}", GREEN if done else TXT))
    for name, val, col in rows:
        ax.text(px + 30, y, name, color=MUTED, fontsize=15, va="center")
        if val is not None:
            ax.text(px + 30, y + 34, val, color=col, fontsize=21, weight="bold", va="center")
            y += 92
        else:
            # chips
            if m == 1:
                for k in range(1, 6):
                    u = known_cards.get(str(k))
                    cx = px + 30 + (k - 1) * 120
                    rbox(ax, cx, y + 16, 104, 56, fc=PANEL2, ec=ACC if u else "#334155", lw=1.5, r=10)
                    ax.text(cx + 52, y + 44, f"#{k} → {u}" if u else f"#{k} → ?", color="white" if u else MUTED,
                            fontsize=16, ha="center", va="center")
            else:
                prods = get("products")
                shapes = prods[-1]["shapes"] if prods else [None] * 4
                row_of = {"block": 1, "cylinder": 2, "pyramid": 3}
                for k, s in enumerate(shapes):
                    cx = px + 30 + k * 210
                    rbox(ax, cx, y + 16, 194, 56, fc=PANEL2, ec=ACC if s else "#334155", lw=1.5, r=10)
                    ax.text(cx + 97, y + 44, f"{s} → row {row_of[s]}" if s else "?", color="white" if s else MUTED,
                            fontsize=15, ha="center", va="center")
            y += 100
    # activity
    final = bool(get("parked")) and st >= rec["events"][-1]["t"] - 0.01
    act = _activity(evs[-1]) if evs else "Waiting for start"
    if final:
        act = "Mission complete"
    rbox(ax, px + 30, y + 5, pw - 60, 70, fc=PANEL2, ec=YEL, lw=1.5, r=12)
    ax.text(px + 50, y + 40, "Now: " + act, color=YEL, fontsize=20, va="center")
    y += 100
    # fork gauge
    gx, gy, gh = px + 50, y + 20, 150
    ax.add_patch(G["plt"].Rectangle((gx, gy), 26, gh, fc="#1f2a44", ec="#334155"))
    frac = max(0, min(1, f["lift"] / 260))
    ax.add_patch(G["plt"].Rectangle((gx, gy + gh * (1 - frac)), 26, gh * frac, fc=ACC))
    for hmm, lab in ((45, "workbench 45"), (225, "rack shelf 225")):
        yy = gy + gh * (1 - hmm / 260)
        ax.plot([gx - 8, gx + 34], [yy, yy], color=ORANGE, lw=2)
        ax.text(gx + 44, yy, lab + " mm", color=ORANGE, fontsize=13, va="center")
    ax.text(gx - 5, gy - 18, f"Fork height {f['lift']:.0f} mm", color=TXT, fontsize=15, va="center")
    # legend
    lx, ly = px + 470, y + 10
    for k, (col, lab) in enumerate(((ACC, "path driven"), ("#7c3aed", "planned route (A*)"), (YEL, "camera view"),
                                    ("#f97316", "cone"), ("#d9a066", "box"))):
        ax.add_patch(G["plt"].Rectangle((lx, ly + k * 34 - 8), 26, 16, fc=col))
        ax.text(lx + 40, ly + k * 34, lab, color=MUTED, fontsize=14, va="center")
    # final score
    if final:
        sc_ = rec["score"]
        rbox(ax, px + 30, py + 540, pw - 60, 280, fc="#052e16", ec=GREEN, lw=3, r=16, z=6)
        ax.text(px + pw / 2, py + 615, f"{sc_['total']} / 100 points", color=GREEN, fontsize=40, weight="bold",
                ha="center", va="center", zorder=7)
        parts = [f"{k.replace('_', ' ')} {v}" for k, v in sc_.items() if k != "total" and v]
        for k in range(0, len(parts), 3):
            ax.text(px + pw / 2, py + 680 + 34 * (k // 3), "  ·  ".join(parts[k:k + 3]), color=TXT, fontsize=15,
                    ha="center", va="center", zorder=7)
        ax.text(px + pw / 2, py + 790, f"time {rec['summary']['time_s']} s · 0 collisions · 0 rule violations",
                color=MUTED, fontsize=14, ha="center", va="center", zorder=7)


def scene_results(ax, sc, t):
    header(ax, "Results", "tools/sim_batch.py · 20 random official setups per mission")
    li = current_line(sc, t)
    hl = sc["lines"][li]["hl"] if li is not None else "nominal"
    ax.text(W / 2, 170, "Simulated score (of 100, without the Surprise Rule)", color="white", fontsize=30,
            ha="center", weight="bold")
    data = [("Mission 1 · Route Replanning", 89.0, 78.5), ("Mission 2 · Product Classification", 98.8, 95.2)]
    for i, (name, nom, st) in enumerate(data):
        y = 280 + i * 260
        ax.text(200, y, name, color=TXT, fontsize=22, va="center", weight="bold")
        for j, (lab, v, col, key) in enumerate((("normal noise", nom, GREEN, "nominal"), ("noise × 2", st, ACC, "stress"))):
            yy = y + 55 + j * 70
            show = key == "nominal" or hl in ("stress", "note")
            a = 1.0 if show else 0.15
            ax.text(200, yy + 22, lab, color=MUTED, fontsize=16, va="center", alpha=a)
            ax.add_patch(G["plt"].Rectangle((420, yy), 1100, 44, fc="#1f2a44"))
            ax.add_patch(G["plt"].Rectangle((420, yy), 1100 * v / 100, 44, fc=col, alpha=a))
            ax.text(430 + 1100 * v / 100, yy + 22, f" {v:.1f}", color="white", fontsize=20, va="center", weight="bold", alpha=a)
    for k, txt in enumerate(("0 rule violations", "0 collisions (normal noise)", "61 tests pass")):
        rbox(ax, 200 + k * 520, 790, 480, 70, fc=PANEL2, r=12)
        ax.text(440 + k * 520, 825, txt, color=GREEN, fontsize=19, ha="center", va="center", weight="bold")
    if hl == "note":
        rbox(ax, 360, 360, 1200, 330, fc="#431407", ec=ORANGE, lw=4, r=20, z=10)
        ax.text(W / 2, 470, "Simulation results", color=ORANGE, fontsize=44, weight="bold", ha="center", va="center", zorder=11)
        ax.text(W / 2, 560, "The real robot has not been built or tested yet.", color="white", fontsize=26,
                ha="center", va="center", zorder=11)
        ax.text(W / 2, 620, "Real scores will be known after the test plan (docs/05_test_plan.md).", color=MUTED,
                fontsize=19, ha="center", va="center", zorder=11)


def scene_next(ax, sc, t):
    header(ax, "Next steps", "README.md · docs/05_test_plan.md")
    li = current_line(sc, t) or 0
    items = [
        ("1", "Build", "order parts (re-check prices) · print the 9 parts · assemble and wire"),
        ("2", "Test", "measure the real mat · bench → motion → field → 20 full runs per mission"),
        ("3", "Share", "GitHub: wro-2027-fe-smart-warehouse — CAD, code, simulator, docs"),
    ]
    for i, (n, head, body) in enumerate(items):
        if i > li:
            continue
        y = 220 + i * 210
        rbox(ax, 260, y, 1400, 170, fc=PANEL2 if i == li else PANEL, ec=YEL if i == li else "none", lw=2, r=18)
        ax.text(330, y + 85, n, color=ACC, fontsize=60, weight="bold", va="center", ha="center")
        ax.text(420, y + 60, head, color="white", fontsize=30, weight="bold", va="center")
        ax.text(420, y + 115, body, color=MUTED, fontsize=20, va="center")
    if li == 2:
        ax.text(W / 2, 900, "Thanks for watching!", color=GREEN, fontsize=34, weight="bold", ha="center", va="center",
                alpha=min(1, max(0, (t - sc["lines"][2]["start"]) / 1.0)))


RENDER = {"title": scene_title, "field": scene_field, "strategy": scene_strategy, "build": scene_build,
          "electronics": scene_electronics, "software": scene_software, "m1": scene_mission, "m2": scene_mission,
          "results": scene_results, "next": scene_next}


def render(gt: float) -> bytes:
    tl = G["tl"]
    k = max(0, bisect.bisect_right([s["start"] for s in tl], gt) - 1)
    sc = tl[k]
    t = gt - sc["start"]
    ax = base_axes()
    RENDER[sc["id"]](ax, sc, t)
    li = current_line(sc, t)
    if li is not None:
        ln = sc["lines"][li]
        if t <= ln["start"] + ln["dur"] + 0.6:
            subtitle(ax, ln["text"])
    fig = G["fig"]
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3]
    fade = min(1.0, t / 0.45, (sc["dur"] - t) / 0.35)
    if fade < 1.0:
        img = (img.astype(np.float32) * max(0.0, fade)).astype(np.uint8)
    return img.tobytes()


def _frame(i: int) -> bytes:
    return render(i / FPS)


# =============================================================================== output
def write_audio(tl, path, total):
    rate = tl[0]["lines"][0]["rate"]
    buf = np.zeros(int((total + 1) * rate), dtype=np.float32)
    for s in tl:
        for ln in s["lines"]:
            with wave.open(ln["wav"]) as wf:
                a = np.frombuffer(wf.readframes(wf.getnframes()), dtype=np.int16).astype(np.float32)
            i0 = int((s["start"] + ln["start"]) * rate)
            buf[i0:i0 + len(a)] += a[: len(buf) - i0]
    peak = np.max(np.abs(buf)) or 1
    buf = np.clip(buf * (0.89 * 32767 / peak), -32767, 32767).astype(np.int16)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(rate)
        wf.writeframes(buf.tobytes())


def write_srt(tl, path):
    def ts(x):
        h, r = divmod(x, 3600)
        m, s = divmod(r, 60)
        return f"{int(h):02d}:{int(m):02d}:{int(s):02d},{int((s % 1) * 1000):03d}"

    n, out = 1, []
    for s in tl:
        for ln in s["lines"]:
            a = s["start"] + ln["start"]
            out.append(f"{n}\n{ts(a)} --> {ts(a + ln['dur'] + 0.3)}\n{ln['text']}\n")
            n += 1
    path.write_text("\n".join(out))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--work", default="build/video")
    ap.add_argument("--voice", required=True)
    ap.add_argument("--out", default="build/video/wro_fe_project.mp4")
    ap.add_argument("--stills", default="")
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args()
    work = pathlib.Path(a.work)
    synthesize(work, a.voice)
    recs = load_recs(work)
    tl = build_timeline(recs)
    total = sum(s["dur"] for s in tl)
    print(f"video length {total:.1f} s; scenes: " + ", ".join(f"{s['id']} {s['dur']:.1f}" for s in tl))
    if a.stills:
        _setup(tl, recs, work)
        from PIL import Image

        for x in a.stills.split(","):
            gt = float(x)
            Image.frombytes("RGB", (W, H), render(gt)).save(work / f"still_{gt:07.2f}.png")
        return
    wav = work / "voice.wav"
    write_audio(tl, wav, total)
    write_srt(tl, pathlib.Path(a.out).with_suffix(".srt"))
    n = int(total * FPS)
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                           "-r", str(FPS), "-i", "-", "-i", str(wav), "-c:v", "libx264", "-preset", "medium",
                           "-crf", "21", "-pix_fmt", "yuv420p", "-c:a", "aac", "-b:a", "160k", "-shortest",
                           "-movflags", "+faststart", a.out], stdin=subprocess.PIPE)
    with mp.Pool(a.jobs, initializer=_setup, initargs=(tl, recs, str(work))) as pool:
        for k, fr in enumerate(pool.imap(_frame, range(n), chunksize=6)):
            ff.stdin.write(fr)
            if k % 250 == 0:
                print(f"frame {k}/{n}", flush=True)
    ff.stdin.close()
    ff.wait()
    print("wrote", a.out)


if __name__ == "__main__":
    main()
