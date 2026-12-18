"""Robot 4 building blocks: claw / slide / belt moves, start-station detection with the single
front ToF, picking from a rack or the bench, loading the belt, the bench roll-off, and placing
on a rack with the claw.

Background jobs: claw/belt work that does not need the robot to stand still (loading the belt
after a pick, getting the claw ready for the next pick) runs WHILE the robot drives. A job is a
generator; R4Motion.tick() advances the running job one step every control tick (50 Hz).
Any action that needs the actuators itself first calls flush() (finishes the queued jobs).

Cargo bookkeeping (ctx.cargo): {"front": label | None, "rear": label | None, "claw": label | None}
label = rack unit number (Mission 1) or bench box index (Mission 2). It is updated when a job is
queued (what WILL be true), so planning code never has to wait.
ctx.offset[label] = estimated box centre minus the claw centre (in the claw) or minus the nominal
belt place (on the belt), in mm.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

from ..control.motion import Abort, Motion
from ..geometry import SlotTarget, wrap_deg
from ..missions import primitives as P
from ..missions.context import MissionContext


class ActuatorError(Abort):
    pass


class R4Motion(Motion):
    """Motion + a queue of background actuator jobs advanced on every control tick."""

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.jobs: deque = deque()

    def tick(self, v: float, w: float):
        pose = super().tick(v, w)
        while self.jobs:
            try:
                next(self.jobs[0])
                break
            except StopIteration:
                self.jobs.popleft()
        return pose


@dataclass
class R4Context(MissionContext):
    cargo: dict = field(default_factory=lambda: {"front": None, "rear": None, "claw": None})
    offset: dict = field(default_factory=dict)

    @property
    def r(self) -> dict:
        return self.cfg.robot

    def n_cargo(self) -> int:
        return sum(1 for v in self.cargo.values() if v is not None)


# ---------------------------------------------------------------------------- job plumbing
def run(ctx: R4Context, gen) -> None:
    """Run a generator to the end in the foreground (robot standing still)."""
    for _ in gen:
        ctx.motion.tick(0, 0)


def flush(ctx: R4Context) -> None:
    """Finish every queued background job (robot standing still)."""
    while ctx.motion.jobs:
        ctx.motion.tick(0, 0)


def background(ctx: R4Context, gen) -> None:
    ctx.motion.jobs.append(gen)


def _until(ctx: R4Context, busy, what: str, timeout_s: float):
    t_end = ctx.io.now() + timeout_s
    yield
    while busy(ctx.motion.tel):
        if ctx.io.now() > t_end:
            raise ActuatorError(f"{what} timeout")
        t = ctx.motion.tel
        if getattr(t, "lift_stalled", False) or getattr(t, "slide_stalled", False):
            raise ActuatorError(f"{what}: stalled")
        yield


# ---------------------------------------------------------------------------- actuator generators
def g_claw(ctx: R4Context, bottom_mm: float):
    """Claw so a gripped box's bottom is `bottom_mm` above the mat."""
    c = ctx.r["claw"]
    carriage = bottom_mm - c["lift_offset"]
    if not -0.5 <= carriage <= c["lift_travel"] + 0.5:
        raise ActuatorError(f"claw height {bottom_mm:.0f} mm is outside the lift range")
    carriage = max(0.0, carriage)
    ctx.io.lift_to(carriage)
    yield from _until(ctx, lambda t: t.lift_moving or abs(t.lift_mm - carriage) > 1.0, "lift",
                      2.0 + abs(carriage - ctx.motion.tel.lift_mm) / c["lift_speed"] * 1.5)


def g_slide(ctx: R4Context, mm: float):
    c = ctx.r["claw"]
    mm = max(0.0, min(c["slide_max"], mm))
    ctx.io.slide_to(mm)
    yield from _until(ctx, lambda t: t.slide_moving or abs(t.slide_mm - mm) > 1.0, "slide",
                      1.5 + abs(mm - ctx.motion.tel.slide_mm) / c["slide_speed"] * 1.5)


def g_belt(ctx: R4Context, mm: float):
    ctx.io.belt_run(mm)
    yield from _until(ctx, lambda t: t.belt_moving, "belt", 1.0 + abs(mm) / ctx.r["belt"]["speed"] * 1.5)


def g_jaws(ctx: R4Context, close: bool):
    c = ctx.r["claw"]
    ctx.io.servo(c["servo_close_deg"] if close else c["servo_open_deg"])
    t_end = ctx.io.now() + c["servo_time_s"]
    yield
    while ctx.io.now() < t_end:
        yield


def claw_to(ctx, bottom_mm):
    flush(ctx)
    run(ctx, g_claw(ctx, bottom_mm))


def slide_to(ctx, mm):
    flush(ctx)
    run(ctx, g_slide(ctx, mm))


def belt_run(ctx, mm):
    flush(ctx)
    run(ctx, g_belt(ctx, mm))


def jaws(ctx, close):
    flush(ctx)
    run(ctx, g_jaws(ctx, close))


def home_all(ctx: R4Context) -> None:
    ctx.io.lift_home()
    run(ctx, _until(ctx, lambda t: not (t.lift_homed and getattr(t, "slide_homed", True)), "homing", 10.0))
    ctx.event("homed")


def carry_height(ctx: R4Context) -> float:
    return ctx.r["claw"]["carry_bottom"]


# ---------------------------------------------------------------------------- start
def detect_station(ctx: R4Context) -> str:
    """Robot 4 has ONE front ToF. It starts with its rear on the side wall facing into the field.
    Drive 60 mm out, turn 90 deg LEFT and measure: at station A it now faces the workbench wall
    (~270 mm); at C it faces the far wall (~1.7 m: out of range or long)."""
    f, g = ctx.cfg.field, ctx.r["geometry"]
    ctx.motion.drive_distance(60, 200)
    ctx.motion.turn_to(ctx.motion.pose.th + 90, tol_deg=1.0)
    d = P._tof(ctx, "front", 7)
    st = "A" if d is not None and d < 800 else "C"
    sx = g["body_rear"] + 5 + 60
    x = sx if st == "A" else f["mat"]["x_size"] - sx
    y0 = f["stations"][st]["start"][1]
    y = f["mat"]["y_size"] - d - g["tof_front_x"] if (st == "A" and d is not None) else y0
    th = 90.0 if st == "A" else 270.0
    ctx.motion.odom.correct(x=x, y=y, th=th, imu_yaw=ctx.io.yaw_deg())
    ctx.station = st
    ctx.event("station", station=st, tof=d, pose=P._p(ctx.motion.pose))
    return st


# ---------------------------------------------------------------------------- vision helpers
def _box_ahead(ctx: R4Context, support: float, expect_centre: float, n: int = 4,
               heading: float | None = None):
    """Mean (lateral, centre distance from the turning centre) of the box on `support` that is
    about `expect_centre` mm ahead, or None. Gated so a box in the next row is never used.
    With `heading` (the direction the box face looks along), the face tilt also corrects the
    robot's heading (blended 50/50 with the IMU): the only heading fix Robot 4 gets on the way."""
    g = ctx.r["geometry"]
    got = []
    for _ in range(n):
        o = ctx.perception.box_obs(ctx.motion.pose, support, heading)
        ctx.motion.tick(0, 0)
        if o is None:
            continue
        centre = g["camera_x"] + o.range_mm + 50.0
        if abs(centre - expect_centre) < 70 and abs(o.lateral_mm) < 80:
            got.append((o.lateral_mm, centre, o.face_tilt_deg))
    if len(got) < max(1, n // 2):
        return None
    k = len(got)
    lat, cen, tilt = (sum(v[i] for v in got) / k for i in range(3))
    if heading is not None and abs(tilt) < 10:
        p = ctx.motion.pose
        th = p.th + 0.5 * wrap_deg(heading - tilt - p.th)
        ctx.motion.odom.correct(th=th, imu_yaw=ctx.io.yaw_deg())
    return lat, cen


def _centre_dist(ctx: R4Context, slot: SlotTarget) -> tuple[float, float]:
    """(forward, left) of the box centre of `slot` from the robot (odometry)."""
    r = math.radians(slot.approach_heading)
    cx, cy = slot.face_x + 50 * math.cos(r), slot.face_y + 50 * math.sin(r)
    return ctx.motion.pose.to_local(cx, cy)


def unit_occupied(ctx: R4Context, slot: SlotTarget) -> bool:
    """Is there a box on this unit? A box that is seen also corrects the robot's position."""
    fwd, _ = _centre_dist(ctx, slot)
    obs = _box_ahead(ctx, slot.support_mm, fwd, n=3, heading=slot.approach_heading)
    if obs is not None:
        fwd, _ = _centre_dist(ctx, slot)
        obs = _box_ahead(ctx, slot.support_mm, fwd, n=2) or obs
        reloc_from_box(ctx, slot, obs)
    return obs is not None


def settle_in_aisle(ctx: R4Context, slot: SlotTarget) -> None:
    """Just arrived at an aisle node, still facing along the aisle: the front ToF sees the far
    wall (facing -y) or the bench / workbench wall (facing +y) -> correct y, then drive the last
    mm so the robot stops exactly level with the unit."""
    f, g = ctx.cfg.field, ctx.r["geometry"]
    p = ctx.motion.pose
    th = (p.th + 360) % 360
    if min(abs(th - 270), abs(th - 90)) > 5:
        return
    d = P._tof(ctx, "front", 3)
    if d is None or d > 1100:
        return
    if abs(th - 270) <= 5:
        y = d + g["tof_front_x"]
    else:
        wb = f["workbench"]
        wall = wb["y_front"] if abs(p.x - wb["x"]) < wb["length"] / 2 else f["mat"]["y_size"]
        y = wall - d - g["tof_front_x"]
    if abs(y - p.y) > 40:                     # implausible (a cone, a person's hand): ignore
        ctx.event("tof_y_rejected", tof=round(d), y=round(y), odom=round(p.y))
        return
    ctx.motion.odom.correct(y=y)
    node = ctx.graph.nodes[slot.node]
    err, _ = ctx.motion.pose.to_local(node.x, node.y)
    if abs(err) > 2:
        ctx.motion.drive_distance(abs(err), math.copysign(80, err))
    ctx.event("reloc_y_aisle", old=round(p.y), new=round(y))


def reloc_from_box(ctx: R4Context, slot: SlotTarget, obs) -> None:
    """A box seen where the field model says one stands -> correct x and y."""
    fwd, lat = _centre_dist(ctx, slot)
    x, y = ctx.motion.pose.to_world(fwd - obs[1], lat - obs[0])
    ctx.motion.odom.correct(x=x, y=y)


def centre_in_aisle(ctx: R4Context, slot: SlotTarget) -> None:
    """Facing a rack, drive forward/back until the turning centre is exactly on the aisle's
    travel line. The corners sweep 198 mm when turning and the aisle gives 200: every mm counts."""
    node = ctx.graph.nodes[slot.node]
    err, _ = ctx.motion.pose.to_local(node.x, node.y)
    if abs(err) > 0.8:
        ctx.motion.drive_distance(abs(err), math.copysign(60, err))


# ---------------------------------------------------------------------------- belt loading
def g_stow(ctx: R4Context, dx: float, front_free: bool, rear_free: bool):
    b = ctx.r["belt"]
    if front_free:
        yield from g_claw(ctx, b["top_mm"] + 2)
        yield from g_jaws(ctx, close=False)
        yield from g_claw(ctx, carry_height(ctx))
        if rear_free:                       # first box: centre it on the rear place
            yield from g_belt(ctx, -(dx + b["place_front_x"] - b["place_rear_x"]))
        elif abs(dx) > 2:                   # centre it on the front place (the rear box moves too)
            yield from g_belt(ctx, -dx)
        yield from g_jaws(ctx, close=True)   # closed jaws = narrow while driving
    else:
        yield from g_claw(ctx, carry_height(ctx))


def stow(ctx: R4Context, label, wait: bool = False) -> None:
    """After a pick (box in the claw, slide back at 0): put it on the belt front if free; if the
    rear place is free too, move it back there. Otherwise keep it in the claw. Runs in the
    background while the robot drives on (wait=False)."""
    front_free, rear_free = ctx.cargo["front"] is None, ctx.cargo["rear"] is None
    dx = ctx.offset.get(label, 0.0)
    rear = ctx.cargo["rear"]
    if front_free:
        ctx.offset.pop(label, None)
        ctx.cargo["claw"] = None
        if rear_free:
            ctx.cargo["rear"] = label
        else:
            ctx.cargo["front"] = label
            if abs(dx) > 2:
                ctx.offset[rear] = ctx.offset.get(rear, 0.0) - dx
    background(ctx, g_stow(ctx, dx, front_free, rear_free))
    ctx.event("cargo", **ctx.cargo)
    if wait:
        flush(ctx)


def prepare_pick(ctx: R4Context, support: float) -> None:
    """Background: jaws open at the box height, ready to reach in."""
    def g():
        yield from g_jaws(ctx, close=False)
        yield from g_claw(ctx, support)
    background(ctx, g())


def take_from_belt(ctx: R4Context) -> None:
    """Grip the front belt box with the claw (at slide 0 the claw is above the front place),
    lift it to carrying height and move the rear box forward."""
    b = ctx.r["belt"]
    step = b["place_front_x"] - b["place_rear_x"]
    flush(ctx)
    if ctx.cargo["front"] is None and ctx.cargo["rear"] is not None:
        belt_run(ctx, step)
        ctx.cargo["front"], ctx.cargo["rear"] = ctx.cargo["rear"], None
    if ctx.cargo["front"] is None:
        raise ActuatorError("no box on the belt")
    off = ctx.offset.get(ctx.cargo["front"], 0.0)
    if abs(off) > 3:                    # centre the box under the claw (the rear box moves too)
        belt_run(ctx, -off)
        ctx.offset[ctx.cargo["front"]] = 0.0
        if ctx.cargo["rear"] is not None:
            ctx.offset[ctx.cargo["rear"]] = ctx.offset.get(ctx.cargo["rear"], 0.0) - off
    jaws(ctx, close=False)
    slide_to(ctx, 0)
    claw_to(ctx, b["top_mm"])
    jaws(ctx, close=True)
    lab = ctx.cargo["front"]
    ctx.cargo["claw"], ctx.cargo["front"] = lab, None
    ctx.offset[lab] = ctx.offset.get(lab, 0.0)     # belt offset = offset from the claw centre
    claw_to(ctx, carry_height(ctx))
    if ctx.cargo["rear"] is not None:
        ctx.cargo["front"], ctx.cargo["rear"] = ctx.cargo["rear"], None
        background(ctx, g_belt(ctx, step))
    ctx.event("cargo", **ctx.cargo)


# ---------------------------------------------------------------------------- rack pick (Mission 1)
def _align_lateral(ctx: R4Context, slot: SlotTarget, see_box: bool) -> float:
    """Square up to the slot and remove the lateral error (vision on a box, else odometry).
    Returns the box centre's forward distance."""
    tol = ctx.r["rack"]["lateral_tol"]
    fwd = 0.0
    for it in range(4):
        ctx.motion.turn_to(slot.approach_heading, tol_deg=0.5)
        fwd, lat = _centre_dist(ctx, slot)
        if see_box:
            obs = _box_ahead(ctx, slot.support_mm, fwd, heading=slot.approach_heading)
            if obs is not None:
                fwd, lat = _centre_dist(ctx, slot)       # heading may have been corrected
                obs = _box_ahead(ctx, slot.support_mm, fwd, n=2) or obs
                reloc_from_box(ctx, slot, obs)     # its position is known from the field model
                lat, fwd = obs
            elif it == 0:
                ctx.event("box_not_seen", slot=slot.name)
        ctx.event("align", slot=slot.name, it=it, lateral=round(lat, 1), forward=round(fwd, 1))
        if abs(lat) <= tol:
            break
        centre_in_aisle(ctx, slot)
        ctx.motion.shift_sideways(lat)
    return fwd


def _reach(ctx: R4Context, centre_fwd: float, placing: bool = False) -> tuple[float, float, float]:
    """Choose (advance, slide, dx) so the claw centre is as close to the box centre as possible
    without the chassis touching the rack."""
    c = ctx.r["claw"]
    adv = ctx.r["rack"]["place_advance" if placing else "advance"]
    slide = max(0.0, min(c["slide_max"], centre_fwd - adv - c["claw_x0"]))
    dx = centre_fwd - adv - c["claw_x0"] - slide
    if dx < 0:                               # box closer than expected: advance less
        adv = max(0.0, adv + dx)
        dx = centre_fwd - adv - c["claw_x0"] - slide
    return adv, slide, dx


def pick_rack(ctx: R4Context, slot: SlotTarget, label) -> bool:
    c, d = ctx.r["claw"], ctx.r["drive"]
    if ctx.cargo["claw"] is None:
        prepare_pick(ctx, slot.support_mm)          # runs after any loading job, while driving
    P.navigate(ctx, slot.node)
    settle_in_aisle(ctx, slot)
    centre = _align_lateral(ctx, slot, see_box=True)
    adv, slide, dx = _reach(ctx, centre)
    if abs(dx) > c["grip_max_offset"] - 5:
        ctx.event("pick_out_of_reach", slot=slot.name, dx=round(dx, 1))
        return False
    flush(ctx)
    jaws(ctx, close=False)
    claw_to(ctx, slot.support_mm)
    background(ctx, g_slide(ctx, slide))            # reach in while driving the last mm
    if adv > 2:
        ctx.motion.drive_distance(adv, d["approach_speed"])
    flush(ctx)
    jaws(ctx, close=True)
    claw_to(ctx, slot.support_mm + c["shelf_clear"])
    background(ctx, g_slide(ctx, 0))                 # pull back while reversing
    if adv > 2:
        ctx.motion.drive_distance(adv, -d["approach_speed"])
    flush(ctx)
    centre_in_aisle(ctx, slot)
    # did we get it? the box must be gone from the shelf
    ok = _box_ahead(ctx, slot.support_mm, centre, n=2) is None
    ctx.event("pick", slot=slot.name, ok=ok, slide=round(slide, 1), dx=round(dx, 1))
    if not ok:
        jaws(ctx, close=False)
        return False
    ctx.cargo["claw"] = label
    ctx.offset[label] = dx
    return True


# ---------------------------------------------------------------------------- bench (both missions)
def approach_bench(ctx: R4Context, node: str) -> float:
    """Drive to a bench alignment node, face the bench and stop with the belt nose `nose_gap` mm
    before the bench edge (front ToF). Returns the distance driven in."""
    f, g = ctx.cfg.field, ctx.r["geometry"]
    gap = ctx.r["bench_unload"]["nose_gap"]
    P.navigate(ctx, node)
    ctx.motion.turn_to(90.0, tol_deg=0.7)
    d = P._tof(ctx, "front", 4)
    if d is not None and d < 400:
        y = f["workbench"]["y_front"] - d - g["tof_front_x"]
        ctx.event("reloc_y_bench", old=round(ctx.motion.pose.y), new=round(y))
        ctx.motion.odom.correct(y=y)
    go = f["workbench"]["y_front"] - gap - g["nose_x"] - ctx.motion.pose.y
    if go > 1:
        ctx.motion.drive_distance(go, ctx.r["drive"]["approach_speed"])
    return max(go, 0.0)


def unload_bench(ctx: R4Context, node: str) -> object:
    """Mission 1 roll-off: the front box rolls off the nose onto the bench, creep 14 mm to push it
    on, back off. If the claw holds a box it goes onto the belt while the robot backs off."""
    b, u = ctx.r["belt"], ctx.r["bench_unload"]
    step = b["place_front_x"] - b["place_rear_x"]
    # make sure a box will be at the front place (done in the background while driving)
    if ctx.cargo["front"] is None and ctx.cargo["rear"] is not None:
        ctx.cargo["front"], ctx.cargo["rear"] = ctx.cargo["rear"], None
        background(ctx, g_belt(ctx, step))
    if ctx.cargo["front"] is None and ctx.cargo["claw"] is not None:
        stow(ctx, ctx.cargo["claw"])
        if ctx.cargo["front"] is None:
            ctx.cargo["front"], ctx.cargo["rear"] = ctx.cargo["rear"], None
            background(ctx, g_belt(ctx, step))
    lab = ctx.cargo["front"]
    if lab is None:
        raise ActuatorError("nothing to unload")
    driven = approach_bench(ctx, node)
    belt_run(ctx, b["roll_off_mm"])
    ctx.cargo["front"], ctx.cargo["rear"] = ctx.cargo["rear"], None
    ctx.motion.drive_distance(u["creep"], 60)
    if ctx.cargo["claw"] is not None and ctx.cargo["front"] is not None:
        # the claw box goes to the front place: move the belt box back first (while backing off)
        ctx.cargo["rear"], ctx.cargo["front"] = ctx.cargo["front"], None
        background(ctx, g_belt(ctx, -step))
    ctx.motion.drive_distance(driven + u["creep"], -150)
    if ctx.cargo["claw"] is not None:
        stow(ctx, ctx.cargo["claw"])
    ctx.event("unloaded", label=lab, node=node, cargo=dict(ctx.cargo))
    return lab


def look_at_bench_box(ctx: R4Context, lane_node: str, box_y: float) -> None:
    """From the lane in front of a bench box, correct x from the box seen by the camera (the
    bench is too close to see from the alignment node)."""
    f = ctx.cfg.field
    P.navigate(ctx, lane_node)
    ctx.motion.turn_to(90.0, tol_deg=0.7)
    box_x = ctx.graph.nodes[lane_node].x
    fwd, lat = ctx.motion.pose.to_local(box_x, box_y)
    obs = _box_ahead(ctx, f["workbench"]["top_mm"], fwd, heading=90.0)
    if obs is not None:
        fwd, lat = ctx.motion.pose.to_local(box_x, box_y)    # heading was corrected
        obs = _box_ahead(ctx, f["workbench"]["top_mm"], fwd, n=2) or obs
    if obs is None:
        ctx.event("bench_box_not_seen", node=lane_node)
        return
    x, _ = ctx.motion.pose.to_world(fwd - obs[1], lat - obs[0])
    ctx.event("reloc_x_bench", old=round(ctx.motion.pose.x), new=round(x))
    ctx.motion.odom.correct(x=x)


def pick_bench(ctx: R4Context, node: str, box_y: float, label) -> bool:
    """Mission 2: grip a product box on the bench with the claw, reaching over the bench."""
    c, f = ctx.r["claw"], ctx.cfg.field
    look_at_bench_box(ctx, f"L{round(ctx.graph.nodes[node].x)}", box_y)
    driven = approach_bench(ctx, node)
    top = f["workbench"]["top_mm"]
    centre = box_y - ctx.motion.pose.y
    slide = max(0.0, min(c["slide_max"], centre - c["claw_x0"]))
    dx = centre - c["claw_x0"] - slide
    if abs(dx) > c["grip_max_offset"]:
        ctx.event("pick_out_of_reach", node=node, dx=round(dx, 1))
        ctx.motion.drive_distance(driven, -150)
        return False
    flush(ctx)
    claw_to(ctx, carry_height(ctx))
    jaws(ctx, close=False)
    slide_to(ctx, slide)
    claw_to(ctx, top)
    jaws(ctx, close=True)
    claw_to(ctx, top + c["shelf_clear"])
    background(ctx, g_claw(ctx, carry_height(ctx)))
    background(ctx, g_slide(ctx, 0))
    ctx.motion.drive_distance(driven, -150)
    flush(ctx)
    ctx.cargo["claw"] = label
    ctx.offset[label] = dx
    ctx.event("pick_bench", node=node, label=label, slide=round(slide, 1), dx=round(dx, 1))
    return True


# ---------------------------------------------------------------------------- rack place (Mission 2)
def place_rack(ctx: R4Context, slot: SlotTarget, label) -> bool:
    """Put the box `label` on the rack unit `slot` with the claw. The robot is at the slot's aisle
    node, facing the row; the unit has been checked empty."""
    c, d = ctx.r["claw"], ctx.r["drive"]
    flush(ctx)
    if ctx.cargo["claw"] not in (None, label):
        raise ActuatorError(f"claw holds box {ctx.cargo['claw']}, not {label}")
    if ctx.cargo["claw"] != label:
        take_from_belt(ctx)
    fwd = _align_lateral(ctx, slot, see_box=False)
    dx = ctx.offset.get(label, 0.0)
    adv, slide, err = _reach(ctx, fwd - dx, placing=True)        # put the BOX centre on the row centre
    claw_to(ctx, slot.support_mm + c["shelf_clear"])
    background(ctx, g_slide(ctx, slide))
    if adv > 2:
        ctx.motion.drive_distance(adv, d["approach_speed"])
    flush(ctx)
    claw_to(ctx, slot.support_mm - c["release_drop"])
    jaws(ctx, close=False)
    claw_to(ctx, slot.support_mm + 6)
    background(ctx, g_slide(ctx, 0))
    if adv > 2:
        ctx.motion.drive_distance(adv, -d["approach_speed"])
    flush(ctx)
    centre_in_aisle(ctx, slot)

    def g_after():
        yield from g_claw(ctx, carry_height(ctx))
        yield from g_jaws(ctx, close=True)
    background(ctx, g_after())
    ctx.cargo["claw"] = None
    ctx.offset.pop(label, None)
    ctx.event("place_rack", slot=slot.name, label=label, err=round(err, 1))
    return abs(err) <= 10
