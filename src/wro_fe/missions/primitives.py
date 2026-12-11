"""Reusable building blocks shared by both missions: start-station detection, navigation with
cone checks, re-localisation (walls, racks, workbench, boxes), slot approach with visual servo,
fork pick and place."""
from __future__ import annotations

import math

from ..control.motion import Abort
from ..geometry import Pose, SlotTarget, wrap_deg
from .context import MissionContext

INSERT = 95.0        # tine tip goes this far past the box's near face (box is 100 deep): the tip
                     # stops 5 mm short of the far face, the clamp 5 mm short of the near face, and
                     # the carried box's corner stays at 179.5 mm radius (turns in 400 mm aisles)
TOF_SIDE_Y = 118.0   # side ToF lateral offset from the centre line
TOF_SIDE_X = -20.0
TOF_FRONT_X = 52.0


class LiftError(Abort):
    pass


def _p(p: Pose) -> list:
    return [round(p.x), round(p.y), round(p.th, 1)]


# ---------------------------------------------------------------------------- lift
def lift_wait(ctx: MissionContext, carriage_mm: float, timeout_s: float = 6.0) -> None:
    ctx.io.lift_to(carriage_mm)
    t_end = ctx.io.now() + timeout_s
    ctx.motion.tick(0, 0)
    while ctx.motion.tel.lift_moving or abs(ctx.motion.tel.lift_mm - carriage_mm) > 0.5:
        if ctx.io.now() > t_end:
            raise LiftError(f"lift did not reach {carriage_mm:.1f} mm")
        ctx.motion.tick(0, 0)


def set_tine(ctx: MissionContext, underside_mm: float) -> None:
    """Move the tine so its underside is `underside_mm` above the mat."""
    lift = ctx.cfg.robot["lift"]
    c = underside_mm - lift["tine_offset"]
    if not (0.0 <= c <= lift["travel"]):
        raise LiftError(f"height {underside_mm:.0f} mm is outside the lift range")
    lift_wait(ctx, c)


def home_lift(ctx: MissionContext) -> None:
    ctx.io.lift_home()
    t_end = ctx.io.now() + 8.0
    ctx.motion.tick(0, 0)
    while not ctx.motion.tel.lift_homed:
        if ctx.io.now() > t_end:
            raise Abort("lift homing failed - check the limit switch")
        ctx.motion.tick(0, 0)
    ctx.event("lift_homed")


# ---------------------------------------------------------------------------- start station
def _tof(ctx, which: str, n: int = 5) -> float | None:
    """Median of n ToF readings (None if most readings have no target)."""
    vals = []
    for _ in range(n):
        v = ctx.io.tof_mm(which)
        if v is not None:
            vals.append(v)
        ctx.motion.tick(0, 0)
    if len(vals) < (n + 1) // 2:
        return None
    return sorted(vals)[len(vals) // 2]


def detect_station(ctx: MissionContext) -> str:
    """The robot is placed with its rear bumper on the side wall, facing into the field.
    At station A (heading 0) its LEFT ToF sees the workbench wall at ~331 mm; at C (heading 180)
    the RIGHT one does. Nothing is entered by the team (GR 6.14)."""
    f = ctx.cfg.field
    dl, dr = _tof(ctx, "left"), _tof(ctx, "right")
    near = 600.0
    if dl is not None and dl < near and (dr is None or dr > dl + 300):
        st, d = "A", dl
    elif dr is not None and dr < near and (dl is None or dl > dr + 300):
        st, d = "C", dr
    else:
        st, d = "A", None          # undecidable: assume A (logged); the side wall check below helps
        ctx.event("station_uncertain", left=dl, right=dr)
    x, y, th = f["stations"][st]["start"]
    if d is not None:
        y = f["mat"]["y_size"] - d - TOF_SIDE_Y          # wall-to-centre distance
    ctx.motion.odom.correct(x=x, y=y, th=th, imu_yaw=ctx.io.yaw_deg())
    ctx.station = st
    ctx.event("station", station=st, left=dl, right=dr, pose=_p(ctx.motion.pose))
    return st


# ---------------------------------------------------------------------------- re-localisation
def relocalise_sides(ctx: MissionContext) -> None:
    """Facing along +-y (aisles, lane, workbench): the side ToF see vertical surfaces at known x
    (walls, rack fronts at 135 mm). Correct x from each side whose reading matches a surface
    within 40 mm of where we think it is; average both sides when both are valid."""
    f = ctx.cfg.field
    p = ctx.motion.pose
    if min(abs(wrap_deg(p.th - 90)), abs(wrap_deg(p.th + 90))) > 6:
        return
    surfaces = [0.0, float(f["mat"]["x_size"])]
    sy = p.y + TOF_SIDE_X * math.sin(math.radians(p.th))
    if f["rack_y"][0] + 30 < sy < f["rack_y"][1] - 30:
        d = f["objects"]["rack"]["depth"] / 2
        for r in f["rows"].values():
            surfaces += [r["x"] - d, r["x"] + d]
    est = []
    for side in ("left", "right"):
        dist = _tof(ctx, side, 3)
        if dist is None:
            continue
        # direction of this sensor along x: facing +y, "left" points to -x; facing -y, to +x
        facing_plus_y = abs(wrap_deg(p.th - 90)) < 90
        sgn = -1 if (side == "left") == facing_plus_y else 1
        hit_x_pred = p.x + sgn * (TOF_SIDE_Y + dist)
        s = min(surfaces, key=lambda q: abs(q - hit_x_pred))
        if abs(s - hit_x_pred) < 40:
            est.append(s - sgn * (TOF_SIDE_Y + dist))
    if est:
        x = sum(est) / len(est)
        ctx.event("reloc_x", old=round(p.x), new=round(x), n=len(est))
        ctx.motion.odom.correct(x=x)


def relocalise_front_wb(ctx: MissionContext) -> float | None:
    """Facing +y in front of the workbench: front ToF -> y. Returns the measured distance."""
    f = ctx.cfg.field
    p = ctx.motion.pose
    wb = f["workbench"]
    if abs(wrap_deg(p.th - 90)) > 6 or abs(p.x - wb["x"]) > wb["length"] / 2 - 20:
        return None
    d = _tof(ctx, "front", 5)
    if d is None or d > 600:
        return None
    y = wb["y_front"] - d - TOF_FRONT_X
    ctx.event("reloc_y_wb", old=round(p.y), new=round(y))
    ctx.motion.odom.correct(y=y)
    return d


# ---------------------------------------------------------------------------- navigation
def navigate(ctx: MissionContext, goal: str, max_replans: int = 3) -> None:
    """Drive along the field graph to node `goal`. Before every edge into an aisle the camera
    checks for cones on it; a cone blocks the edge and the route is re-planned."""
    drive = ctx.cfg.robot["drive"]
    for _ in range(max_replans + 1):
        start = ctx.graph.nearest(ctx.motion.pose)
        path = ctx.graph.path(start, goal)
        if path is None:
            raise Abort(f"no path {start}->{goal}")
        ctx.event("path", nodes=path)
        nodes = ctx.graph.nodes
        if ctx.motion.pose.dist(nodes[start]) > 20:
            ctx.motion.go_to(nodes[start], drive["aisle_speed"])
        blocked_edge = None
        for a, b, final in _merged_legs(ctx, path):
            pb = nodes[b]
            in_aisle = b.startswith("A") or a.startswith("A")
            if b.startswith("A") and a.startswith("C"):
                ctx.motion.turn_to(ctx.motion.pose.bearing_to(pb), tol_deg=2)
                if _cone_on_segment(ctx, nodes[a], pb):
                    blocked_edge = (a, b)
                    break
            speed = drive["aisle_speed"] if in_aisle or b[0] in "WP" else drive["cruise_speed"]
            ctx.motion.go_to(pb, speed, stop_at_end=final)
            if in_aisle and final:
                relocalise_sides(ctx)
        if blocked_edge is None:
            return
        ctx.graph.block(*blocked_edge)
        ctx.event("cone_block", edge=list(blocked_edge))
    raise Abort("too many re-plans")


def _merged_legs(ctx, path: list[str]):
    """Turn a node path into driving legs: consecutive collinear edges (heading change < 4 deg)
    are merged so the robot does not stop at every lane node. Edges entering an aisle are kept
    separate (the cone check happens at the aisle mouth). Yields (from, to, stop_at_end)."""
    nodes = ctx.graph.nodes
    legs = []
    i = 0
    while i < len(path) - 1:
        a, j = path[i], i + 1
        while j < len(path) - 1:
            h1 = nodes[path[j - 1]].bearing_to(nodes[path[j]])
            h2 = nodes[path[j]].bearing_to(nodes[path[j + 1]])
            if abs(wrap_deg(h2 - h1)) > 4 or (path[j].startswith("C") and path[j + 1].startswith("A")):
                break
            j += 1
        legs.append((a, path[j]))
        i = j
    for k, (a, b) in enumerate(legs):
        nxt = legs[k + 1] if k + 1 < len(legs) else None
        final = nxt is None or abs(wrap_deg(nodes[nxt[0]].bearing_to(nodes[nxt[1]]) - nodes[a].bearing_to(nodes[b]))) > 20
        yield a, b, final


def _cone_on_segment(ctx, a: Pose, b: Pose) -> bool:
    for cx, cy in ctx.perception.cones_world(ctx.motion.pose):
        if _near_segment(cx, cy, a, b, 150):
            return True
    return False


def _near_segment(px, py, a: Pose, b: Pose, r: float) -> bool:
    ax, ay, bx, by = a.x, a.y, b.x, b.y
    L2 = (bx - ax) ** 2 + (by - ay) ** 2
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * (bx - ax) + (py - ay) * (by - ay)) / L2))
    return math.hypot(px - (ax + t * (bx - ax)), py - (ay + t * (by - ay))) < r


# ---------------------------------------------------------------------------- slot approach
def approach_slot(ctx: MissionContext, slot: SlotTarget, see_box: bool) -> None:
    """Bring the robot square to `slot` with the fork tip `standoff` mm in front of the face.
    1. graph-navigate to the slot's node (aisle travel line or workbench alignment point)
    2. turn on the spot to face the slot; re-localise (front ToF at the workbench)
    3. correct lateral error with turn-drive-turn and forward error by driving, using the box
       seen by the camera if `see_box` (picking), else odometry/ToF only (placing)"""
    g = ctx.cfg.robot["geometry"]
    standoff = _standoff(ctx, slot)
    navigate(ctx, slot.node)
    ctx.motion.turn_to(slot.approach_heading, tol_deg=1.0)
    target = slot.align_pose(standoff, g["tine_x1"])
    ctx.event("at_slot", slot=slot.name, pose=_p(ctx.motion.pose))
    # camera-guided picks need +-12.5 mm in the box tunnel: aim for 3 mm. Placing uses ToF and
    # odometry (noise ~4 mm); the targets there allow >= +-10 mm, so 8 mm avoids dithering.
    lat_tol = 3.0 if see_box else 8.0
    # forward: the pick depth sets where the box sits on the tine, and the workbench only allows
    # +-10 mm across its depth -> 4 mm (camera range / front ToF); rack placing allows 8 mm
    fwd_tol = 8.0 if (not see_box and slot.node.startswith("A")) else 4.0
    for it in range(5):
        # square up FIRST, then measure: the last measurement is taken in the final heading, so
        # no rotation happens between the last check and the insertion
        ctx.motion.turn_to(slot.approach_heading, tol_deg=0.5)
        lat, fwd = _slot_error(ctx, slot, target, see_box)
        ctx.event("align", it=it, lateral=round(lat, 1), forward=round(fwd, 1))
        if abs(lat) <= lat_tol and abs(fwd) <= fwd_tol:
            break
        if abs(lat) > lat_tol:
            ctx.motion.shift_sideways(lat)
        if abs(fwd) > fwd_tol:
            ctx.motion.drive_distance(abs(fwd), math.copysign(70, fwd))


def _standoff(ctx, slot: SlotTarget) -> float:
    f = ctx.cfg.field
    return f["wb_align_gap"] + 10 if slot.node[0] in "WP" else f["rack_standoff"]


def _slot_error(ctx, slot: SlotTarget, target: Pose, see_box: bool) -> tuple[float, float]:
    """(lateral, forward) error in mm, robot frame: + lateral = slot is to the left,
    + forward = drive forward this much to reach the standoff."""
    g = ctx.cfg.robot["geometry"]
    if slot.node[0] in "WP":
        relocalise_front_wb(ctx)
        relocalise_sides(ctx)
    p = ctx.motion.pose
    lx, ly = p.to_local(target.x, target.y)
    if see_box:
        # where the box face should be if our pose were right (camera -> face, along the axis)
        expect = lx + g["tine_x1"] - g["camera_x"] + _standoff(ctx, slot)
        obs_list = []
        for _ in range(4):
            o = ctx.perception.box_obs(p, slot.support_mm, slot.approach_heading)
            # gate: only the box at the expected distance (a box in the NEXT row can be visible
            # behind an empty unit and must never be used for re-localisation)
            if o is not None and abs(o.range_mm - expect) < 90 and abs(o.lateral_mm) < 70:
                obs_list.append(o)
            ctx.motion.tick(0, 0)
        obs = None
        if len(obs_list) >= 2:
            n = len(obs_list)
            obs = type(obs_list[0])(sum(o.lateral_mm for o in obs_list) / n,
                                    sum(o.range_mm for o in obs_list) / n, 0, (0, 0, 0, 0),
                                    sum(o.face_tilt_deg for o in obs_list) / n)
        if obs is not None:
            fwd = obs.range_mm - (g["tine_x1"] - g["camera_x"]) - _standoff(ctx, slot)
            if abs(obs.face_tilt_deg) < 10:
                # blend the vision heading with the IMU heading (both ~0.5 deg noise)
                th_vis = slot.approach_heading - obs.face_tilt_deg
                th = p.th + 0.5 * wrap_deg(th_vis - p.th)
                ctx.motion.odom.correct(th=th, imu_yaw=ctx.io.yaw_deg())
                p = ctx.motion.pose
            # re-localise the pose from the box (its position is known from the field model)
            dl, df = ly - obs.lateral_mm, lx - fwd
            x, y = p.to_world(df, dl)
            ctx.motion.odom.correct(x=x, y=y)
            return obs.lateral_mm, fwd
    return ly, lx


def unit_occupied(ctx: MissionContext, slot: SlotTarget) -> bool:
    """Facing a unit from the travel line: is there a box on its middle level (at the expected
    distance - not a box in the next row seen through the empty shelf)?"""
    g = ctx.cfg.robot["geometry"]
    expect = g["tine_x1"] - g["camera_x"] + _standoff(ctx, slot)
    hits = 0
    for _ in range(3):
        obs = ctx.perception.box_obs(ctx.motion.pose, slot.support_mm, slot.approach_heading)
        ctx.motion.tick(0, 0)
        if obs is not None and abs(obs.lateral_mm) < 110 and abs(obs.range_mm - expect) < 120:
            hits += 1
    return hits >= 2


# ---------------------------------------------------------------------------- fork actions
def pick(ctx: MissionContext, slot: SlotTarget) -> bool:
    lift = ctx.cfg.robot["lift"]
    set_tine(ctx, slot.support_mm + lift["insert_gap"])
    approach_slot(ctx, slot, see_box=True)
    insert = _standoff(ctx, slot) + INSERT
    ctx.motion.drive_distance(insert, ctx.cfg.robot["drive"]["approach_speed"])
    set_tine(ctx, slot.support_mm + lift["insert_gap"] + lift["lift_clearance"])
    ctx.motion.tick(0, 0)
    seated = ctx.motion.tel.box_seated
    ctx.motion.drive_distance(insert, -120)
    ctx.event("pick", slot=slot.name, seated=seated)
    if seated:
        ctx.carry_offset = ctx.cfg.robot["geometry"]["tine_x1"] - INSERT + 50
        set_tine(ctx, lift["carry_height"])
    return seated


def place(ctx: MissionContext, slot: SlotTarget) -> bool:
    lift = ctx.cfg.robot["lift"]
    set_tine(ctx, slot.support_mm + lift["insert_gap"] + lift["lift_clearance"])
    approach_slot(ctx, slot, see_box=False)
    insert = _standoff(ctx, slot) + INSERT
    ctx.motion.drive_distance(insert, ctx.cfg.robot["drive"]["approach_speed"])
    set_tine(ctx, slot.support_mm + lift["insert_gap"])
    ctx.motion.tick(0, 0)
    released = not ctx.motion.tel.box_seated
    ctx.motion.drive_distance(insert, -120)
    set_tine(ctx, lift["travel_height"])
    ctx.event("place", slot=slot.name, released=released)
    return released


# ---------------------------------------------------------------------------- end of run
def park(ctx: MissionContext) -> None:
    """Drive to the nearer charging station (any overlap with the yellow pad counts)."""
    p = ctx.motion.pose
    st = min(("A", "C"), key=lambda s: p.dist(ctx.graph.nodes[f"ST{s}"]))
    navigate(ctx, f"ST{st}")
    ctx.motion.halt()
    ctx.event("parked", station=st, pose=_p(ctx.motion.pose))
