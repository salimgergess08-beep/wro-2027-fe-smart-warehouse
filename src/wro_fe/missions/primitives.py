"""Reusable building blocks shared by all missions: navigation with cone re-planning, slot
approach with visual alignment, fork pick and place."""
from __future__ import annotations

import math

from ..control.motion import Abort
from ..geometry import Pose, SlotTarget, wrap_deg
from .context import MissionContext


INSERT_DEPTH = 75.0   # mm of tine under the box (box 100 deep, centre at 50); body stays 20 mm off the face


class LiftError(Abort):
    pass


# ---------------------------------------------------------------------------- lift
def lift_wait(ctx: MissionContext, carriage_mm: float, timeout_s: float = 6.0) -> None:
    ctx.io.lift_to(carriage_mm)
    t_end = ctx.io.now() + timeout_s
    ctx.motion.tick(0, 0)
    while ctx.motion.tel.lift_moving or abs(ctx.motion.tel.lift_mm - carriage_mm) > 0.5:
        if ctx.io.now() > t_end:
            raise LiftError(f"lift did not reach {carriage_mm:.1f} mm")
        ctx.motion.tick(0, 0)


def carriage_for(ctx: MissionContext, tine_underside_mm: float) -> float:
    """Tine underside height above the mat -> carriage position; raises if out of travel."""
    lift = ctx.cfg.robot["lift"]
    c = tine_underside_mm - lift["tine_offset"]
    if not (0.0 <= c <= lift["travel"]):
        raise LiftError(f"height {tine_underside_mm:.0f} mm is outside the lift range")
    return c


def reachable(ctx: MissionContext, slot: SlotTarget) -> bool:
    lift = ctx.cfg.robot["lift"]
    try:
        carriage_for(ctx, slot.support_mm + lift["insert_gap"] + lift["lift_clearance"])
        carriage_for(ctx, slot.support_mm + lift["insert_gap"])
        return True
    except LiftError:
        return False


# ---------------------------------------------------------------------------- navigation
def navigate(ctx: MissionContext, goal: str, speed: float | None = None, max_replans: int = 4) -> None:
    """Drive along the field graph to node `goal`, re-planning when a cone blocks an edge."""
    speed = speed or ctx.cfg.robot["drive"]["cruise_speed"]
    for _ in range(max_replans + 1):
        start = ctx.graph.nearest(ctx.motion.pose)
        path = ctx.graph.path(start, goal)
        if path is None:
            raise Abort(f"no path {start}->{goal} (blocked: {len(ctx.graph.blocked)})")
        ctx.event("path", nodes=path)
        blocked = _drive_path(ctx, path, speed)
        if not blocked:
            return
        ctx.graph.block(*blocked)
        ctx.event("cone_block", edge=list(blocked))
    raise Abort("too many re-plans")


def _drive_path(ctx: MissionContext, path: list[str], speed: float):
    nodes = ctx.graph.nodes
    for a, b in zip(path, path[1:]):
        pa, pb = nodes[a], nodes[b]
        hit = {"flag": False}

        def check(pose: Pose, pa=pa, pb=pb):
            for cx, cy in ctx.perception.cones_world(pose):
                if _near_segment(cx, cy, pose, pb, 140) and pose.dist(Pose(cx, cy)) < 700:
                    hit["flag"] = True
                    return False
            return True

        ctx.motion.go_to(Pose(pb.x, pb.y), speed, check=check)
        if hit["flag"]:
            ctx.motion.halt()
            # back up to the last node so the re-planned path starts from a known place
            ctx.motion.go_to(Pose(pa.x, pa.y), -abs(ctx.cfg.robot["drive"]["reverse_speed"]))
            return (a, b)
    return None


def _near_segment(px, py, a: Pose, b: Pose, r: float) -> bool:
    ax, ay, bx, by = a.x, a.y, b.x, b.y
    L2 = (bx - ax) ** 2 + (by - ay) ** 2
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * (bx - ax) + (py - ay) * (by - ay)) / L2))
    return math.hypot(px - (ax + t * (bx - ax)), py - (ay + t * (by - ay))) < r


# ---------------------------------------------------------------------------- slot approach
def approach_slot(ctx: MissionContext, slot: SlotTarget, see_box: bool) -> None:
    """Bring the robot square to `slot` with the fork tip `standoff` mm from the face.

    1. graph-navigate to the aisle end nearest the slot (or the workbench node)
    2. drive along the aisle to the slot's line and k-turn to face it
    3. correct lateral error with reverse S-shuffles, using the box seen by the camera if
       `see_box`, otherwise odometry only (placing: the carried box hides the target)
    """
    g = ctx.cfg.robot["geometry"]
    standoff = ctx.cfg.field["standoff"]
    entry = slot.aisle if slot.aisle == "WB" else ctx.graph.aisle_entry(slot.aisle, slot.face_y)
    navigate(ctx, entry)
    target = slot.align_pose(standoff, g["fork_tip_from_rear_axle"])
    e = ctx.graph.nodes[entry]
    # Start the multi-point turn at a point chosen so that the turn ENDS at the align pose:
    # predict the turn's displacement with the kinematic model and subtract it.
    travel_th = e.bearing_to(target) if e.dist(target) > 1 else e.th
    if slot.aisle != "WB":
        travel_th = 90.0 if target.y >= e.y else -90.0
    else:
        travel_th = 0.0 if target.x >= e.x else 180.0
    probe = Pose(target.x, target.y, travel_th)
    end = ctx.motion.predict_k_turn(probe, slot.approach_heading, first="reverse")
    line_pt = Pose(target.x - (end.x - probe.x), target.y - (end.y - probe.y))
    ctx.motion.go_to(line_pt, ctx.cfg.robot["drive"]["approach_speed"] * 2)
    ctx.motion.k_turn(slot.approach_heading, first="reverse")
    ctx.event("at_slot_line", slot=slot.name, pose=_p(ctx.motion.pose))
    for it in range(6):
        lat, fwd_err = _slot_error(ctx, slot, target, see_box)
        ctx.event("align", it=it, lateral=round(lat, 1), forward=round(fwd_err, 1))
        if abs(lat) <= 6 and abs(fwd_err) <= 20:
            break
        if abs(fwd_err) > 20:
            ctx.motion.drive_distance(abs(fwd_err) - 4, math.copysign(70, fwd_err))
        elif abs(lat) <= 22:
            _shuffle(ctx, lat, slot.approach_heading)
        else:
            _sidestep(ctx, lat, slot.approach_heading)
    ctx.motion.k_turn(slot.approach_heading, tol_deg=2.5, leg_mm=60, speed=120)


def _slot_error(ctx, slot: SlotTarget, target: Pose, see_box: bool) -> tuple[float, float]:
    """(lateral error, forward error) in mm, robot frame: + lateral = slot is to the left."""
    p = ctx.motion.pose
    lx, ly = p.to_local(target.x, target.y)
    if see_box:
        obs = None
        for _ in range(3):
            obs = ctx.perception.box_obs(slot.support_mm, slot.approach_heading) or obs
            ctx.motion.tick(0, 0)
        if obs is not None:
            g = ctx.cfg.robot["geometry"]
            standoff = ctx.cfg.field["standoff"]
            cam_to_tip = g["fork_tip_from_rear_axle"] - g["camera_x_from_rear_axle"]
            fwd = obs.range_mm - cam_to_tip - standoff
            # re-localise the robot from the box (the box position is known from the field model):
            # heading from the face tilt (only if plausible), then x/y from range + lateral
            if abs(obs.face_tilt_deg) < 25:
                ctx.motion.odom.correct(th=slot.approach_heading - obs.face_tilt_deg,
                                        imu_yaw=ctx.io.yaw_deg())
                p = ctx.motion.pose
                lx, ly = p.to_local(target.x, target.y)
            ctx.motion.odom.correct(*_relocalise(p, ly - obs.lateral_mm, lx - fwd))
            return obs.lateral_mm, fwd
    return ly, lx


def _relocalise(p: Pose, dlat: float, dfwd: float) -> tuple[float, float]:
    """Shift the pose estimate by (dfwd, dlat) expressed in the robot frame."""
    r = math.radians(p.th)
    return (p.x + dfwd * math.cos(r) - dlat * math.sin(r),
            p.y + dfwd * math.sin(r) + dlat * math.cos(r))


def _shuffle(ctx, lateral: float, heading: float) -> None:
    """Small sideways correction (<= ~15 mm) keeping the heading: reverse S-curve then drive
    forward straight. Two reverse arcs of length s with steer +d then -d shift the rear axle by
    about s^2 * tan(d) / L toward the robot's left for d > 0."""
    L = ctx.cfg.robot["geometry"]["wheelbase"]
    s = 75.0
    tan_d = min(0.62, abs(lateral) * L / (s * s))
    d = math.degrees(math.atan(tan_d)) * math.copysign(1, lateral)
    m = ctx.motion
    start0 = Pose(m.pose.x, m.pose.y, m.pose.th)
    for steer in (d, -d):
        start = Pose(m.pose.x, m.pose.y, m.pose.th)
        while start.dist(m.pose) < s:
            m.tick(-100, steer)
    m.halt(0.1)
    m.k_turn(heading, tol_deg=2.5, leg_mm=50, speed=100)
    # come back exactly as far as the S-curve moved us backwards along the heading
    back, _ = m.pose.to_local(start0.x, start0.y)
    if back > 5:
        m.drive_distance(back, 80)


def _sidestep(ctx, lateral: float, heading: float) -> None:
    """Large sideways correction in an aisle: turn to face along the aisle, drive, turn back.
    The two multi-point turns shift the robot themselves, so the drive distance is computed
    with the kinematic prediction: D = lateral - (shift caused by the two turns)."""
    m = ctx.motion
    side = heading + (90 if lateral > 0 else -90)
    p0 = Pose(m.pose.x, m.pose.y, m.pose.th)
    p1 = m.predict_k_turn(p0, side, tol_deg=3, first="reverse")
    p2 = m.predict_k_turn(p1, heading, tol_deg=3, first="reverse")
    turn_shift = p0.to_local(p2.x, p2.y)[1]          # left shift of p2 in p0's frame
    drive = abs(lateral) - math.copysign(1, lateral) * turn_shift
    m.k_turn(side, tol_deg=3, first="reverse")
    if abs(drive) > 3:
        m.drive_distance(abs(drive), math.copysign(90, drive))
    m.k_turn(heading, tol_deg=3, first="reverse")


# ---------------------------------------------------------------------------- fork actions
def pick(ctx: MissionContext, slot: SlotTarget) -> bool:
    lift = ctx.cfg.robot["lift"]
    standoff = ctx.cfg.field["standoff"]
    lift_wait(ctx, carriage_for(ctx, slot.support_mm + lift["insert_gap"]))
    approach_slot(ctx, slot, see_box=True)
    insert = standoff + INSERT_DEPTH
    ctx.motion.drive_distance(insert, 80)
    lift_wait(ctx, carriage_for(ctx, slot.support_mm + lift["insert_gap"] + lift["lift_clearance"]))
    ctx.motion.tick(0, 0)
    seated = ctx.motion.tel.box_seated
    ctx.motion.drive_distance(insert + 40, -120)
    ctx.event("pick", slot=slot.name, seated=seated)
    return seated


def place(ctx: MissionContext, slot: SlotTarget) -> bool:
    lift = ctx.cfg.robot["lift"]
    standoff = ctx.cfg.field["standoff"]
    lift_wait(ctx, carriage_for(ctx, slot.support_mm + lift["insert_gap"] + lift["lift_clearance"]))
    approach_slot(ctx, slot, see_box=False)
    insert = standoff + INSERT_DEPTH
    ctx.motion.drive_distance(insert, 80)
    lift_wait(ctx, carriage_for(ctx, slot.support_mm + lift["insert_gap"]))
    ctx.motion.tick(0, 0)
    released = not ctx.motion.tel.box_seated
    ctx.motion.drive_distance(insert + 40, -120)
    lift_wait(ctx, carriage_for(ctx, max(slot.support_mm, 45) + lift["insert_gap"]))
    ctx.event("place", slot=slot.name, released=released)
    return released


def _p(p: Pose) -> list:
    return [round(p.x), round(p.y), round(p.th, 1)]
