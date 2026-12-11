import math

from wro_fe.config import Config
from wro_fe.control.motion import Motion
from wro_fe.control.odometry import Odometry
from wro_fe.geometry import Pose, serving_aisle, unit_slot, workbench_slot, wrap_deg
from wro_fe.hal.pico_link import parse_telemetry
from wro_fe.hal.sim_io import SimIO
from wro_fe.planning.graph import FieldGraph

CFG = Config.load()
F = CFG.field


def test_wrap():
    assert wrap_deg(190) == -170 and wrap_deg(-180) == 180 and wrap_deg(360) == 0


def test_field_matches_official_layout():
    """GaR p.8 Fig.3: 563 | 120 | 400 | 120 | 400 | 120 | 563 across 2286 mm; racks 960 long."""
    d = F["objects"]["rack"]["depth"] / 2
    edges = [0]
    for r in (1, 2, 3):
        edges += [F["rows"][r]["x"] - d, F["rows"][r]["x"] + d]
    edges.append(F["mat"]["x_size"])
    gaps = [b - a for a, b in zip(edges, edges[1:])]
    assert gaps == [563, 120, 400, 120, 400, 120, 563]
    assert F["rack_y"][1] - F["rack_y"][0] == 960 and F["rack_y"][0] == 400
    for a in F["aisles"].values():                      # travel line 200 mm from the rack front
        assert a["x0"] < a["travel_x"] < a["x1"]


def test_every_row_reachable_in_both_layouts():
    for blocked in F["blocked_configs"]:
        g = FieldGraph(F)
        for a in blocked:
            g.block_aisle(a)
        for row in (1, 2, 3):
            aisle = serving_aisle(F, row, blocked)
            assert aisle not in blocked
            for u in range(3 * row - 2, 3 * row + 1):
                path = g.path("STA", unit_slot(F, u, aisle).node)
                assert path is not None
                assert not any(n.startswith(f"A{b}") for b in blocked for n in path)


def test_unit_slot_geometry():
    s = unit_slot(F, 1, 1)                 # row 1 from aisle 1: robot faces +x
    assert s.approach_heading == 0.0 and s.face_x == 573 and s.face_y == 1200 and s.support_mm == 225
    a = s.align_pose(F["rack_standoff"], 170)
    assert math.isclose(a.x, F["aisles"][1]["travel_x"]) and a.y == 1200
    s4 = unit_slot(F, 6, 3)                # row 2 from aisle 3: robot faces -x
    assert s4.approach_heading == 180.0 and s4.face_x == 1193 and s4.face_y == 560
    assert math.isclose(s4.align_pose(F["rack_standoff"], 170).x, F["aisles"][3]["travel_x"])
    w = workbench_slot(F, 1143, "WB2", "W2")
    assert w.approach_heading == 90.0 and w.support_mm == 45


def test_turn_radius_rule():
    """Every point incl. the tine tip and a carried box stays within r_max (aisle half-width 200,
    so >= 20 mm clearance when turning on the travel line)."""
    g = CFG.robot["geometry"]
    io = SimIO(CFG.robot, Pose(0, 0, 0), noise=False)
    pts = [io.true.to_local(x, y) for x, y in io.footprint()]
    pts += [(g["tine_x1"], 15), (g["tine_x1"], -15)]            # 30 mm tine
    from wro_fe.missions.primitives import INSERT
    box_c = g["tine_x1"] - INSERT + 50                          # carried box centre
    pts += [(box_c + 50, 40), (box_c + 50, -40)]
    assert max(math.hypot(x, y) for x, y in pts) <= g["r_max"] < 200


def test_telemetry_parse():
    t = parse_telemetry("T 1234 -55 60 101.5 99.0 93.5 71 812 790")
    assert t.enc_l == -55 and t.enc_r == 60 and t.lift_homed and t.lift_moving and t.box_seated
    assert t.estop and not t.motor_fault and parse_telemetry("garbage") is None


def test_odometry_straight_and_spin():
    o = Odometry(Pose(0, 0, 0), 200, mm_per_count=1.0)
    o.update(0, 0, None)
    o.update(1000, 1000, None)
    assert abs(o.pose.x - 1000) < 1e-6 and abs(o.pose.y) < 1e-6
    o2 = Odometry(Pose(0, 0, 0), 200, mm_per_count=1.0)
    o2.update(0, 0, None)
    quarter = math.pi * 200 / 4                         # each wheel's arc for a 90 deg spin
    o2.update(-quarter, quarter, None)
    assert abs(o2.pose.th - 90) < 1e-6 and math.hypot(o2.pose.x, o2.pose.y) < 1e-6


def _sim(pose):
    io = SimIO(CFG.robot, pose, noise=False)
    return io, Motion(io, CFG.robot, pose)


def test_turn_in_place_accuracy():
    io, m = _sim(Pose(1000, 1000, 90))
    for h in (180, -90, 0, 90):
        m.turn_to(h, tol_deg=0.5)
        assert abs(wrap_deg(io.true.th - h)) < 1.0
    assert math.hypot(io.true.x - 1000, io.true.y - 1000) < 1.0      # turns ON the spot


def test_follow_segment_forward_and_reverse():
    io, m = _sim(Pose(0, 30, 0))
    m.follow_segment(Pose(0, 0), Pose(1500, 0), 500)
    assert abs(io.true.y) < 8 and abs(io.true.x - 1500) < 15
    m.follow_segment(Pose(io.true.x, 0), Pose(500, 0), -300)
    assert abs(io.true.y) < 8 and abs(io.true.x - 500) < 15


def test_shift_sideways():
    io, m = _sim(Pose(500, 500, 0))
    m.shift_sideways(12.0)
    assert abs(io.true.y - 512) < 2.5 and abs(io.true.x - 500) < 2.5 and abs(io.true.th) < 1
