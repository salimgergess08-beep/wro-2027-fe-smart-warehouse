import math

from wro_fe.config import Config
from wro_fe.control.motion import Motion
from wro_fe.control.odometry import Odometry
from wro_fe.geometry import Pose, rack_slot, workbench_slot, wrap_deg
from wro_fe.hal.pico_link import parse_telemetry
from wro_fe.hal.sim_io import SimIO
from wro_fe.planning.graph import FieldGraph

CFG = Config.load()


def test_wrap():
    assert wrap_deg(190) == -170 and wrap_deg(-180) == 180 and wrap_deg(360) == 0


def test_graph_path_and_cone_replan():
    g = FieldGraph(CFG.field)
    p = g.path("START", "PARK")
    assert p[0] == "START" and p[-1] == "PARK"
    for a, b in zip(p, p[1:]):
        g.block(a, b)
        break
    assert g.path("START", "PARK") is None or g.path("START", "PARK") != p


def test_graph_detour_through_north_aisles():
    g = FieldGraph(CFG.field)
    g.block("J1", "J2")
    p = g.path("J1", "J2")
    assert p is not None and "A1N" in p and "A2N" in p


def test_rack_slot_geometry():
    s = rack_slot(CFG.field, "R1", "E", 0, 2)
    assert s.approach_heading == 180.0 and s.support_mm == 225
    assert s.face_x == CFG.field["racks"]["R1"]["x"] + 60
    a = s.align_pose(60, 261)
    assert math.isclose(a.x, s.face_x + 321) and a.th == 180.0
    w = workbench_slot(CFG.field, 0)
    assert w.approach_heading == 270.0 and w.support_mm == 45


def test_telemetry_parse():
    t = parse_telemetry("T 1234 -55 101.5 -3.0 93.5 7 812")
    assert t.enc_count == -55 and t.lift_homed and t.lift_moving and t.box_seated
    assert not t.motor_fault and parse_telemetry("garbage") is None


def test_odometry_straight_and_arc():
    o = Odometry(Pose(0, 0, 0), 130, mm_per_count=1.0)
    o.update(0, 0, 0.0)
    o.update(1000, 0, 0.0)
    assert abs(o.pose.x - 1000) < 1e-6 and abs(o.pose.y) < 1e-6
    o2 = Odometry(Pose(0, 0, 0), 130, mm_per_count=1.0)
    o2.update(0, 20, None)
    for i in range(1, 101):
        o2.update(i * 5, 20, None)       # 500 mm at 20 deg steer, model heading only
    expected = math.degrees(500 * math.tan(math.radians(20)) / 130)
    assert abs(o2.pose.th - wrap_deg(expected)) < 0.5


def test_k_turn_prediction_matches_sim():
    io = SimIO(CFG.robot, Pose(1000, 1000, 90), noise=False)
    m = Motion(io, CFG.robot, Pose(1000, 1000, 90))
    pred = m.predict_k_turn(Pose(1000, 1000, 90), 180, first="reverse")
    m.k_turn(180, first="reverse")
    assert abs(wrap_deg(io.true.th - 180)) <= 4
    assert math.hypot(io.true.x - pred.x, io.true.y - pred.y) < 25


def test_follow_segment_reverse_and_forward():
    io = SimIO(CFG.robot, Pose(0, 30, 0), noise=False)
    m = Motion(io, CFG.robot, Pose(0, 30, 0))
    m.follow_segment(Pose(0, 0), Pose(1500, 0), 400)
    assert abs(io.true.y) < 15 and io.true.x > 1450
    m.follow_segment(Pose(io.true.x, 0), Pose(500, 0), -200)
    assert abs(io.true.y) < 20 and io.true.x < 560
