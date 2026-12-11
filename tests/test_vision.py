import math

import numpy as np
import pytest

from synth import item_image, make_card, multi_card_scene, place_in_scene
from wro_fe.config import Config
from wro_fe.vision import dot_cards, items
from wro_fe.vision.common import CameraModel

CFG = Config.load()
DC = CFG.dot_cards


@pytest.mark.parametrize("unit", range(1, 10))
@pytest.mark.parametrize("angle", [0, 12, -15, 180])
def test_official_dot_cards(unit, angle):
    """Every official card (patterns from the Dot Cards PDF) decodes to its rack unit, also when
    the card lies rotated by 180 degrees."""
    scene = place_in_scene(make_card(DC["patterns"][unit]), angle=angle, seed=unit)
    r = dot_cards.read_card(scene, DC)
    assert r is not None, "card not found"
    u, ok = dot_cards.unit_of(r, DC)
    assert u == unit and ok


def test_pattern_mismatch_flagged():
    r = dot_cards.read_card(place_in_scene(make_card("110000000")), DC)   # 2 dots, wrong layout
    u, ok = dot_cards.unit_of(r, DC)
    assert u == 2 and not ok


def test_three_cards_in_one_frame_and_empty_area():
    keys = [DC["patterns"][7], DC["patterns"][2], None]          # area 6 stays empty in Mission 1
    reads = dot_cards.read_cards(multi_card_scene(keys), DC)
    reads.sort(key=lambda r: r.corners[:, 0].mean())
    assert [dot_cards.unit_of(r, DC)[0] for r in reads] == [7, 2]


def test_no_card_returns_none():
    assert dot_cards.read_card(np.full((480, 640, 3), 50, np.uint8), DC) is None


def test_vote_units():
    assert dot_cards.vote_units([4, 4, 4, None, 7]) == (4, 0.6)
    assert dot_cards.vote_units([None, None]) == (None, 0.0)


@pytest.mark.parametrize("kind", ["block", "cylinder", "pyramid"])
def test_product_classifier(kind):
    found = items.detect_items(item_image(kind), CFG.vision)
    assert found and found[0][0] == kind


def test_camera_projection_round_trip():
    cam = CameraModel(640, 480, 102, 400, 45)
    for fwd, left, z in [(300, 0, 0), (450, -120, 45), (250, 80, 225)]:
        u, v = cam.project(fwd, left, z)
        f2, l2 = cam.plane_point(u, v, z)
        assert math.isclose(f2, fwd, abs_tol=1.0)
        assert math.isclose(l2, left, abs_tol=0.12 * abs(left) + 1)
