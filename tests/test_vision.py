import pytest

from synth import item_image, make_card, place_in_scene
from wro_fe.config import Config
from wro_fe.vision import dot_cards, items

CFG = Config.load().dot_cards
VCFG = Config.load().vision


@pytest.mark.parametrize("bits", ["100010001", "111000000", "010111010", "101000101", "000010000"])
@pytest.mark.parametrize("angle", [0, 15, -20])
def test_dot_card_read(bits, angle):
    cfg = dict(CFG, rotation_invariant=False)
    scene = place_in_scene(make_card(bits), angle=angle, seed=hash(bits) % 100)
    r = dot_cards.read_card(scene, cfg)
    assert r is not None, "card not found"
    assert r.key == bits
    assert r.count == bits.count("1")


def test_dot_card_rotation_invariant():
    cfg = dict(CFG, rotation_invariant=True)
    a = dot_cards.read_card(place_in_scene(make_card("110000001"), angle=5), cfg)
    b = dot_cards.read_card(place_in_scene(make_card("110000001"), angle=185), cfg)
    assert a.key == b.key


def test_coloured_dots():
    r = dot_cards.read_card(place_in_scene(make_card("101000000", colour=(30, 30, 220))), CFG)
    assert r.colors.get("red") == 2


def test_no_card_returns_none():
    import numpy as np
    assert dot_cards.read_card(np.full((480, 640, 3), 50, np.uint8), CFG) is None


def test_vote_and_lookup():
    reads = [dot_cards.CardReading("101", 2, {}, None)] * 4 + [None]
    key, agree = dot_cards.vote(reads)
    assert key == "101" and agree == 0.8
    assert dot_cards.lookup("101", {"table": {"101": {"rack": "R1"}}}) == {"rack": "R1"}
    assert dot_cards.lookup("111", {"table": {}}) is None


@pytest.mark.parametrize("kind", ["cube", "cylinder", "pyramid"])
def test_item_classifier(kind):
    found = items.detect_items(item_image(kind), VCFG)
    assert found and found[0][0] == kind
