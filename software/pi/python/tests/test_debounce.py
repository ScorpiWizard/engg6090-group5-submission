import pytest

from g5vision.traffic_light import Debouncer


def feed(d, states):
    return [d.update(s, 1.0)[0] for s in states]


def test_needs_three_of_five():
    d = Debouncer()
    assert feed(d, ["red", "red"]) == ["none", "none"]
    assert d.update("red")[0] == "red"


def test_single_glitch_does_not_flip():
    d = Debouncer()
    feed(d, ["red"] * 5)
    assert feed(d, ["green", "red", "none", "red"]) == ["red"] * 4


def test_switch_after_three():
    d = Debouncer()
    feed(d, ["red"] * 5)
    assert feed(d, ["green", "green", "green"]) == ["red", "red", "green"]


def test_conf_reflects_agreement():
    d = Debouncer()
    for _ in range(5):
        state, conf = d.update("red", 0.9)
    assert (state, conf) == ("red", 0.9)
    d.update("green", 0.9)
    d.update("green", 0.9)
    assert d.update("red", 0.9) == ("red", 0.54)  # 3 of 5 agree


def test_reset_and_bad_args():
    d = Debouncer()
    feed(d, ["red"] * 3)
    d.reset()
    assert d.state == "none"
    with pytest.raises(ValueError):
        Debouncer(n=6, m=5)
