"""hw/power_watch.py, the 5 V wiggle test: the parts that need no Pi."""
import pytest

from aow_sim.hw import power_watch as P

pytestmark = pytest.mark.pure


def test_the_register():
    assert P.parse_throttled("throttled=0x50005\n") == 0x50005
    assert 0x50005 & P.UV_NOW and 0x50005 & P.UV_SINCE_BOOT
    assert not 0x50000 & P.UV_NOW, "since boot only is not now"


def test_spells():
    assert P.spells([(0, False), (1, True), (2, True), (3, False), (4, True), (5, True)]) \
        == [(1, 2), (4, 1)]
    assert P.spells([]) == [] and P.spells([(0, False)]) == []


def test_watch_names_the_step_once_a_spell():
    t, said = [0.0], []
    reads = iter([0x0, 0x50005, 0x50005, 0x50000, 0x50001, 0x50000] + [0x50000] * 50)
    r = P.watch("5 V jumper", 1.0, read=lambda: next(reads), clock=lambda: t[0],
                sleep=lambda s: t.__setitem__(0, t[0] + s),
                say=lambda m, **k: said.append(m))
    assert r["spells"] == 2 == len(said)
    assert all("5 V jumper" in m for m in said)
    assert r["low_s"] == pytest.approx(0.3)
    assert "<--" in P.table([r])
