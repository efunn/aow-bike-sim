"""The no-diff bike's model (docs/plans/no-diff-bike.md, stage A): a plain
rear tyre on input A alone, the omni wheel's ring and rollers gone.

WHAT INVALIDATES THIS FILE: `build_model._add_rear_tire` / `_add_drive_inputs`,
`params.derive_rear_tire`, or config/variants/no_diff*.yaml.
"""
import mujoco
import numpy as np
import pytest

from aow_sim.build_model import build_model
from aow_sim.params import DEFAULT_PARAMS, load_params

pytestmark = pytest.mark.geometry

NO_DIFF = DEFAULT_PARAMS.parent / "variants" / "no_diff.yaml"


@pytest.fixture(scope="module")
def plant():
    p = load_params(NO_DIFF)
    return p, build_model(params=p)


def test_the_rear_is_one_tyre(plant):
    p, m = plant
    names = {m.joint(j).name for j in range(m.njnt)}
    assert "hub_spin" in names and "ring_spin" not in names
    assert not any(n.startswith("roller_spin_") for n in names)
    g = m.geom("rear_tire")
    assert m.geom_contype[g.id] and m.geom_conaffinity[g.id]
    assert m.geom_priority[g.id] == 1
    # Its own contact, not the floor's average.
    want = p["sim"]["contact_parts"]["rear_tire"]["solref"]
    assert list(m.geom_solref[g.id]) == pytest.approx(want)
    # Sits on its radius: the mesh's lowest point under the axle.
    assert float(m.geom_rbound[g.id]) >= p["bike"]["rear_tire"]["radius"]


def test_input_a_turns_the_tyre_and_b_turns_nothing(plant):
    """The gearing: one tendon equality, hub = input A, with B's coefficient
    0 (the base's wrap, kept), and no ring."""
    _, m = plant
    names = {m.tendon(i).name for i in range(m.ntendon)}
    assert "gear_hub" in names and "gear_ring" not in names
    t = m.tendon("gear_hub")
    adr, num = int(m.tendon_adr[t.id]), int(m.tendon_num[t.id])
    coef = {m.joint(int(m.wrap_objid[k])).name: float(m.wrap_prm[k])
            for k in range(adr, adr + num)}
    assert coef == {"hub_spin": 1.0, "input_a_spin": -1.0, "input_b_spin": 0.0}


def test_the_tyre_needs_input_a_alone():
    p = load_params(NO_DIFF)
    p["drivetrain"]["mix_hub_b"] = 0.5
    with pytest.raises(ValueError, match="mix_hub"):
        build_model(params=p)


def test_lighter_than_the_built_bike(plant):
    _, m = plant
    built = build_model(params=load_params())
    assert m.body_subtreemass[1] < built.body_subtreemass[1] - 0.15
    assert np.isfinite(m.body_subtreemass[1])
