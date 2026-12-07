"""Starting a run from an exported move (src/aow_sim/warm_start.py): step 0 is
the old policy exactly, and it stays so while only the critic learns."""
import numpy as np
import pytest

pytestmark = pytest.mark.trainer
CFG = "config/rl/rl_general_from_ride.yaml"


def _model():
    import torch
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    from aow_sim.recurrent_ppo import MemoryPolicy, RecurrentSmoothPPO
    cfg = _load_rl_config(CFG)
    a = cfg["algo"]
    cfg["env"]["start_down"]["p"] = 0.0                # no pool to drop
    venv = VecNormalize(DummyVecEnv([lambda: GeneralEnv(rl_cfg=cfg, seed=0)]))
    m = RecurrentSmoothPPO(
        MemoryPolicy, venv, n_steps=64, batch_size=64, n_epochs=1, bptt=32,
        smooth={"bound": 0.1, "temporal": 0.04, "second": 0.0}, seed=0,
        policy_kwargs=dict(net_arch=dict(a["net_arch"]), activation_fn=torch.nn.Tanh,
                           memory_hidden=a["memory"]["hidden"],
                           log_std_init=a["log_std_init"]))
    return m, venv, a["start_from"]["move"]


def test_it_starts_as_the_move_and_the_critic_learns_first():
    from aow_sim.control.flick import load_move
    from aow_sim.recurrent_ppo import sb3_actor
    from aow_sim.warm_start import CriticFirst, load_actor
    m, venv, name = _model()
    load_actor(m, venv, name)
    src = load_move(name)
    from aow_sim.control.general_spec import obs_layout_for
    new = list(venv.get_attr("obs_layout", 0)[0])
    ix = [new.index(x) for x in obs_layout_for(src)]
    assert len(new) == 22 and len(ix) == 20

    def worst():
        act, rng, w = sb3_actor(m, venv), np.random.default_rng(1), 0.0
        act.reset(), src.reset()
        for _ in range(40):                            # one sequence: the memory
            o = rng.normal(size=22) * 0.5
            got = act(o.astype(np.float32))
            w = max(w, np.abs(got[:3] - np.clip(src.mean(o[ix]), -1, 1)).max(), abs(got[3]))
        return w

    assert worst() < 1e-5                # the same actions, the crank at zero
    critic = [p.detach().clone() for p in m.policy.value_net.parameters()]
    m.learn(64, callback=CriticFirst(100))             # 64 < 100: held
    assert worst() < 1e-5
    assert any((a != b).any() for a, b in zip(critic, m.policy.value_net.parameters()))
    m.learn(64, callback=CriticFirst(100), reset_num_timesteps=False)    # 128: free
    assert worst() > 1e-5
