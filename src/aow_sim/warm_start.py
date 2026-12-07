"""Start a training run from an exported move instead of from nothing
(`algo.start_from: {move: NAME, critic_steps: N}`).

For the ride-and-get-up runs (docs/plans/wings-in-the-policy.md): from scratch
they find the blade before they find balance, so start from a policy that
balances. It takes a MinGRU move, a PufferLib one included, into a MemoryPolicy
of the same shape (`algo.memory.hidden` and `net_arch: {pi: [], vf: [...]}` for
a PufferLib actor, which has no layers after its MinGRU).

THE NEW INPUTS AND OUTPUTS START AT ZERO. Inputs are matched by NAME; one the
move never had (the crank's angle) gets zero weights, and so does an action it
never had, the crank's, which is then "stow while riding, get up when over"
(general_spec.crank_goal). So the run starts as the old policy, exactly.

The move's own input scaling is FROZEN (the weights were learned through it;
a PufferLib move has none). A move has no critic: for `critic_steps` only the
critic learns, or its first, random advice would undo the policy.
"""

from __future__ import annotations

import numpy as np
import torch as th
from stable_baselines3.common.callbacks import BaseCallback

from .control.flick import load_move
from .control.general_spec import obs_layout_for
from .control.policy import MinGRUPolicy
from .recurrent_ppo import MemoryPolicy

FROZEN = 1e12      # an observation count no run adds to


def load_actor(model, venv, move: str) -> None:
    """Copy `move`'s actor into `model.policy`, and its scaling into `venv`
    (a VecNormalize over GeneralEnvs, which name their own inputs)."""
    src, pol = load_move(move), model.policy
    if not (isinstance(src, MinGRUPolicy) and isinstance(pol, MemoryPolicy)):
        raise ValueError(f"start_from {move}: needs a MinGRU move and algo.memory")
    old, new = list(obs_layout_for(src)), list(venv.get_attr("obs_layout", 0)[0])
    if set(old) - set(new):
        raise ValueError(f"start_from {move}: it needs {sorted(set(old) - set(new))}, "
                         "which this run does not observe")
    hidden = [m for m in pol.mlp_extractor.policy_net if isinstance(m, th.nn.Linear)]
    if len(hidden) != len(src.layers) - 1:
        raise ValueError(f"start_from {move}: {len(src.layers) - 1} actor layers "
                         f"after the memory, net_arch has {len(hidden)}")
    W, b = src.layers[-1]
    n, nb = W.shape[0], model.action_space.shape[0]
    mine = np.asarray(venv.get_attr("bounds", 0)[0].to_list())
    if not np.allclose(mine[:n], src.bounds.to_list()[:n]):
        raise ValueError(f"start_from {move}: its action bounds "
                         f"{src.bounds.to_list()[:n]} are not this run's {mine[:n]}")
    ix = [new.index(x) for x in old]
    enc = np.zeros((src.hidden, len(new)))
    enc[:, ix] = src.enc[0]
    head_W, head_b = np.zeros((nb, W.shape[1])), np.zeros(nb)
    head_W[:n], head_b[:n] = W, b

    def put(mod, w, bias):
        with th.no_grad():
            for p, v in ((mod.weight, w), (mod.bias, bias)):
                if tuple(p.shape) != np.shape(v):
                    raise ValueError(f"start_from {move}: {np.shape(v)} weights "
                                     f"into {tuple(p.shape)}")
                p.copy_(th.as_tensor(np.asarray(v), dtype=p.dtype))

    put(pol.encoder, enc, src.enc[1])
    put(pol.memory.lin, *src.mem)
    for mod, (w, bias) in zip(hidden, src.layers[:-1]):
        put(mod, w, bias)
    put(pol.action_net, head_W, head_b)
    mean, var = np.zeros(len(new)), np.ones(len(new))
    mean[ix], var[ix] = src.obs_mean, src.obs_var
    venv.obs_rms.mean, venv.obs_rms.var, venv.obs_rms.count = mean, var, FROZEN
    print(f"started from {move}: {len(old)} inputs, {n} actions; new "
          f"{[x for x in new if x not in old]}, {nb - n} action(s), at zero")


class CriticFirst(BaseCallback):
    """Hold the actor still until `steps` timesteps, while the critic learns
    what the policy it is judging earns."""

    def __init__(self, steps: int):
        super().__init__()
        self.steps = steps

    def _on_step(self) -> bool:
        return True

    def _on_rollout_end(self) -> None:          # the update comes next
        pol = self.model.policy
        free = self.num_timesteps >= self.steps
        for p in (*pol.encoder.parameters(), *pol.memory.parameters(),
                  *pol.mlp_extractor.policy_net.parameters(),
                  *pol.action_net.parameters(), pol.log_std):
            p.requires_grad_(free)
