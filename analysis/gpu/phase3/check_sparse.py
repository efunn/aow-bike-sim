"""Does MJWarp with a SPARSE Jacobian step the GPU env the same as AUTO (dense
below 60 dofs, what every run has used)? A speed experiment's correctness
half (2026-12-09; perf_v7.sh times it).

Three envs from one seed: auto, auto again, sparse. The same random actions
go to all three. On CUDA the two autos differ already (float atomics,
MJWarp's constraint row order), and that drift is the YARDSTICK: sparse is
fine if it strays from auto no more than auto strays from itself. On the
CPU the yardstick is 0 and sparse should sit at float rounding.

  PYTHONPATH=src python analysis/gpu/phase3/check_sparse.py --nworld 256 --steps 50
"""
import argparse
import json

import numpy as np
import warp as wp

from aow_sim.gpu.env import GpuGeneralEnv


def main(a):
    wp.config.quiet = True
    wp.init()
    dev = "cuda:0" if wp.is_cuda_available() else "cpu"
    envs = {k: GpuGeneralEnv(a.config, nworld=a.nworld, seed=a.seed, device=dev, jacobian=j)
            for k, j in (("auto", "auto"), ("auto2", "auto"), ("sparse", "sparse"))}
    for e in envs.values():
        e.reset()
    q = {k: e.d.qpos.numpy() for k, e in envs.items()}
    rec = {"nworld": a.nworld, "device": str(wp.get_device(dev).name), "config": a.config,
           "reset_diff": float(np.abs(q["auto"] - q["sparse"]).max())}
    rng = np.random.default_rng(a.seed)
    na = envs["auto"].act_dim
    acts = {k: wp.zeros((a.nworld, na), dtype=float, device=dev) for k in envs}
    rows, rew = [], {k: 0.0 for k in envs}
    for k in range(a.steps):
        u = rng.uniform(-1, 1, (a.nworld, na)).astype(np.float32)
        for name, e in envs.items():
            acts[name].assign(u)
            _, r, _, _ = e.step(acts[name])
            rew[name] += float(r.numpy().sum())
        q = {n: e.d.qpos.numpy() for n, e in envs.items()}
        yard = np.abs(q["auto"] - q["auto2"]).max(axis=1)      # per world
        sp = np.abs(q["auto"] - q["sparse"]).max(axis=1)
        if k in (0, 1, 4, 9) or (k + 1) % 25 == 0:
            rows.append({"step": k + 1, "yard_med": float(np.median(yard)), "yard_max": float(yard.max()),
                         "sparse_med": float(np.median(sp)), "sparse_max": float(sp.max())})
    rec["rows"] = rows
    rec["reward_per_step"] = {n: round(v / (a.nworld * a.steps), 4) for n, v in rew.items()}
    print(json.dumps(rec))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="config/rl/rl_general_v7.yaml")
    ap.add_argument("--nworld", type=int, default=256)
    ap.add_argument("--steps", type=int, default=50)
    ap.add_argument("--seed", type=int, default=0)
    main(ap.parse_args())
