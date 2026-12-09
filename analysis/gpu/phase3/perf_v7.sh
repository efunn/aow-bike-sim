#!/bin/bash
# v7's speed questions on a pod, AFTER a smoke launch has built ~/puffer
# (scripts/gpu.sh up ... SEEDS=1 TRAIN_S=150 CONFIG=config/rl/rl_general_v7.yaml):
# (2026-12-09, before the 4-seed v7 run)
#
#   1. check_sparse.py: does MJWarp with a SPARSE Jacobian step the crank env
#      like AUTO (dense), measured against AUTO's own run-to-run drift?
#   2. bench_env.py: env-only policy steps/s, AUTO vs SPARSE, 4k and 16k worlds
#   3. bench_seeds.sh: real `puffer train`, 1 run vs 4 under MPS, 120 s each,
#      AUTO then SPARSE (the setting is baked into each exported graph)
#
#   ssh ... 'cd ~/aow && (nohup bash analysis/gpu/phase3/perf_v7.sh > perf.log 2>&1 < /dev/null &)'
#
# Results in results/perf/; results/perf/ALL_DONE last.
cd ~/aow
. ~/venv/bin/activate
export PATH=/usr/local/cuda/bin:$PATH PYTHONPATH=src
CFG=config/rl/rl_general_v7.yaml
P=results/perf
mkdir -p $P
t() { echo "{\"step\":\"$1\",\"t\":$(date +%s)}" >> $P/timings.jsonl; }
t check_sparse
python analysis/gpu/phase3/check_sparse.py --config $CFG --nworld 4096 --steps 50 \
    > $P/check_sparse.json 2> $P/check_sparse.err
for j in auto sparse; do
    t bench_env_$j
    AOW_GPU_JACOBIAN=$j python analysis/gpu/phase2/bench_env.py --config $CFG \
        --nworld 4096 16384 --seconds 15 --out $P/bench_env.jsonl >> $P/bench_env.log 2>&1
done
for j in auto sparse; do
    t seeds_$j
    AOW_GPU_JACOBIAN=$j OUT=$P/seeds_$j COUNTS=1 MPS_COUNTS=4 TRAIN_S=120 CONFIG=$CFG \
        bash analysis/gpu/phase3/bench_seeds.sh > $P/seeds_$j.log 2>&1
done
t end
echo ALL > $P/ALL_DONE
