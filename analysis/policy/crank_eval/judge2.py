"""grid (randomization off, then on), get-ups with randomization on, and a 60 s drive
from standing on a blade with changing commands. Crank movement in all."""
import sys, copy, numpy as np
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0,"analysis/policy")
from blade_slap import measure, reversals
CFG="config/rl/rl_general_rate2.yaml"
def mk(move, rand, secs=None):
    from aow_sim.control.flick import load_move
    from aow_sim.control.general_env import GeneralEnv,_load_rl_config
    from aow_sim.eval_general import _eval_cfg
    raw=_load_rl_config(CFG); cfg=_eval_cfg(raw); pol=load_move(move)
    if rand: cfg["randomization"]=copy.deepcopy(raw["randomization"])
    cfg["env"].update(crank=pol.crank, obs_prev_swing=pol.obs_prev_swing,
                      wing_max_deg=pol.wing_max_deg)
    cfg["env"]["action_bounds"]["wing_rate_max"]=float(pol.bounds.wing_rate_max)
    if secs: cfg["env"]["max_episode_s"]=secs
    env=GeneralEnv(rl_cfg=cfg,seed=0); sc=np.array(pol.bounds.to_list())
    import os
    if os.environ.get("ZERO_DIFF"):     # the differential forced to 0 (fed back as 0)
        def f(o):
            a=np.asarray(pol.action(o),float)/sc; a[2]=0.0; return a
    else:
        f=lambda o: np.asarray(pol.action(o))/sc
    f.reset=pol.reset
    return env,f
def grid(j):
    from aow_sim.eval_general import _eval_episodes, eval_cmds
    move,rand,_=j; env,f=mk(move,rand); cm=eval_cmds(env.v_max if hasattr(env,"v_max") else 1.2)
    out=[]
    for rep in range(6 if rand else 1):
        if rand:
            r0=env.reset; 
            env.reset=lambda seed=None,options=None,_r=type(env).reset,k=rep:_r(env,seed=seed+1000*k,options=options)
        m,rows=_eval_episodes(env,f,cm); out.append((m,rows))
    return j,out
def run(j):
    """one episode: kind rest/falling/propped, drive or hold"""
    from aow_sim.control.general_env import extract_state
    move,kind,side,seed,drive=j; secs=60. if drive else 8.
    env,f=mk(move,True,secs); rng=np.random.default_rng(seed)
    def cmds():
        c=rng.integers(5)
        return [(0,0,0),(rng.uniform(.2,1.0),0,0),(-rng.uniform(.2,.6),0,0),(0,0,rng.uniform(-170,170)),(rng.uniform(.2,1.),0,rng.uniform(-120,120))][c]
    o,_=env.reset(seed=seed,options={"v_cmd":(0.,0.),"psi_cmd_rel":0.,"difficulty":1.,"start":kind,"side":side})
    if drive: env._next_resample=4.0   # the env's own command draws from here
    f.reset(); cr=[];ro=[];done=False;info={}
    while not done:
        o,_r,te,tr,info=env.step(f(o)); done=te or tr
        cr.append(np.degrees(env.data.qpos[env._wj])); ro.append(np.degrees(extract_state(env.data,env._p0).roll))
    ro=np.abs(ro)
    return j,dict(up=info["ups"]>0,stay=bool(info["success"] and not info["overload"]),falls=info["falls"],over=bool(info["overload"]),t_up=info["t_up"],
        rev=reversals(cr)/(len(cr)*.02),T=len(cr)*.02,down=(ro>25).mean(), heat=info.get("heat"))
if __name__=="__main__":
    ms=sys.argv[1:]
    with ProcessPoolExecutor(8) as ex:
        G=list(ex.map(grid,[(m,r,0) for m in ms for r in (0,1)]))
        for (m,r,_),out in G:
            a=lambda k:np.nanmean([x[0][k] for x in out if x[0].get(k) is not None])
            print(f"{m:20s} rand={r} surv {a('survive_rate'):.3f} track {a('track'):.3f} geo {a('track_geo'):.3f} vel {a('vel_err'):.3f} head {a('head_err_deg'):.1f} drift {a('drift_m'):.3f} fwd {a('speed_ratio_fwd'):.2f} rev {a('speed_ratio_rev'):.2f} asym {a('turn_asym'):.2f} wing {a('wing_deg'):.0f}")
            if not r:
                for q in out[0][1]: print("    ",tuple(round(float(c),2) for c in q["cmd"]),"track",round(q["track"],2),"fell",q["fell"])
        J=[(m,k,s,100+i,False) for m in ms for k in("rest","falling","propped") for s in(1,-1) for i in range(20)]
        J+=[(m,"propped",s,300+i,True) for m in ms for s in(1,-1) for i in range(12)]
        R={}
        for j,x in ex.map(run,J): R.setdefault((j[0],"drive60" if j[4] else j[1],j[2]),[]).append(x)
        for k,v in R.items():
            a=lambda n:np.mean([x[n] for x in v])
            print(f"{k[0]:20s} {k[1]:8s} {k[2]:+d} n={len(v)} up {a('up'):.2f} stay {a('stay'):.2f} falls {a('falls'):.2f} overload {a('over'):.2f} t_up {np.nanmedian([x['t_up'] if x['up'] else np.nan for x in v]):.2f} rev/s {a('rev'):.2f} T {a('T'):.0f} down {a('down'):.3f}")
