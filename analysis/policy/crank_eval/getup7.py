import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from concurrent.futures import ProcessPoolExecutor
D=np.degrees
def go(j):
    m,kind,side,seed,strength=j
    from judge2 import mk
    from aow_sim.control.general_env import extract_state
    env,f=mk(m,True,8.); lo=strength
    o,_=env.reset(seed=seed,options={"start":"propped" if kind=="stall" else kind,"side":side,"v_cmd":(0.,0.),"psi_cmd_rel":0.,"difficulty":1.})
    if strength: env._crank.strength=strength
    if kind=="stall":
        for k in range(150):
            g=D(env.data.ctrl[env._aid["wings"]]); o,*_=env.step(np.array([0,0,0,np.clip((side*88-g)/11.46,-.1,.1)]))
        env._heat=0.
    f.reset(); s0=np.sign(extract_state(env.data,env._p0).roll); h=0; still=0; up=None; over=False; te=tr=False; I=0
    while not(te or tr):
        o,_r,te,tr,i=env.step(f(o)); r=D(extract_state(env.data,env._p0).roll); h=max(h,env._heat); I=max(I,abs(env._crank.current))
        if r*s0<-25: over=True
        still=still+1 if abs(r)<(12 if kind=="stall" else 15) else 0
        if still==15 and up is None: up=(env._step-14)*.02
    return j,up,abs(r)<15 and not i["overload"],over,h,bool(i["overload"])
if __name__=="__main__":
    J=[(m,k,s,900+q,st) for m in sys.argv[1:] for k,sts in (("stuck",(0,)),("rest",(.8,1.,1.2)),("stall",(.7,1.,1.2))) for st in sts for s in(1,-1) for q in range(12)]
    R={}
    with ProcessPoolExecutor(8) as ex:
        for j,*x in ex.map(go,J): R.setdefault((j[0],j[1],j[4]),[]).append(x)
    for k,v in R.items():
        u=[x[0] for x in v if x[0]]; print("%-20s %-6s strength %-4s up and staying %2d/%d  time %.2f  went over the top %d  tripped %d  median peak heat %.2f"%(k[0],k[1],k[2] or "draw",sum(x[1] for x in v),len(v),np.median(u) if u else np.nan,sum(x[2] for x in v),sum(x[4] for x in v),np.median([x[3] for x in v])))
