import sys; sys.path[:0]=["analysis/policy"]
import numpy as np
from concurrent.futures import ProcessPoolExecutor
from crank_commands import make_env
GAPS=(None,0.3,0.5,0.8)
def go(j):
    m,v,side,sgn,gap=j
    env,pol,act=make_env(m,"config/rl/rl_general_rate2.yaml",30.); pol.reset()
    o,_=env.reset(seed=10,options={"start":"propped","side":side,"v_cmd":(v,0.),"psi_cmd_rel":0.,"difficulty":1.})
    env._next_resample=1e9
    h=[]; base=env._psi_cmd
    for k in range(int(11/.02)):
        t=k*.02
        if v and k==0: pass
        a=0.
        if t>=3: a=np.pi if gap is None else np.pi/2*(1+(t>=3+gap-1e-9))
        env._psi_cmd=base+sgn*a
        o,r,te,tr,i=env.step(act(o)); h.append(i["head_err_deg"])
        if te or tr: break
    return j,np.mean(h[-50:]),i["falls"]
if __name__=="__main__":
    ms=sys.argv[1:]
    J=[(m,v,s,g,q) for m in ms for v in (0.,.6) for q in GAPS for s in(-1,1) for g in (1,-1)]
    R={}
    with ProcessPoolExecutor(8) as ex:
        for j,h,f in ex.map(go,J): R.setdefault((j[0],j[1],j[4]),[]).append((round(h),f))
    for k,v in R.items(): print(k,"turned round",sum(x[0]<30 for x in v),"/",len(v),[x[0] for x in v],"falls",sum(x[1] for x in v))
