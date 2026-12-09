"""every stuck start (2 rests x 2 sides x 4 wheel angles) x 2 noise seeds, both caps"""
import sys,os,numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from concurrent.futures import ProcessPoolExecutor
D=np.degrees
def go(j):
    m,k,seed=j
    from judge2 import mk
    from aow_sim.control.general_env import extract_state
    env,f=mk(m,False,12.); env.reset(seed=0,options={"start":"upright"}); p=env._down_pool(); one=p["stuck"][k]; env._pool={**p,"stuck":[one]}
    o,_=env.reset(seed=seed,options={"start":"stuck","side":one[0],"v_cmd":(0.,0.),"psi_cmd_rel":0.,"difficulty":1.}); f.reset()
    r0=abs(D(extract_state(env.data,env._p0).roll)); w=D(one[1][env._sj])%180; tin=None; still=0
    for n in range(500):
        o,_r,te,tr,i=env.step(f(o)); r=D(extract_state(env.data,env._p0).roll)
        if tin is None and one[0]*D(env.data.qpos[env._wj])<90: tin=n*.02
        still=still+1 if abs(r)<15 else 0
        if still==15: return j,r0,w,tin,n*.02
        if te or tr: break
    return j,r0,w,tin,None
if __name__=="__main__":
    ms=sys.argv[1:]; R={}
    with ProcessPoolExecutor(8) as ex:
        for j,r0,w,ti,tu in ex.map(go,[(m,k,s) for m in ms for k in range(16) for s in (7,8)]): R.setdefault((j[0],"past 90" if r0>95 else "nose up",int(round(w/45)*45)%180),[]).append((ti,tu))
    for m in ms:
        a=[x for k,v in R.items() if k[0]==m for x in v]; up=[x[1] for x in a if x[1]]
        print(m,"up within 5 s %d / %d, within 10 s %d, median wing-in %.2f s"%(sum(u<5 for u in up),len(a),len(up),np.median([x[0] for x in a if x[0] is not None])))
        for k in sorted(R): 
            if k[0]==m: print("    %-8s wheel %3d: wing in after"%k[1:],[None if x[0] is None else round(x[0],1) for x in R[k]],"up",[None if x[1] is None else round(x[1],1) for x in R[k]])
