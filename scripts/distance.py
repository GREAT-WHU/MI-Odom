"""Segment relative rotation error at exact arc lengths, in degrees."""
from pathlib import Path
import json
import sys

import numpy as np
from scipy.interpolate import BSpline
from scipy.spatial.transform import Slerp

from score import angle, calib, compare, metrics, pose, rms, rot, velocity

def path_simu(ds,t):
    s=json.loads((ds/'trajectory.json').read_text())['trajectory']['pos_spline']
    k=np.array([list(v.values()) for v in s['knots']])
    return BSpline(np.arange(len(k)+5)-4,k,4)((t-s['start_t'])/s['dt'])
def arc(p):
    return np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
def segments(t,ref,est,d,lengths):
    ans={}
    for L in lengths:
        i=np.where(d+L<=d[-1])[0]
        if not len(i):continue
        end=np.interp(d[i]+L,d,t)
        target=ref[i].inv()*Slerp(t,ref)(end)
        pred=est[i].inv()*Slerp(t,est)(end)
        z=angle(target.inv()*pred)
        ans[round(float(L),5)]={'n':len(i),'rmse':rms(z),'mean':z.mean(),'q25':np.quantile(z,.25),'median':np.median(z),'q75':np.quantile(z,.75),'p95':np.quantile(z,.95)}
    return ans
def sim_dist(ds,outs):
    entries=[rot(p) for p in outs]
    t=np.arange(max(a[0][0] for a in entries),min(a[0][-1] for a in entries),.01)
    gt=json.loads((ds/'trajectory.json').read_text())['trajectory']['so3_spline']
    y=pose(gt,t)
    d=arc(path_simu(ds,t))
    result={}
    for out,(tx,x) in zip(outs,entries):
        xp=Slerp(tx,x)(t)
        s=json.loads((out/'splines.json').read_text())['SplineBundle']['So3Splines'][0]['value']
        s['order']=3
        check=max(angle(pose(s,tx[::100]).inv()*x[::100]))
        assert check < 0.001,check
        a=metrics(t,xp,y)
        a['omega_axis']=rms(velocity(s,t)-velocity(gt,t))
        a['cal']=compare(calib(out),calib(ds))
        a['length_m']=d[-1]
        a['segments']=segments(t,y,xp,d,[10,20,30,40,50])
        result[str(out)]=a
        print(out.parent,round(d[-1],2),'RPE median/RMSE',*[f"{k}:{v['median']:.4f}/{v['rmse']:.4f}" for k,v in a['segments'].items()],'APE %.4f omega %.5f'%(a['ape_rmse_deg'],a['omega_axis']), 'max extr deg/ms/cm',np.abs(list(a['cal'].values())).max(0))
    return result
if __name__=='__main__':
    r=sim_dist(Path(sys.argv[1]),[Path(x) for x in sys.argv[3:]])
    Path(sys.argv[2]).write_text(json.dumps(r,indent=2))
