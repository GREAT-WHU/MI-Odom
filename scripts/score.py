"""Evaluate body-to-world SO(3) on a common clock. No alignment in time."""
import json, sys, yaml
from pathlib import Path
import numpy as np
from scipy.interpolate import BSpline
from scipy.spatial.transform import Rotation as R, Slerp
def q(a):
    return [a[k] for k in ('qx','qy','qz','qw')]
def rot(path):
    rows = json.loads((path/'rotation.json').read_text())['quat_body_to_world']
    return np.array([x['first'] for x in rows]), R.from_quat([q(x['second']) for x in rows])
def pose(s,t):
    k=R.from_quat([q(v) for v in s['knots']])
    n=s.get('order',5)  # The serialized inverse powers always contain four entries.
    x=(t-s['start_t'])/s['dt']
    j=np.floor(x).astype(int)
    assert j.min()>=0 and j.max()+n<=len(k)
    B=BSpline(np.arange(2*n), np.eye(n), n-1)(x-j+n-1)
    C=B[:,::-1].cumsum(1)[:,::-1]
    w=(k[:-1].inv()*k[1:]).as_rotvec()
    y=k[j]
    for i in range(1,n):
        y=y*R.from_rotvec(w[j+i-1]*C[:,i,None])
    return y
def velocity(s,t):
    e=1e-5
    return (pose(s,t-e).inv()*pose(s,t+e)).as_rotvec()/(2*e)
def rms(a):
    return float(np.sqrt(np.mean(np.asarray(a)**2)))
def angle(x):
    return np.rad2deg(x.magnitude())
def metrics(t,x,y):
    z=angle((x[0].inv()*x).inv()*(y[0].inv()*y))
    ret={'n':len(t),'span':t[-1]-t[0],'ape_rmse_deg':rms(z),'ape_mean_deg':z.mean(),
         'final_deg':z[-1],'peak_deg':z.max()}
    for seconds in [1,5,10]:
        j=np.searchsorted(t,t+seconds-0.0001)
        i=np.arange(len(t))[j<len(t)]
        j=j[i]
        if len(i):
            ret['rpe%ds_deg'%seconds]=rms(angle((x[i].inv()*x[j]).inv()*(y[i].inv()*y[j])))
    return ret
def calib(out):
    def get(p):
        a=yaml.safe_load(p.read_text())['CalibParam']
        return {key:{x['key']:x['value']['ptr_wrapper']['data'] for x in lst} for key,lst in a.items() if key in ('SO3_IjToIr','POS_IjInIr','TIME_OFFSET_IjToIr')}
    if (out/'calibration.yaml').exists(): return get(out/'calibration.yaml')
    if (out/'truth_align_to_imu0.yaml').exists(): return get(out/'truth_align_to_imu0.yaml')
    raise FileNotFoundError("Missing calibration or simulation truth in " + str(out))


def compare(a,b):
    r,p,d='SO3_IjToIr','POS_IjInIr','TIME_OFFSET_IjToIr'
    return {k:[float(angle(R.from_quat(q(b[r][k])).inv()*R.from_quat(q(a[r][k])))),1000*(a[d][k]-b[d][k]),
               100*np.linalg.norm(np.array(list(a[p][k].values()))-list(b[p][k].values()))] for k in sorted(a[r])}
def sim(out,data):
    t,x=rot(out)
    gt=json.loads((data/'trajectory.json').read_text())['trajectory']['so3_spline']
    y=pose(gt,t)
    ans=metrics(t,x,y)
    s=json.loads((out/'splines.json').read_text())['SplineBundle']['So3Splines'][0]['value']
    s['order']=3
    ans.update(spline_check_deg=max(angle(x.inv()*pose(s,t))),omega_per_axis_rmse=rms(velocity(s,t)-velocity(gt,t)),
               calibration_deg_ms_cm=compare(calib(out),calib(data)))
    if ans['spline_check_deg']>0.001:raise ValueError('C++ / Python spline disagreement')
    return ans
if __name__=='__main__':
    print(json.dumps(sim(Path(sys.argv[1]),Path(sys.argv[2])),indent=2))
