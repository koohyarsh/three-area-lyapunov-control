"""Reproduce the one-disturbance ME 7673 conference comparison.

Run: python simulate.py     Requires: Python 3.10+, numpy, scipy
All output is written beside this script. Uses a 100 MVA base, lossless lines
and unsaturated direct power actuation; parameters are illustrative.
"""
from pathlib import Path
import json
import numpy as np
from scipy.integrate import solve_ivp

OUT = Path(__file__).resolve().parent
B = np.array([[1.,1.,0.],[-1.,0.,1.],[0.,-1.,-1.]])
H = np.array([5.,4.5,5.5]); M=2*H/(2*np.pi*60.)
D=np.array([.018,.020,.016]); a=np.array([.8,.6,.7])
beta=.12; ki=.30; kp=.60; kd=.025; tau=.06
kw=kp*beta; wref=2*np.pi*.10; k3=(D+kw)/wref**2
d=np.array([.15,0.,0.]); base=100.; tstep=2.; stop=80.
labels=['AGC','PID','Nonlinear','Matched no cubic']
T=np.array([[1.,0.,-1.],[0.,1.,-1.]])
def force(q):
    phi=np.r_[q,0.]
    line=a*np.sin(B.T@phi)
    return B@line,line
def command(e,w,z,y,label):
    u=-ki*z
    if label=='PID':
        return u-kp*e-kd*(e-y)/tau
    if label=='Nonlinear':
        return u-kw*w-(k3 if w.ndim==1 else k3[:,None])*w**3
    if label=='Matched no cubic':
        return u-kw*w
    return u
def rhs(t,x,load,label):
    q,w,z=x[:2],x[2:5],x[5:8]
    p,_=force(q); e=beta*w+p; y=x[8:11] if label=='PID' else None
    u=command(e,w,z,y,label)
    v=np.r_[T@w,(u-load-D*w-p)/M,e]
    return np.r_[v,(e-y)/tau] if label=='PID' else v
def simulate(label,dt=.02):
    timings=np.arange(0,stop+dt/2,dt)
    x0=np.zeros(11 if label=='PID' else 8)
    # The pre-step equilibrium is known exactly; integrate only post-step.
    post=timings>=tstep
    sol=solve_ivp(lambda t,x:rhs(t,x,d,label),(tstep,stop),x0,t_eval=timings[post],method='DOP853',rtol=1e-10,atol=1e-12,max_step=.12)
    if not sol.success:raise RuntimeError(sol.message)
    x=np.zeros((len(x0),len(timings)));x[:,post]=sol.y
    w,z=x[2:5],x[5:8]; rel_angles=np.vstack([x[:2],np.zeros(len(timings))])
    line=a[:,None]*np.sin(B.T@rel_angles); p=B@line; e=beta*w+p
    u=command(e,w,z,x[8:11] if label=='PID' else None,label)
    # All dynamic controller states, including the derivative filter, start at zero.
    # Jacobian in the eight reduced states (+ three PID filter states if enabled).
    h=1e-6; j=np.column_stack([(rhs(0,h*v,np.zeros(3),label)-rhs(0,-h*v,np.zeros(3),label))/(2*h) for v in np.eye(len(x0))])
    alpha=np.linalg.eigvals(j).real.max()
    return timings,w.T/(2*np.pi),base*line.T,base*u.T,alpha

def run():
    rows=[simulate(l) for l in labels];t=rows[0][0]
    f=np.stack([v[1] for v in rows]);ties=np.stack([v[2] for v in rows]);power=np.stack([v[3] for v in rows])
    metrics={}
    for i,label in enumerate(labels):
        last=t>=stop-2
        ymax=np.abs(f[i]).max(axis=1)
        ids=np.flatnonzero((t>=tstep)&(ymax>.002))
        tband=0 if not len(ids) else (float(t[ids[-1]+1]-tstep) if ids[-1]<len(t)-1 else None)
        metrics[label]=dict(peak_abs_df_Hz=float(ymax.max()),peak_abs_df_Hz_by_area=np.max(np.abs(f[i]),axis=0).tolist(),settle_s_after_step_pm002Hz=tband,peak_abs_flow_MW_by_line=np.abs(ties[i]).max(axis=0).tolist(),max_abs_df_final2s_Hz=float(np.abs(f[i,last]).max()),max_abs_tie_final2s_MW=float(np.abs(ties[i,last]).max()),spectral_abscissa_per_s=float(rows[i][4]),end_u_MW_by_area=power[i,-1].tolist(),peak_abs_u_MW=float(np.max(np.abs(power[i]))))
    np.savez_compressed(OUT/'trajectories.npz',t=t,labels=labels,f_hz=f,tie_mw=ties,u_mw=power)
    (OUT/'metrics.json').write_text(json.dumps(metrics,indent=2)+'\n')
    cfg=dict(nominal_Hz=60.,base_MVA=base,H_s=H.tolist(),M=M.tolist(),D=D.tolist(),a_pu=a.tolist(),oriented_lines=['12','13','23'],beta=beta,ki=ki,kp_ace=kp,kd_ace_s=kd,filter_s=tau,komega=kw,k3=k3.tolist(),omega_ref_rad_per_s=wref,t_step_s=tstep,t_final_s=stop,dt_s=.02,d_post_pu=d.tolist())
    (OUT/'config.json').write_text(json.dumps(cfg,indent=2)+'\n')
    return metrics
if __name__=='__main__':print(json.dumps(run(),indent=2))
