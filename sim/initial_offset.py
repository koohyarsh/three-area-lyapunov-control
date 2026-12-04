"""Shared large-angle release; compare against the zero-offset held-step experiment."""
import json
import numpy as np
from simulate import OUT, rhs, force, command, labels, solve_ivp, beta, base
def run():
    t=np.linspace(0,80,4001)
    result={}
    for label in labels:
        # Measured initial ACE initializes PID filter to avoid an artificial derivative kick.
        q=np.array([.50,-.25]); w=np.zeros(3); ace=force(q)[0]+beta*w
        x=np.r_[q,w,np.zeros(3),ace if label=='PID' else []]
        sol=solve_ivp(lambda s,v:rhs(s,v,np.zeros(3),label),(0,80),x,t_eval=t,method='DOP853',rtol=1e-10,atol=1e-12,max_step=.12)
        if not sol.success: raise RuntimeError(sol.message)
        w=sol.y[2:5]; e=np.stack([force(v)[0] for v in sol.y[:2].T],axis=1)+beta*w
        u=command(e,w,sol.y[5:8],sol.y[8:] if label=='PID' else None,label)
        result[label]=dict(peak_Hz=float(abs(w).max()/(2*np.pi)),peak_command_MW=float(base*abs(u).max()),terminal_Hz=float(abs(w[:,-1]).max()/(2*np.pi)))
    (OUT/'initial_offset.json').write_text(json.dumps(result,indent=2)+'\n')
if __name__=='__main__':run()
