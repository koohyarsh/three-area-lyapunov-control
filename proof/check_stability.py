"""Check the local quadratic Lyapunov proof for the implemented ACE + cubic controller.

Run using: python check_stability.py
Coordinate order: q1=delta1-delta3, q2=delta2-delta3 [rad],
omega1:3 [rad/s], zeta1:3-zeta_star [time-integrated p.u. power].
Only the connection angles are reduced: uniform area speed is retained.
"""
import json
from pathlib import Path
import numpy as np
from scipy.linalg import solve_continuous_lyapunov

M=2*np.array([5.,4.5,5.5])/(2*np.pi*60)
D=np.array([.018,.020,.016])
a=np.array([.8,.6,.7])
beta=.12
ki=.30
kw=.072
k3=(D+kw)/(2*np.pi*.10)**2
inc=np.array([[1.,1.,0.],[-1.,0.,1.],[0.,-1.,-1.]])
lift=np.array([[1.,0.],[0.,1.],[0.,0.]])
S=np.array([[1.,0.,-1.],[0.,1.,-1.]])
Lr=inc@np.diag(a)@inc.T@lift
def rhs(x):
    q,w,eta=x[:2],x[2:5],x[5:]
    p=inc@(a*np.sin(inc.T@lift@q))
    return np.r_[S@w,(-p-(D+kw)*w-k3*w**3-ki*eta)/M,p+beta*w]
A=np.block([[np.zeros((2,2)),S,np.zeros((2,3))],
            [-Lr/M[:,None],-np.diag((D+kw)/M),-ki*np.diag(1/M)],
            [Lr,beta*np.eye(3),np.zeros((3,3))]])
# The cubic frequency term has zero slope at the origin.
Jfd=np.column_stack([(rhs(1.e-5*dx)-rhs(-1.e-5*dx))/(2.e-5) for dx in np.eye(8)])
assert np.max(np.abs(Jfd-A))<1.e-7
P=solve_continuous_lyapunov(A.T,-np.eye(8))
P=(P+P.T)/2
Sdot=(A.T@P+P@A);Sdot=(Sdot+Sdot.T)/2
eigA=np.linalg.eigvals(A); eigP=np.linalg.eigvalsh(P); eigS=np.linalg.eigvalsh(Sdot)
assert np.max(eigA.real)<0 and eigP[0]>0 and eigS[-1]<0
summary={'coordinates':'q=(delta1-delta3,delta2-delta3); omega; zeta-zeta_star; zeta_star=-d/kI',
         'max_real_eigenvalue_per_second':float(max(eigA.real)),
         'eigA_real_imag':[[float(e.real),float(e.imag)] for e in eigA],
         'lambda_min_P':float(eigP[0]),'lambda_max_P':float(eigP[-1]),
         'lambda_max_AtransposeP_plus_PA':float(eigS[-1]),
         'lyapunov_residual_2norm':float(np.linalg.norm(Sdot+np.eye(8),2)),
         'centered_difference_Jacobian_max_error':float(np.max(np.abs(Jfd-A))),
         'P':P.tolist(),'A':A.tolist()}
Path(__file__).with_name('stability_check.json').write_text(json.dumps(summary,indent=2)+'\n')
print({k:v for k,v in summary.items() if not isinstance(v,list)})
