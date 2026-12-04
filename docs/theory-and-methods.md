# From power balance to a secondary controller

## 1. Model and outputs
Each area accelerates when generation exceeds demand, exports and damping. Divide this power imbalance by aggregated inertia. On a lossless fixed-voltage line the power transfer is proportional to the sine of its angle difference. Together these laws give

$$
\dot\delta_i=\omega_i,\qquad M_i\dot\omega_i=u_i-d_i-p_i-D_i\omega_i,\qquad \Delta f_i=\omega_i/(2\pi).
$$

$$
\theta=B^\top\delta,\qquad F_\ell=a_\ell\sin\theta_\ell,\qquad p=BF.
$$

Angle $\delta_i$ is relative to a 60 Hz frame (rad); $\omega_i$ is speed error (rad/s); $u_i,d_i,p_i$ denote the incremental generation command, demand and net export (p.u.). Every incidence column in $B$ has +1 at the sending end and −1 at the receiving end. Thus $F_\ell$ is oriented line flow, $\theta_\ell$ its angle difference and $a_\ell$ its strength. Exports cancel across the network. Frequency deviation and line-flow deviation are the outputs. The solver stores only two angles, $q=(\delta_1-\delta_3,\delta_2-\delta_3)$, and all three speeds.

| Parameter | Values in area or line order | Unit |
|---|---|---|
| Power base; nominal frequency | 100; 60 | MVA; Hz |
| Inertia constant $H_i$ | 5, 4.5, 5.5 | s |
| $M_i=2H_i/(2\pi 60)$ | 0.02653, 0.02387, 0.02918 | p.u. per (rad/s²) |
| Native damping $D_i$ | 0.018, 0.020, 0.016 | p.u. per (rad/s) |
| $a_\ell$ for lines 1→2, 1→3, 2→3 | 0.8, 0.6, 0.7 | p.u. |

Parameters are illustrative. Areas are coherent, voltages fixed, scheduled interchange zero, measurements exact and actuation direct. The simulator imposes no command, ramp or angle limits. The angle restriction below belongs to the proof. Turbine/governor dynamics, losses and delays are omitted.

## 2. Open-loop equilibrium
At zero command and zero load a stationary equilibrium has zero speed and balanced exports. At the flat equilibrium all angles are equal. Define $U=\sum_\ell a_\ell(1-\cos\theta_\ell)$. The derivative of kinetic energy plus $U$ is $-\sum_i D_i\omega_i^2$ because $\dot U=p^\top\omega$. Locally the potential is positive definite in relative angles. Remaining at zero speed requires balanced exports and therefore equal angles locally (step 5). The flat equilibrium is locally asymptotically stable modulo a common angle. Remote equilibria need not have this property. With a positive net demand step and no incremental generation, summing the swing equations rules out a nominal-frequency equilibrium.

## 3. Design the controller; define each comparator
Use area control error (ACE) to detect both frequency error and unscheduled exports. Integrate ACE so the plant can supply constant demand even after the error vanishes. Every method uses

$$
e_i=\beta\omega_i+p_i,\qquad \dot\zeta_i=e_i,\qquad z_i=-k_I\zeta_i .
$$

Here $e_i$ is ACE (p.u.), $\zeta_i$ its integral (p.u. s), and $z_i$ is integral power (p.u.). In simulate.py the variable named z stores the integral state $\zeta$, not the power $z$.

| Method | Command $u_i$ | What it tests |
|---|---|---|
| Integral AGC | $z_i$ | Integral-only ACE benchmark |
| Filtered PID | $z_i-k_P e_i-k_D(e_i-y_i)/\tau$, with $\dot y_i=(e_i-y_i)/\tau$ | Proportional, integral and filtered derivative action on ACE; $y_i$ is filtered ACE |
| Proposed | $z_i-k_\omega\omega_i-k_{3,i}\omega_i^3$ | Fixed-gain damping that strengthens as speed error grows |
| Matched without cubic | $z_i-k_\omega\omega_i$ | Isolates the cubic term; all other gains unchanged |

Set $\beta=0.12$ p.u. per (rad/s), $k_I=0.30$ per second, $k_P=0.60$ (dimensionless), $k_D=0.025$ s and $\tau=0.06$ s. Choose $k_\omega=k_P\beta=0.072$ to match the PID's direct speed coefficient. PID also acts directly on exports. These comparison gains are not claimed optimal.

## 4. Select gains from the Lyapunov condition
At the desired equilibrium after a held load step, $p=\omega=0$ and $z=d$. Add negative linear and cubic speed feedback: an odd damping command opposes speed error in either direction. For constant feasible demand define

$$
c_i=D_i+k_\omega-k_I M_i,\qquad b_i=\beta-c_i,\qquad h_i=z_i-d_i-k_I M_i\omega_i.
$$

Choose $0<c_i<\beta$: this makes both the storage weights and the linear dissipation in step 5 positive. Here $c=(0.0820,0.0848,0.0792)$. Set $\omega_s=2\pi(0.10)$ rad/s and $k_{3,i}=(D_i+k_\omega)/\omega_s^2$: the cubic and total linear damping have equal magnitude at this reference speed. The gains are (0.2280, 0.2330, 0.2229) p.u. per (rad/s)³. The gain does not adapt online. The controller measures speed and net export; demand and $h_i$ appear only in the analysis.

## 5. Prove the local result
Substitute the control law in the plant and differentiate the definition of $h_i$:

$$
M_i\dot\omega_i=h_i-p_i-c_i\omega_i-k_{3,i}\omega_i^3,\qquad
\dot h_i=-k_I h_i-k_I b_i\omega_i+k_I k_{3,i}\omega_i^3.
$$

Use the storage function from the final presentation:

$$
V=U+\frac12\sum_i M_i\omega_i^2+\frac12\sum_i\frac{h_i^2}{k_I b_i}.
$$

It is locally positive definite in relative angles, speeds and shifted controller states. Differentiate the three terms. Network exchange cancels because $\dot U=p^\top\omega$. The two terms in $h_i\omega_i$ cancel as well. The remaining terms per area are $-c_i\omega_i^2-h_i^2/b_i-k_{3,i}\omega_i^4+k_{3,i}h_i\omega_i^3/b_i$. Completing the square gives

$$
\dot V=-\sum_i\left[c_i\omega_i^2+
\frac{(h_i-k_{3,i}\omega_i^3/2)^2}{b_i}+
k_{3,i}\omega_i^4\left(1-\frac{k_{3,i}\omega_i^2}{4b_i}\right)\right].
$$

Take a sufficiently small compact sublevel around the shifted equilibrium inside $|\theta_\ell|<\pi/2$ and $k_{3,i}\omega_i^2<4b_i$. It is forward invariant because the derivative is nonpositive. Equality requires $\omega=h=0$; remaining there requires $p=0$. Yet $\delta^\top p=\sum_\ell a_\ell\theta_\ell\sin\theta_\ell$ vanishes in this neighborhood only when each line angle vanishes. Connectivity then gives equal angles. LaSalle's invariance principle [1] gives **local asymptotic stability** in relative coordinates. Frequencies and scheduled flow deviations tend to zero; generation supplies the constant demand. The step shifts the integral equilibrium. No quantitative region certifying the entire 15 MW test, global stability or ultimate bound for general time-varying loads is claimed.

Independent [numerical check](../proof/check_stability.py): form the reduced Jacobian $A$, compare with finite differences and solve $A^\top P+PA=-I$. The maximum real eigenvalue of $A$ is −0.2981/s and the smallest eigenvalue of $P$ is 0.1395. This local check alone cannot measure the benefit of the cubic term: its slope at rest is zero.

## 6. Extension to larger systems
For a connected network with $n$ areas and $m$ lines, replace the incidence matrix and add one swing equation and one ACE integral per area. Each controller needs its local speed and the sum of incident flow deviations. The plant evaluates one sine per line; sparse flow assembly costs order $n+m$. Removing one redundant angle yields $3n-1$ states for the proposed closed loop. The energy cancellation uses incidence balance, not the number of areas. With the same flat schedule, feasible constant loads, positive area-wise gain margins and direct actuation, the same local proof applies. The supplied simulation is three-area only.

For nonzero scheduled transfers use deviations from scheduled exports in ACE and subtract the scheduled power balance in the plant. Use the incremental potential $U(\delta)-U(\delta^*)-\nabla U(\delta^*)^\top(\delta-\delta^*)$, where $\delta^*$ is the scheduled angle vector. Positive line cosines ensure local convexity in relative angles on a connected graph. On a mesh net exports alone do not uniquely specify individual line flows; local angle uniqueness on the chosen branch matters. Neither allowable disturbance size nor settling time is guaranteed to be independent of size. Next test a larger mesh with weak links, varying inertia and common reserve/ramp constraints. Compare peak commands as well as frequency. Delays, saturation and turbine dynamics require new analysis [2].

## References and tools
1. H. K. Khalil, *Nonlinear Systems*, 3rd ed., Prentice Hall, 2002, ch. 4. Lyapunov stability and LaSalle's invariance principle.
2. S. Trip and C. De Persis, “[Distributed Optimal Load Frequency Control with Non-Passive Dynamics](https://doi.org/10.1109/TCNS.2017.2698259),” IEEE Transactions on Control of Network Systems. Related network regulation with generation dynamics; not the source of the cubic law.
3. P. Kundur, *Power System Stability and Control*, McGraw-Hill, 1994. Physical background for swing dynamics and interconnected-area frequency control.
4. Software: [SciPy DOP853](https://docs.scipy.org/doc/scipy/reference/generated/scipy.integrate.solve_ivp.html), [SciPy Lyapunov solver](https://docs.scipy.org/doc/scipy/reference/generated/scipy.linalg.solve_continuous_lyapunov.html), [NumPy](https://numpy.org/), [Matplotlib](https://matplotlib.org/). See requirements.txt for versions.
