# Theory and Methods

**Project:** Lyapunov-Based Nonlinear Frequency Control of a Three-Area Power System  
**Student:** Kouhyar Sheida, Louisiana State University  
**Status:** Preliminary AI-assisted framework for independent review and development

## 1. Nonlinear model

Each area is represented by one coherent aggregate machine. Angles are measured in a reference frame rotating at nominal angular frequency $`\omega_0=2\pi f_0`$. Let $`\delta_i`$ be the area angle in radians and let $`\omega_i`$ be angular-frequency deviation in rad/s. The frequency deviation reported in hertz is $`\Delta f_i=\omega_i/(2\pi)`$.

On a common power base, the swing balance is

```math
\dot{\delta}_i=\omega_i,
\qquad
M_i\dot{\omega}_i
=p_i^0-d_i+u_i-D_i\omega_i
-\sum_{j\in\mathcal{N}_{i}}a_{ij}\sin(\delta_i-\delta_j).
```

The acceleration term follows from rotational power balance. The terms on the right are scheduled net injection, additional load, control power, frequency-dependent damping, and net exported tie-line power, respectively. For an ideal lossless line with constant voltage magnitudes, $`a_{ij}=E_iE_j/X_{ij}>0`$ when voltage and reactance are expressed on compatible per-unit bases. A positive $`d_i`$ denotes an increase in demand.

For a three-line network, orient the lines as $`1\to2`$, $`1\to3`$, and $`2\to3`$, and define

```math
B=\begin{bmatrix}
1&1&0 \\
-1&0&1 \\
0&-1&-1
\end{bmatrix},
\qquad
\Gamma=\mathrm{diag}(a_{12},a_{13},a_{23}).
```

Then the plant can be written as

```math
\dot{\delta}=\omega,
\qquad
M\dot{\omega}=p^0-d-F(\delta)-D\omega+u,
\qquad
F(\delta)=B\Gamma\sin(B^\top\delta).
```

Sine acts componentwise, and $`M`$ and $`D`$ are positive diagonal matrices. With $`x=[\delta^{\top},\omega^{\top}]^{\top}`$, this is the control-affine six-state system

```math
\dot{x}=
\begin{bmatrix}
\omega \\
M^{-1}[p^0-d-F(\delta)-D\omega]
\end{bmatrix}
+\begin{bmatrix}
0 \\
M^{-1}
\end{bmatrix}u.
```

The measured output for feedback is $`y=\omega`$. Tie-line flow $`P_{ij}=a_{ij}\sin(\delta_i-\delta_j)`$ is an additional evaluation output.

### Parameters and assumptions

| Symbol | Meaning | Unit or convention |
| --- | --- | --- |
| $`f_0`$ | Nominal electrical frequency | Hz; planned nominal value 60 Hz |
| $`M_i`$ | Aggregate swing coefficient | p.u. power times s squared; radians treated as dimensionless |
| $`D_i`$ | Damping coefficient multiplying angular-frequency deviation | p.u. power per rad/s |
| $`a_{ij}`$ | Maximum lossless line-transfer coefficient | p.u. power |
| $`p_i^0`$ | Scheduled generation minus nominal load | p.u. power |
| $`d_i`$ | Additional load disturbance | p.u. power |
| $`u_i`$ | Incremental controllable power | p.u. power |
| $`\delta_i,\omega_i`$ | Angle and angular-frequency deviation | rad, rad/s |

The topology above is the initial three-area interconnection choice. All numerical inertia, damping, line, operating-point, gain, and actuator-limit values must be recorded from the chosen model before numerical work. The available attachment is the project handout, so these notes do not claim that a particular existing MATLAB/Simulink plant has been inspected.

If inertia constant $`H_i`$ is specified on area rating $`S_i`$, then

```math
M_i=\frac{2H_i}{\omega_0}\frac{S_i}{S_{\mathrm{base}}}.
```

The rating ratio is omitted only when the inertia data are already on the common system power base. Damping specified per hertz or per-unit frequency must be converted before it is used with $`\omega_i`$ in rad/s.

The initial model assumes a connected, lossless network, fixed voltage magnitudes, positive inertia and damping, and available local frequency measurements. Power actuation is instantaneous: turbine/governor dynamics, delays, and rate limits are omitted from this initial model. The nominal proof assumes unsaturated inputs and constant loads. Time-varying loads, saturation, and noise require separate analysis or tests.

## 2. Open-loop equilibrium and stability

With $`u=0`$ and a constant $`d`$, a stationary equilibrium satisfies

```math
\omega^{\star}=0,
\qquad F(\delta^{\star})=p^0-d.
```

Because $`\mathbf{1}^\top B=0`$, a necessary condition is $`\mathbf{1}^\top(p^0-d)=0`$. Aggregate balance is not sufficient: the line transfers must also admit a feasible angle solution. An unbalanced load step generally removes the zero-frequency open-loop equilibrium.

At a feasible equilibrium, define

```math
L^{\star}=B\Gamma\mathrm{diag}\left(\cos(B^\top\delta^{\star})\right)B^\top.
```

The linearized matrix is

```math
A=\begin{bmatrix}
0&I \\
-M^{-1}L^{\star}&-M^{-1}D
\end{bmatrix}.
```

For a connected network with $`|(B^\top\delta^{\star})_{\ell}|<\pi/2`$ on every line and $`D\succ0`$, $`L^{\star}`$ is positive definite on the relative-angle subspace. One zero eigenvalue represents the arbitrary common angle; the other five eigenvalues have negative real parts. The corresponding local stability statement is made modulo the common-angle shift. Equilibria outside this angle region must be classified using their actual stiffness and eigenvalues; no global stability claim is made.

The later numerical study will solve the equilibrium equations, state the selected operating point, and verify this classification for its actual parameters.

## 3. Controller and gain rationale

Introduce one integral state per area and use

```math
\dot{\xi}=\omega,
\qquad
u=-K_I\xi-K_P\omega-K_N\omega^{\odot 3}.
```

Here $`\omega^{\odot 3}=[\omega_{1}^{3},\omega_{2}^{3},\omega_{3}^{3}]^{\top}`$. The matrices are diagonal, with

```math
K_I\succ0,\qquad K_P\succeq0,\qquad K_N\succ0,
\qquad D+K_P\succ0.
```

Integral action supplies a steady power adjustment. Linear damping provides a small-deviation response. Cubic damping opposes the sign of frequency deviation and grows faster for larger deviations. This is an energy/passivity-based damping design: the sine coupling remains in the plant and in the energy function.

A useful parameterization is

```math
k_{N,i}=\frac{\alpha_i(D_i+k_{P,i})}{\omega_s^2},
\qquad \alpha_i>0,\quad \omega_s>0.
```

At $`|\omega_i|=\omega_s`$, the cubic damping has magnitude $`\alpha_i`$ times the combined natural and proportional damping. This provides a physical interpretation for the nonlinear gain. It does not establish that a larger gain always improves settling time: control effort, actuator limits, and possible overdamping must also be considered.

## 4. Preliminary Lyapunov argument

The following argument identifies the conditions to be checked and explained independently before the final project submission. It applies to the reduced, unsaturated model and constant load.

### Equilibrium selected by integral initialization

Since $`\dot{\xi}=\dot{\delta}`$, the quantity

```math
c=\xi-\delta
```

is constant along a trajectory. For a fixed value of $`c`$, a closed-loop equilibrium satisfies

```math
\omega^{\star}=0,\qquad
\xi^{\star}=\delta^{\star}+c,\qquad
F(\delta^{\star})+K_I(\delta^{\star}+c)=p^0-d.
```

Assume a feasible equilibrium exists inside the angle-cohesive region $`|(B^\top\delta)_{\ell}|<\gamma<\pi/2`$. The Jacobian of the left-hand side of the last equation is

```math
B\Gamma\mathrm{diag}\left(\cos(B^\top\delta)\right)B^\top+K_I\succ0.
```

Consequently, the equilibrium is unique in this convex angle region for the fixed value of $`c`$. Different integral initializations generally select different equilibria. The correct claim is local asymptotic stability on the invariant set $`\xi-\delta=c`$, not asymptotic stability of an isolated equilibrium in the unrestricted nine-state system.

### Candidate and derivative

Let $`\eta=B^\top\delta`$, $`\eta^{\star}=B^\top\delta^{\star}`$, and $`\tilde{\xi}=\xi-\xi^{\star}`$. The shifted network potential is

```math
U_s(\delta)=\sum_{\ell=1}^{3} a_{\ell}\left[
\cos\eta_{\ell}^{\star}-\cos\eta_{\ell}
-\sin\eta_{\ell}^{\star}(\eta_{\ell}-\eta_{\ell}^{\star})\right].
```

Use the energy-like function

```math
V=U_s(\delta)+\frac{1}{2}\omega^\top M\omega
+\frac{1}{2}\tilde{\xi}^\top K_I\tilde{\xi}.
```

These terms measure shifted network energy, frequency energy, and integral-state error. On the invariant set containing the equilibrium, $`\tilde{\xi}=\delta-\delta^{\star}`$. Convexity of the network potential in the cohesive region and $`K_I\succ0`$ make $`V`$ locally positive definite in $`\delta-\delta^{\star}`$ and $`\omega`$.

The identities needed for the derivative are

```math
\dot{U}_{s}=[F(\delta)-F(\delta^{\star})]^\top\omega,
```

```math
M\dot{\omega}=-[F(\delta)-F(\delta^{\star})]
-K_I\tilde{\xi}-(D+K_P)\omega-K_N\omega^{\odot 3},
```

```math
\frac{d}{dt}\left(\frac{1}{2}\tilde{\xi}^\top K_I\tilde{\xi}\right)
=\tilde{\xi}^\top K_I\omega.
```

The network and integral cross terms cancel, giving

```math
\dot{V}=-\omega^\top(D+K_P)\omega
-\sum_{i=1}^3 k_{N,i}\omega_i^4\le0.
```

This calculation explains the feedback signs and gain conditions. The cubic term makes a nonnegative additional contribution to dissipation, but this alone is not evidence of better transient performance.

### Invariance and the local conclusion

Choose the connected component containing the equilibrium of a sufficiently small sublevel set of $`V`$, restricted to $`\xi-\delta=c`$. Choose its level so that this component is compact and lies strictly inside the cohesive region. Since $`\dot{V}\le0`$, a trajectory starting there remains there. The set where $`\dot{V}=0`$ requires $`\omega=0`$. To remain in that set, the dynamics also require

```math
F(\delta)-F(\delta^{\star})+K_I(\delta-\delta^{\star})=0.
```

The positive-definite Jacobian above makes the only such point in the region $`\delta=\delta^{\star}`$. LaSalle's invariance principle therefore gives local convergence to the selected equilibrium and $`\Delta f_i\to0`$.

After a constant load step, the analysis is centered on the new equilibrium. Its existence, actuator feasibility, and membership of the post-step state in a suitable invariant region must be checked. The argument does not guarantee recovery from arbitrary load changes, arbitrary initial angles, or arbitrary time-varying disturbances. It also does not guarantee restoration of scheduled tie-line powers or economic dispatch.

## 5. Comparison method

The benchmark is

```math
\dot{\xi}_{\mathrm{PI}}=\omega,\qquad
u_{\mathrm{PI}}=-K_I\xi_{\mathrm{PI}}-K_P\omega.
```

It uses proportional frequency damping and integral secondary frequency control. It is a PI controller, equivalent to a PID controller with its derivative gain set to zero. It is not conventional area-control-error AGC, which additionally includes tie-line interchange error.

The first comparison will use identical $`K_I`$ and $`K_P`$ so that the cubic term is the only design difference. Both controllers have the same small-signal linearization at zero frequency deviation because the cubic term has zero derivative there. Subsequent tuning, if used, will apply the same effort and actuator constraints to both methods rather than using an intentionally weak baseline.

The baseline also has the nominal Lyapunov derivative above with $`K_N=0`$. The purpose of the comparison is to measure transient behavior and effort, not to present the PI baseline as unstable by construction.

## 6. Planned evaluation

Both controllers will be evaluated on the same full sinusoidal plant, with the same initial angles, initial frequencies, integral-state initialization, disturbances, and simulation tolerances. Initial tests will include small and larger deviations inside the analytical angle region, one-area and multi-area load steps, and parameter variations. Later limit tests will apply the same saturation and rate constraints to both controllers and report any windup or failures separately from the nominal proof.

For the interval $`[t_0,t_0+T]`$, frequency performance will be measured using

```math
\mathrm{IAE}_i=\int_{t_0}^{t_0+T}|\Delta f_i(t)|\,dt,
\qquad
\mathrm{RMSE}_i=\sqrt{\frac{1}{T}\int_{t_0}^{t_0+T}(\Delta f_i(t))^{2}\,dt}.
```

The study will also record peak frequency deviation, settling time with an explicitly stated frequency band, maximum line-angle separation, tie-line power deviations, peak control input, and $`\int u^\top u\,dt`$. Tie-line deviations will be interpreted as a secondary performance metric because neither controller enforces scheduled interchange.

The numerical parameter table, selected gains, equilibrium calculations, and certified or conservatively estimated invariant region remain to be completed. Saturation changes the input appearing in the Lyapunov derivative; clipping the command does not preserve the nominal proof automatically. Positive but uncertain $`M`$ and $`D`$ retain the form of the nominal energy argument, while admissible regions and transient performance can change. No robustness conclusion for delays, noisy measurements, or turbine/governor dynamics is claimed at this stage.

## References and contribution status

See the references in the [README](../README.md). The references support the general power-network energy and nonlinear-stability methods. The specific controller and calculations here are a proposed framework for this course project, not a reproduction of a theorem attributed to those sources or a claim of a new research result.
