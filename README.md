# Lyapunov-Based Nonlinear Frequency Control of a Three-Area Power System

**Student:** Kouhyar Sheida  
**Affiliation:** Division of Electrical & Computer Engineering, Louisiana State University, Baton Rouge, Louisiana, USA  
**Course:** ME7673 - Advanced Mechanical System Control  
**Stage:** Initial project description and preliminary theory and methods, November 2026

## Project description

This project studies frequency regulation in a power system consisting of three interconnected areas. A change in demand creates a mismatch between generation and consumption, causing the area frequencies and tie-line power flows to change. Each area is represented by an aggregate swing equation. The inter-area transfers retain their sinusoidal dependence on angle differences, so the analysis and eventual simulations use a genuinely nonlinear network model.

The proposed controller combines integral frequency regulation with linear and cubic damping. Integral action is intended to remove the steady frequency offset following a feasible constant load change. The cubic term adds nonlinear damping as the frequency deviation grows. Its sign is selected through an energy-based Lyapunov argument. The design does not cancel the sinusoidal network coupling.

The main question is whether this additional nonlinear damping can improve the response to larger disturbances while preserving a clear local stability guarantee and reasonable control effort. The comparison controller is a **linear PI frequency controller**, obtained by removing the cubic term. This gives both methods the same frequency-regulation objective. Their relative performance has not yet been evaluated.

### Connection to the midterm proposal

The midterm proposal, *Lyapunov Certified Learning for Resilient Power System Frequency Control*, considered stability certification and control of a three-area power network. This final project develops the underlying nonlinear model and Lyapunov-based control component. Learning and communication-attack extensions are deferred to keep the project focused.

For the initial analysis, generation control is represented as a direct power input to the swing equation. This is a deliberate reduction from a model with explicit actuation dynamics. The supplied project handout permits a focused subsystem and asks that model changes be explained. Before implementation, this reduced model must be reconciled with the student's intended three-area model. The proof below must not be transferred unchanged to a plant with actuator lags.

## Theory and methods

The [theory and methods notes](docs/theory-and-methods.md) describe:

- the nonlinear swing model, power-flow convention, states, and assumptions;
- the open-loop equilibrium and local stability question;
- the proposed nonlinear controller, Lyapunov candidate, and preliminary stability argument;
- the PI benchmark, gain rationale, and planned evaluation metrics.

The core controller for area $i$ is

$$
\dot\xi_i=\omega_i,\qquad
u_i=-k_{I,i}\xi_i-k_{P,i}\omega_i-k_{N,i}\omega_i^3.
$$

Here $\omega_i$ is angular-frequency deviation, $\xi_i$ is its integral, and $u_i$ is the incremental power command. Positive integral gain and nonnegative damping gains lead to a local energy-based stability argument under the assumptions in the notes. The benchmark sets $k_{N,i}=0$.

This is frequency-based PI secondary control, not conventional tie-line-bias AGC based on area control error. Zero steady frequency error does not by itself guarantee restoration of scheduled tie-line transfers.

## Current scope and milestones

This initial version contains the project description and a theoretical framework for review. Plant values, gain values, and the numerical operating point remain to be confirmed before implementation. No performance improvements or numerical results are claimed.

| Course milestone | Date |
| --- | --- |
| Submit repository link | November 25, 2026 |
| Class presentation | December 1 or December 3, 2026, according to the assigned slot |
| Final repository freeze | December 4, 2026, 11:59 p.m. |

The repository is intended to remain **private**. The course handout permits an instructor-accessible private repository; instructor access must be arranged before the link is submitted.

## References

1. S. Trip and C. De Persis, "Distributed Optimal Load Frequency Control with Non-Passive Dynamics," *IEEE Transactions on Control of Network Systems*, vol. 5, no. 3, pp. 1232-1244, 2018. [DOI: 10.1109/TCNS.2017.2698259](https://doi.org/10.1109/TCNS.2017.2698259). Background on nonlinear power-network energy and incremental passivity; its turbine-governor model and controller are not claimed to be the model or controller used here.
2. H. K. Khalil, *Nonlinear Systems*, 3rd ed., Prentice Hall, 2002. Background on Lyapunov analysis, LaSalle's invariance principle, and passivity-based control. [Publisher information](https://www.pearson.com/en-us/subject-catalog/p/Khalil-Nonlinear-Systems-3rd-Edition/P200000003306?view=educator).
3. ME7673, *Final Project: Nonlinear Modeling, Lyapunov Analysis, Control Design, and Implementation*, course handout, Fall 2026. Source of the project deliverables, dates, and contribution requirements.

## AI use and contributions

ChatGPT was used to suggest a manageable nonlinear damping controller and comparison method, locate background references, and draft this initial description and theoretical framework. The student defined the three-area load-frequency-control application, the swing-equation modeling direction, and the scope of this first milestone.

These are preliminary AI-assisted study notes, not a claim that the student has already independently completed the analysis. Model selection, checking and explaining every derivation, choosing and justifying numerical parameters and gains, implementation, comparisons, and interpretation of results remain work to be completed and documented by the student. This section will be updated to identify actual contributions as the project develops, in accordance with the course policy.
