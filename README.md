# Secondary frequency control in a three-area power system
**Kouhyar Sheida** · Division of Electrical & Computer Engineering, Louisiana State University  
**ME 7673 — Advanced Mechanical System Control** · Instructor: Dr. Barbalata

A load increase initially slows the generators and changes power flows between areas. Can a secondary controller restore both frequency and scheduled interchange while limiting the transient frequency drop? This project compares integral AGC, filtered PID and a fixed-gain nonlinear controller on the same nonlinear swing model. It implements the frequency-control and Lyapunov-certification component of the midterm proposal, *Lyapunov Certified Learning for Resilient Power System Frequency Control*. Learning and attack scenarios are outside this study.

Read the [model, controller equations, gain design, proof, larger-network extension and references](docs/theory-and-methods.md). The proposed controller integrates area control error and adds local linear and cubic speed damping. The proof establishes local asymptotic restoration after a feasible constant load change in the reduced model. The experiments below measure transient behavior; they do not establish a global guarantee.

## Results: a 15 MW increase in Area 1
All controllers start at the same zero scheduled state. At 2 s Area 1 gains a permanent 0.15 p.u. load on the 100 MVA base. All methods use the same nonlinear plant, disturbance, integral gain, zero initial controller states and direct, unlimited actuators. Simulations run to 80 s; figure time is relative to the step.

![Figure 1: Frequency deviation in each area after the load increase](charts/frequency.png)

**Figure 1. Frequency restoration.** The initial dip is largest in Area 1. Each controller returns all three frequencies toward 60 Hz (zero deviation); integral AGC permits the largest excursion.

![Figure 2: Changes in power on each of the three oriented lines](charts/tieline.png)

**Figure 2. Tie-line restoration.** Neighboring areas temporarily supply part of the added demand. As Area 1 increases generation, the deviations on all three lines return toward the zero schedule. Negative flow means transfer opposite the indicated arrow.

**Table 1. Held-step comparison.** Peak is the largest absolute frequency error over all samples and areas. Settling is measured from the step to the first sample after the last excursion outside ±0.002 Hz in any area, through 80 s (0.02 s output spacing). Command is the largest absolute incremental generation command in any area and includes the sustained 15 MW load pickup.

| Controller | Peak error (Hz) | Settling (s) | Peak command (MW) |
|---|---:|---:|---:|
| Integral AGC | 0.2140 | 20.48 | 15.001 |
| Filtered PID | 0.0777 | 8.90 | 15.000 |
| Proposed cubic damping | 0.0785 | 9.76 | 15.000 |
| Matched without cubic | 0.0903 | 8.98 | 15.000 |

The proposed design cuts peak error by about 63% relative to integral AGC. Filtered PID has a slightly smaller peak and settles sooner. Comparing only the last two rows isolates the cubic term: it reduces peak error by 13% but increases settling time by 0.78 s. All four end near the same power balance. Full precision and area/line metrics: [step results](sim/metrics.json).

## A second test: release from an angle offset
With no added load, release the same plant from angles (0.50, −0.25, 0) rad, zero speed and zero integral state. The initial difference across line 1–2 is 0.75 rad. Initialize the PID filter at the measured initial ACE to avoid a derivative kick. This tests a finite displacement rather than a small perturbation of the linearized plant.

**Table 2. Large-angle release, 80 s, no command limits.**

| Controller | Peak error (Hz) | Peak command (MW) |
|---|---:|---:|
| Integral AGC | 0.5541 | 3.93 |
| Filtered PID | 0.5367 | 49.98 |
| Proposed cubic damping | 0.2150 | 64.01 |
| Matched without cubic | 0.4522 | 18.53 |

The nonlinear term is most useful when the speed error is large, but it more than triples the peak command relative to its matched comparator in this experiment. A plant with limited reserves may not deliver that command. This is a simulation observation, not an enlargement of the proven region of attraction. [Full results](sim/initial_offset.json).

## Reproduce the figures and tables
On macOS or Linux use Python 3.12 and run the following from the folder containing this README after cloning or downloading the repository:

~~~bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python reproduce.py
~~~

The command runs the [model and step comparison](sim/simulate.py), the [local stability check](proof/check_stability.py), the [offset test](sim/initial_offset.py) and the [plotting script](charts/response_figures.py). The plant uses DOP853 with relative tolerance 1e-10 and absolute tolerance 1e-12. No network or random seed is needed after installation. Compare the printed metrics with Table 1; Table 2 is written to sim/initial_offset.json. Figures are exported as PNG and PDF to charts/. The [configuration](sim/config.json), [sampled trajectories](sim/trajectories.npz) and [Jacobian and certificate](proof/stability_check.json) are included.

## AI use and contributions
Kouhyar Sheida selected the three-area frequency-control problem from his research, defined the secondary-control objective, selected integral AGC and PID as benchmarks, and specified frequency and tie-line restoration as the primary outputs. ChatGPT assisted with the controller formulation, Lyapunov derivation, simulation and plotting code, additional angle-offset experiment, numerical checks, and drafting and revising the documentation.
