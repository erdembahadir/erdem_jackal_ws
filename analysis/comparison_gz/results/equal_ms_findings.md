# PID, SMC and ADRC at equal robustness: findings (9 Nov 2026)

**Status: every claim below is SIM-ONLY** (Simulink robot model and Gazebo) until the robot runs the protocol
(`docs/LAB_NEXT_PROTOCOL.md`). Each claim carries a tag:
- **[sim-only]**: Simulink and Gazebo agree; not yet on the robot;
- **[model-only]**: Simulink only (linearized margins, ablations, sweeps), no Gazebo counterpart.

Draft for a paper section. Sources:
- rule and tuning: treadmill_matlab `design/ms_rule/ms_rule.md`;
- Simulink tables: treadmill_matlab `simulink/results/comparison_20261107_ms/tables.md` and `summary.md`
  (robot model, 3 seeds, 1.0 km/h unless stated);
- Gazebo: `gz_vs_simulink.md` in this folder (3 repeats each, 7 Nov);
- SMC boundary layer: treadmill_matlab `design/smc/smc_design.md`;
- ADRC feed-forward: treadmill_matlab `design/adrc/adrc_design.md` section 2.

## The comparison rule

All three controllers are tuned to the **same worst-case modulus margin**, Ms = max |S(jw)|, per loop, over the 26 Oct
sysid actuator-lag range. The reference is the PID, which is unchanged (longitudinal 1.455, lateral 1.401). One number
bounds both gain and phase margin (Ms 1.455: GM >= 10.1 dB, PM >= 40 deg). Each controller keeps one free shape
parameter per loop, and the same criterion picks it for both SMC and ADRC.

Why this rule: until 7 Nov the SMC was matched on phase margin and the ADRC on delay margin. Then a performance difference
could come from a difference in robustness, not from the control law. At equal Ms the comparison asks: **for the same
distance from instability, what does each law buy?**

## Finding 1: at equal robustness the SMC's advantage disappears

| 1.0 km/h | PID | SMC | Source |
|---|---:|---:|---|
| Belt-start x peak [mm] | -55.8 (Gazebo -56) | -54.9 (Gazebo -55) | [sim-only] |
| Console STOP x peak [mm] | +54.9 (Gazebo +55) | +53.9 (Gazebo +55) | [sim-only] |
| x step overshoot / settling | 21.7 % / 4.2 s (Gazebo 24 % / 4.4 s) | 15.7 % / 4.9 s (Gazebo 17 % / 5.0 s) | [sim-only] |
| Steady x RMS [mm] | 0.51 | 0.57 | [sim-only] |

- On 6 Nov, tuned for equal phase margin, the SMC had a ~19 % smaller belt-start peak (-45 against -56 mm). At equal Ms
  its inside-layer gain drops from 2.0 to 1.48 (longitudinal) and 1.19 (lateral). **The belt-start advantage goes to
  about 1 mm** [sim-only]. So the 6 Nov advantage was extra gain the PM rule allowed, not a property of sliding mode
  [model-only: it follows from the retune].
- What is left: a smaller x-step overshoot (16 against 22 %) and a slower y step [sim-only]. That is the shape of the loop
  (real poles -lam, -K against the PID's complex pair), not robustness to the belt.
- The shape choice barely matters: over lam 0.3-1.0 at the rule's gain, the belt-start peak is -54.8 to -55.0 mm
  [model-only].

**Why: the boundary layer makes the SMC a linear controller here.** The sliding switch sgn(s) is replaced by sat(s/phi)
to avoid chattering. Inside the layer (|s| <= phi) the law is linear, slope K = q + k/phi: in x it is a PI with
kp = lam + K, ki = lam K. The delay in the loop (actuator lag 0.1-0.2 s, plus half a 20 ms sample) caps the usable K, so
phi cannot be thin:
- at the 6 Nov tuning phi_x was 50 mm; at the Ms rule it is **68 mm** (phi_w 42 mrad), as large as the belt-start error
  itself;
- normal station keeping errors are a few mm, far inside the layer;
- the phi sweep (6 Nov gains) showed it: thinner layers raise command activity 3-5x and steady x RMS up to 2.7x, and the
  belt-start peak stops improving below phi/2 [model-only].

So the SMC spends almost all its time on the linear part of its law. The sliding-mode features (bounded switching push,
insensitivity to a matched disturbance below k) can only act in the large transients (belt start, STOP, x step).
**When the linear part is held to the same Ms as the PID, the two behave alike.**
- [inference from the layer width and the peaks]: the fraction of time with |s| > phi was not measured. It is a
  one-line addition to the metrics if the paper needs the number.
- This holds for this delay. With a much faster actuator a thinner layer would be usable, and the result could differ
  [not tested].

## Finding 2: the ADRC trades disturbance rejection for no overshoot and delay robustness

| 1.0 km/h | PID | ADRC | Source |
|---|---:|---:|---|
| Belt-start x peak [mm] | -55.8 | **-112** (Gazebo -109); -138 at the slowest sysid fit | [sim-only] |
| Console STOP x peak [mm] | +54.9 | **+111** (Gazebo +110) | [sim-only] |
| Belt-start settling to 5 mm [s] | 5.4 | 14.2 (Gazebo 15.0) | [sim-only] |
| x step overshoot / settling | 21.7 % / 4.2 s | **0 %** / 16.9 s (Gazebo 0 % / 17.4 s) | [sim-only] |
| Total variation v / w | 18.8 / 8.6 | **8.2 / 0.77** (Gazebo 7.8 / 1.4) | [sim-only] |
| Worst-case delay margin long / lat [ms] | 475 / 582 | **1145 / 1042** | [model-only] |
| Worst-case Ms, stress case (+0.1 s dead time, outside the tuning range) | 1.86 | **1.61** | [model-only] |

- **Cost.** The ADRC's PI-plus-roll-off shape puts its sensitivity peak higher than the PID's at the same crossover, so it
  meets the PID's Ms only at a much lower bandwidth (wc_x 0.18 rad/s). It then rejects the belt start about **half as
  well** (2x the peak, 2.6x the settling time) [sim-only]. At 1.5 km/h the model peak is -135 mm (PID -55.8)
  [model-only].
  - Steady x RMS 4.2 mm is not noise: it is the tail of the slow belt-start transient still inside the steady window
    [sim-only].
  - A higher wo/wc helps the belt start but slows the x step (wo/wc 1 to 8: -146 to -112 mm, 7 to 17 s). The chosen
    wo/wc 8 is the edge of the grid [model-only].
- **Gain.**
  - No overshoot on any x step in any lag case [sim-only for the nominal case, model-only for the lag cases].
  - The quietest commands by far: v total variation less than half, w about a tenth [sim-only].
  - More than twice the delay margin [model-only], and the smallest loss of robustness when the delay exceeds the tuning
    range [model-only]. Both follow from the low crossover.
- In plain terms: at the same Ms, the ADRC spends its robustness budget on smoothness and delay tolerance; PID and SMC
  spend it on stiffness against the belt. Which is better depends on whether the unknown is the disturbance or the delay.
  On this treadmill the belt is the main load, and the measured delay is inside the tuning range, so PID / SMC do better
  on the protocol's main metrics [sim-only].
- Lab consequence (decided 9 Nov): ADRC on the robot at 1.0 km/h only, x abort 15 cm for ADRC runs. The sim validation
  peaks with the estimate jump / blip faults (131 / 137 mm) and the slowest-fit peak (-138 mm) are below 15 cm with
  12-19 mm to spare.

## Finding 3: the feed-forward source matters more than the controller

The belt is a known, slowly varying disturbance. All three laws add the EKF's belt-speed estimate as feed-forward.

| Belt-start x peak [mm] | 1.0 km/h | 1.5 km/h | Source |
|---|---:|---:|---|
| PID / SMC / ADRC at equal Ms, EKF feed-forward | -55.8 / -54.9 / -112 | -55.8 / -54.9 / -135 | [model-only at 1.5; sim-only at 1.0] |
| ADRC, same gains, **no** EKF feed-forward (ESO only, "pure ADRC") | **-296** | **-434** | [model-only] |

- **Removing the EKF feed-forward changes the ADRC's peak 2.6x** (-112 to -296 mm) and its steady x RMS 8x (4.2 to 33 mm).
  At 1.5 km/h the pure ADRC would need 0.43 m, more than the 0.42 m of room to the rear end [model-only].
- **Changing the law at equal Ms changes the peak by ~1 mm** (PID against SMC). Even the slowest law, the ADRC, is 2x;
  the feed-forward source is 2.6x on top of that [sim-only for the laws, model-only for the ablation].
- With the EKF feed-forward, the PID / SMC peak does not grow from 1.0 to 1.5 km/h (-55.8 both). The feed-forward
  cancels the belt speed, and the peak forms during the belt ramp, which has the same acceleration at both speeds
  [model-only].
- Why the source matters: the ESO and the EKF estimate the same thing (the belt as a disturbance on x) from different
  data.
  - The **EKF** fuses the *measured* wheel speed with the lidar pose, timing-compensated, so its belt estimate does not
    contain the actuator lag and deadband.
  - The **ESO** sees only the *commanded* input. Everything between command and motion lands in its disturbance estimate,
    and the same delays cap its bandwidth.
  - An estimator driven by measurements outside the delayed actuator beats one inside the loop, whatever law sits on
    top [model-only; ablation at nominal bandwidths: -83 against -177 mm at 1.0 km/h, `adrc_design.md` section 2].
- In plain terms: on this rig, **where the belt-speed information comes from decides more than which feedback law
  uses it**. For the paper, the controller comparison should be read with the feed-forward fixed (EKF) and stated.

## What the robot runs must confirm or overturn

| Claim | Robot evidence that settles it |
|---|---|
| PID ~ SMC on belt start and STOP (within a few mm) | `proto_pid_10_r*`, `proto_smc_10_r*` belt-start / STOP peaks, 3 repeats each |
| SMC smaller x-step overshoot than PID | x-step overshoot, same runs |
| ADRC ~2x belt-start peak, 0 % x-step overshoot, quietest commands | `proto_adrc_10_r*` peaks, overshoot, total variation |
| Layer keeps SMC linear | fraction of cycles with \|s\| > phi in `proto_smc_*` (not yet a metric) |
| Delay robustness of ADRC | not testable on the protocol; only the margins (model). Robot: no oscillation at the measured lag is all it can show |
| Feed-forward source dominates | not tested on the robot: pure ADRC is a Simulink ablation only (`adrc.use_ff` 1 on the robot) |

On 2 Nov the robot's PID belt-start peak was larger than the model's. So the absolute peaks may move; the claims above
are about the **ratios between controllers**, which the interleaved repeats are designed to measure.

## Update 9 Nov (evening): does optimal tuning at the same Ms change the findings?

Until now the PID used the pole-placement gains (kp 1.8, ki 1.0) and the SMC and ADRC were tuned against that PID's Ms.
treadmill_matlab `design/pid_tuning_amax/pid_tuning_amax.md` (branch pid-tuner-20261109) instead optimises each controller
at the same worst-case Ms 1.455:
- objective: the smallest worst-case belt-start peak at 1.0 km/h;
- the same command-noise limit for all;
- raised normal limits: a 1.9 m/s², v 1.0 m/s.

All numbers in this section are **[model-only]** (Simulink, 3 seeds, the slowest sysid lag case) until the Gazebo checks
and the robot runs.

| Belt-start peak, 1.0 km/h [mm], nominal / slowest lag case | Before (equal-Ms gains) | Tuned at Ms 1.455 |
|---|---:|---:|
| PID | -55.8 / -71.9 (pole placement) | **-38.4 / -49.8** (D on the measurement; a PI reaches -54.9 / -69.5) |
| SMC | -54.9 / not reported | -54.9 / -69.5 |
| ADRC (EKF feed-forward) | -112 / -138 | -98.9 / -122.9 |

**Finding 1 (at equal robustness the SMC's advantage disappears): confirmed, and sharper.**
- Tuned freely at the same Ms, the SMC converges to a **PI**: its best boundary layer is 0.38 m, so it never leaves the
  linear part. Its peak equals the tuned PI's (69.5 mm) [model-only].
- What now separates the controllers at equal Ms is the **D term on the measurement** (EKF velocity estimate): about
  20 mm, 28 % [model-only]. That is a property of the linear law, not of sliding mode.

**Finding 2 (the ADRC trades disturbance rejection for no overshoot and delay robustness): confirmed.**
- Tuned for the belt-start peak, the ADRC improves with the observer ratio up to the grid edge (wo/wc 48, wc_x 0.044
  rad/s): 122.9 mm, still 2.5 times the PID's [model-only].
- It keeps 0 % overshoot and a delay margin of ~1000 ms, against 316 ms for the PID [model-only].
- At that tuning the x step no longer settles within the protocol's 20 s window [model-only].
- The ADRC therefore keeps the 15 cm abort and the 1.0 km/h-only rule.

**Finding 3 (the feed-forward source matters more than the controller): holds, with a qualification.**
- The largest single effect is still the EKF feed-forward: 2.6 times on the ADRC [model-only, unchanged].
- At equal Ms, with a free tuning, the law's linear structure also matters: PID with D against PI or SMC, 20 mm or 28 %
  [model-only].
- So "which law" now means "is there a D term on a good velocity estimate", not "PID, SMC or ADRC" as families.

**Acceleration is not what limits the belt start** [model-only]:
- with the noise limit, no tuned controller uses more than 0.97 m/s²;
- raising the acceleration limit from 0.5 to 1.9 m/s² changes the tuned PID's peak by 0.7 mm and the robot PID's by
  0.3 mm.
