#!/usr/bin/env python3
"""highlights.txt and cover_letter.md with the numbers taken from tex/numbers.tex (run after make_numbers.py)."""
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
M = {k: v.replace('\\ensuremath{-}', '-') for k, v in re.findall(r'\\newcommand\{\\(\w+)\}\{(.*)\}', open(os.path.join(ROOT, 'tex', 'numbers.tex')).read())}

HL = [
    'Loop-design features, not controller families, set station keeping on a treadmill',
    'PID, SMC and ADRC at one model-based longitudinal maximum-sensitivity constraint',
    f'Median belt-start error: PID {abs(int(M["ProtoPidBeltStart"]))} mm, SMC {abs(int(M["ProtoSmcBeltStart"]))} mm, ADRC {abs(int(M["ProtoAdrcBeltStart"]))} mm on hardware',
    f'Box impacts corrupt the lidar pose; a slow lateral loop steers {M["BoxWpkRatio"]}-fold less',
    'A lateral integral term, not the ADRC observer, removes the steady lateral offset',
]
for h in HL:
    assert len(h) <= 85, (len(h), h)
open(os.path.join(ROOT, 'highlights.txt'), 'w').write('\n'.join(HL) + '\n')

CL = f"""# Cover letter (draft)

To the Editor, *Control Engineering Practice*

Dear Editor,

We submit the manuscript **"Dynamic positioning of a skid-steer robot on a treadmill: PID, sliding-mode and active-disturbance-rejection control at a common longitudinal maximum-sensitivity constraint"** for consideration as a research article in *Control Engineering Practice*.

**What the paper does.** The paper asks one question: under a common model-based longitudinal maximum-sensitivity constraint, what determines station-keeping performance on a moving surface, the controller family or specific features of the loop design? A wheeled robot that holds a fixed position on a running treadmill is a laboratory analogue of dynamic positioning: the belt acts as a current that the robot must estimate with its own sensors. We built this testbed with a Clearpath Jackal, a lidar scan-to-reference localizer and an EKF that estimates the belt speed; the controller never receives the treadmill's speed signal, a safety supervisor keeps station keeping on faults, and an OAK-D camera provides an independent position measurement. On it we compare a PID with a derivative on the measured velocity, a sliding-mode controller and a linear ADRC, all tuned to the same worst-case longitudinal maximum sensitivity (Ms <= {M["MsBound"]}), in {M["NRunsTotal"]} hardware runs, with simulation and Gazebo for the delay study.

**Main findings.**
- At this common constraint the SMC acts as a PI, as expected from its boundary layer (confirmed on hardware), and the ADRC as a filtered PI with a low integral gain. The PID gave the smallest belt-start and speed-change transients (the ADRC had no x-step overshoot; steady errors were similar): median belt-start peak {M["ProtoPidBeltStart"]} mm against {M["ProtoSmcBeltStart"]} mm (SMC) and {M["ProtoAdrcBeltStart"]} mm (ADRC); random speed changes gave the same ranking, and the camera gave the same ranking as the lidar.
- Box impacts tilt the robot and corrupt the lidar pose. The controllers with a slow lateral loop steered {M["BoxWpkRatio"]}-fold smaller mean peak yaw-rate commands (95 % CI {M["BoxWpkRatioLo"]}-{M["BoxWpkRatioHi"]}); the safety-fault counts do not separate the groups ({M["BoxAllFaultRunsSlow"]} slow against {M["BoxAllFaultRunsFast"]} fast runs, p = {M["BoxAllFaultRunP"]}), because they follow the lateral position before the impact. An ablation with only the PID's lateral loop retuned indicates that the steering effect is associated with the lateral-loop tuning rather than the controller family alone, and a separate drift test shows that the steady lateral offset of a slow loop is removed by a lateral integral term and not by the ADRC's lateral observer.
- A drift test with the lateral integral term and the ADRC observer switched on and off shows that the steady lateral offset needs integral action; the observer estimates the yaw-rate bias but not the lateral drift. In simulation the delay tolerance ranks the designs in the reverse order of their disturbance rejection. The box, PID-slow and drift experiments were follow-ups to earlier observations, and the paper says so.

**Why Control Engineering Practice.** The paper is an experimental comparison of established control methods under practical constraints: a fixed maximum-sensitivity constraint, measured actuator and sensor timing, a safety supervisor and independent ground truth. It reports where an advanced controller helped and where it did not, and states its limits (small samples for the box study, lateral margins not equal on hardware, an effective estimator lag whose physical source is not established). The testbed and the analysis code are made available.

The manuscript is original, has not been published, and is not under consideration for publication elsewhere. All authors have approved the submission and declare no competing interests.

Sincerely,

Erdem Bahadır (corresponding author), Department of Mechatronics Engineering, Istanbul Technical University, Istanbul, Türkiye; bahadire19@itu.edu.tr
Abdulkadir Ünal, Department of Control and Automation Engineering, Istanbul Technical University, Istanbul, Türkiye; unalabdul@itu.edu.tr
İlhan Kocaarslan, Department of Control and Automation Engineering, Istanbul Technical University, Istanbul, Türkiye; kocaarslani@itu.edu.tr
"""
open(os.path.join(ROOT, 'cover_letter.md'), 'w').write(CL)
print('highlights:', [len(h) for h in HL])
