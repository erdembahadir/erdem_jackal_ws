# Literature and novelty check: station keeping of a skid-steer robot on a running treadmill

Date: 2026-10-29. Search: OpenAlex (title/abstract/full text) and arXiv, roughly 90 queries, plus forward-citation walks from Unhelkar et al. 2014/2018, Brennan & Alleyne 2000, Gao et al. 2022, Li & Mourikis 2014 and Kjerstad & Skjetne 2016.
Verification status: **[V]** means the DOI/arXiv record was retrieved and title, authors and venue matched. **[UNVERIFIED]** means cited from memory and not confirmed by this search. "Not found" means only that these indexes, searched with these queries, returned nothing. It does not prove the work does not exist. Paywalled abstracts could not be read, so claims about what a paper contains are based on its title and the public abstract, where one was available.

---

## 0. Landscape in one table

| Area | Closest work | Relation to this project |
|---|---|---|
| Wheeled robots on moving floors | Unhelkar et al. ICRA 2014; RAM 2018 [V] | Mobile robot on a moving automotive assembly line, which is the closest wheeled precedent. Their goal is to travel with the line. Holding an inertial position against the line, with the line speed estimated onboard, is a different problem. |
| Robots on treadmills / non-inertial ground | He et al. arXiv 2403.16252 / CDC 2024; Gao, Yuan & Gu T-Mech 2022; Mandali, He & Gu arXiv 2606.19512 (2026); Chang et al. arXiv 2610.23879 (2026); Chang et al. survey arXiv 2604.20990 [V] | All are legged or humanoid robots on moving ground (treadmill, ship-deck or vehicle-mounted platforms; exact setups not checked because abstracts were paywalled). They do state estimation relative to the moving frame, plus disturbance rejection for walking. None covers wheeled, nonholonomic DP-type station keeping, and none puts belt-speed feed-forward inside the loop. |
| Vehicle testing on rolling roads | Brennan & Alleyne, IRS, T-Mech 2000 [V]; Makarun et al. 2021, Šolc et al. 2022 (scaled car + roadway simulator) [V] | Scaled vehicles on a belt, used to study vehicle dynamics. Belt speed is known or commanded, and the car is laterally restrained or tracked externally. They do not estimate belt speed onboard. |
| Marine DP | Sørensen 2011 [V]; Fossen & Strand 1999 [V]; Pettersen & Fossen 2000 [V]; Værnø et al. CEP 2019 [V]; Kjerstad & Skjetne 2016 [V] | Current and bias estimation in an observer, with integral action or feed-forward, is textbook DP. The treadmill problem is a 1-D-current, nonholonomic analogue of it. |
| DOB/ESO theory | Chen et al. TIE 2015; Sariyildiz & Ohnishi TIE 2014; Sariyildiz et al. TIE 2019; Shim & Jo Automatica 2008; Kim et al. TAC 2010 [V] | The robust-stability machinery exists. Delay is treated mainly as input/communication delay or a sampling effect, not as a sensor-to-sensor timestamp offset inside a fusion estimator. |
| Time-offset calibration | Li & Mourikis IJRR 2014; Furgale et al. IROS 2013; Qin & Shen IROS 2018; Lee et al. (VIWO) IROS 2020; Zhu et al. (LI-Init) IROS 2022 [V] | Online offset estimation is mature for VIO/LIO/VIWO. It is used to improve the estimate, not to analyse closed-loop stability. |

---

## 1. Timestamp offset turns disturbance feed-forward into a limit cycle

| Closest work | What they did | Gap relative to this project |
|---|---|---|
| Shim & Jo, Automatica 2008 [V]; Shim, Park & Joo, CTT 2016 [V] | Almost necessary and sufficient robust-stability condition for DOB loops (Q-filter bandwidth versus plant uncertainty). | No measurement timestamp offset, no multi-sensor fusion. The condition does not say how sensor misalignment enters. |
| Sariyildiz & Ohnishi, TIE 2014 [V]; Sariyildiz, Hangai, Uzunović, T-Mech 2020 [V]; Sariyildiz et al. TIE 2019 overview [V] | Stability and robustness of DOB motion control, including the discrete-time and implementation-delay effects that limit DOB bandwidth. | Delay is treated as a loop or computation delay on one signal. This project has a relative offset between two sensors that are fused to form the disturbance estimate. |
| Natori/Ohnishi communication DOB [UNVERIFIED for exact citation]; Delgado et al. 2015 [V] | DOB used to compensate network delay in teleoperation. | The delay is the thing being compensated, not a source of instability in the estimator. |
| Kempf & Kobayashi, TCST 1999 [V]; Zhong & Normey-Rico 2002 [V] | DOB plus feed-forward design; DOB-based 2-DOF control for dead-time processes. | Single-sensor plant with dead time. No fused-estimator offset. |
| Li & Mourikis IJRR 2014 [V]; Qin & Shen 2018 [V]; Lee et al. VIWO 2020 [V]; Furgale et al. 2013 [V] | Online estimation of time offset, by state augmentation or continuous-time batch, for camera/IMU/wheel. Offset observability is analysed. | Open loop only (estimation accuracy). There is no analysis of what an offset does once the estimate is fed back as feed-forward. |
| Larsen et al. 1998, delayed measurements in the KF [UNVERIFIED: not found in the index] | Standard method for known measurement delay. | Assumes the delay is known. This is the method already used here. |

**What is known.** (a) Delay reduces DOB stability margins. (b) Online time-offset estimation for VIO/LIO is solved, and the offset is identifiable when there is enough motion. (c) In DP, observer-based current feed-forward is standard. I found no published stability condition for this specific structure: feed-forward from a fused disturbance estimate, where the offset is between the two sensors forming the estimate. Absence in two indexes is not proof that none exists.

**Structural argument worth putting in the paper (proposal, needs derivation).** Without an offset the separation principle holds: the error of the belt-speed estimate is independent of the control input. With lidar offset *d*, the innovation contains roughly −*d*·ẋ(*t*) = −*d*(*u* − *v_b*). That term depends on the control input, so the feed-forward closes a new loop: v̂_b → u → ẋ → innovation → v̂_b. Its loop gain scales with the observer's v_b gain times *d*. Treating e^{−sd} − 1 as multiplicative uncertainty gives a small-gain condition of the Shim–Jo/Sariyildiz type, written in terms of the EKF steady-state gains and the 0.3 s feed-forward filter. Consistency check on the measured numbers: 2π·1.67 Hz·0.19 s = 1.99 rad (114°) of phase from the offset at the oscillation frequency. That is the right order to destroy the phase margin of a loop crossing near 1–2 Hz. The amplitude is presumably bounded by saturation or the anti-windup, which makes it a limit cycle rather than divergence. This is a hypothesis to confirm with a describing-function analysis or the simulation.

**Joint online estimation of offset and disturbance (open point, likely new).** Offset observability scales with |ẋ| in the lidar frame (∂y/∂d = −ẋ). Good station keeping drives ẋ → 0, so **the better the controller works, the less observable the offset becomes**. Excitation exists only during belt transients. This conflict between control and identification (a dual-control flavour) did not appear in any of the time-offset papers found, which all assume a robot that is moving. Offsets involving the wheel odometry stream are a separate case, because wheel velocity ≈ v_b ≠ 0 even when the robot is still.

**Verdict: PARTIAL to STRONG, depending on what is delivered.**
- An observation plus a timestamp fix is a *weak* contribution, and reviewers will call it a bug fix.
- An analytic stability bound on *d*, validated against the measured 1.67 Hz / 0.19 s case, is *partial to strong*.
- That bound plus online offset estimation with an observability analysis under station keeping is *strong*. In my judgement it is the most original element of the project.

---

## 2. Belt acceleration from the IMU to reduce the lag of the belt-speed estimate

| Closest work | What they did | Gap relative to this project |
|---|---|---|
| Kjerstad & Skjetne, IEEE Access 2016 [V]; de Oliveira & de Barros, Ocean Eng. 2025 [V] | Acceleration feedback/feed-forward in DP: measured vessel acceleration is used to reject fast disturbances. | Close in spirit. The acceleration there is the vessel's own (force disturbance on the body). Here the IMU senses the belt's acceleration through friction, **while the robot is supposed to be inertially stationary**. |
| He et al. arXiv 2403.16252 / CDC 2024 [V]; Gao et al. T-Mech 2022 [V]; Mandali et al. arXiv 2606.19512 [V] | InEKF in non-inertial frames. The process model includes ground motion. They show which states are observable relative to the moving frame. | Legged robots, with a different contact model. The general principle (inertial sensors see ground acceleration, not ground velocity) is already present. Pumping belt acceleration through slip to the wheel speed is not. |
| Yu et al. arXiv 2209.15140 / IROS 2023 [V] | DOB inside an RI-EKF to estimate wheel slip velocity (Husky). | Closest wheeled method. It estimates slip relative to static ground. There the belt is effectively "slip that the ground imposes". |
| Kim, Rew & Kim TAC 2010 [V]; generalised ESO work | Higher-order (ramp) disturbance observers to remove lag for time-varying disturbances. | A generic tool. Modelling v_b as a double integrator (constant-acceleration model) is the textbook way to remove ramp lag. |

**Physics caveat.** The wheel speed cancels the belt speed only through the control loop. If the robot really holds position inertially, the IMU sees only the residual inertial acceleration, ẍ. The belt's acceleration appears in the *wheel* channel (v_wheel = ẋ + v_b) before it appears in the IMU. So the information is in "IMU says ẍ ≈ 0 while the wheel speed changes", and the gain comes from separating robot acceleration from belt acceleration. Any slip between wheels and belt adds a term that is not modelled. Expect the lag reduction to be limited by slip, and by the 0.06–0.10 s actuator delay, rather than by the estimator.

**Verdict: PARTIAL.** Using inertial sensing of ground motion is established for legged robots and in marine acceleration feed-forward. A higher-order disturbance model is textbook. New elements: the application to a wheeled robot on a belt, the observability argument (velocity unobservable, acceleration observable), and a measured reduction of the about 6 cm start-up error. That is a solid section, not a headline contribution. A measured improvement (for example "start-up error reduced from 6 cm to N cm") is required.

---

## 3. Fault-tolerant station keeping on a moving surface

| Closest work | What they did | Gap relative to this project |
|---|---|---|
| Sørensen 2011 [V]; Lin et al., Math. Probl. Eng. 2019 [V]; DP class-rule redundancy literature [not searched in detail] | DP redundancy, position-reference failure handling, dead reckoning, fault-tolerant supervisory control. | DP class rules already require keeping position through failures. A DP vessel does not stop thrusters on a sensor fault either. The concept itself is known. |
| Fail-operational automated driving / minimal-risk manoeuvres (e.g. Fu et al. SAE 2022 [V]) | A degraded mode instead of an immediate stop, because a stop can be unsafe. | A known principle in automotive work. Here the "safe state" is not standstill, which is the interesting twist. |
| Ames et al., CBF tutorial, ECC 2019 [V]; Alavi Nasab et al., ISA Trans. 2025 [V] (CBF for WMR) | Barrier functions for safe sets of wheeled robots. | A CBF-based belt envelope (position margin to the belt end, with belt deceleration bounded at about 0.2 m/s²) would be a straightforward application. |
| Unhelkar et al. RAM 2018 [V] | Safety design for a robot on a moving floor in a human workspace. | System-level safety. Not a formal envelope for a robot holding position against the floor. |

**Verdict: WEAK as a standalone claim.** "Stopping is unsafe on a moving surface, so continue control" is the DP and fail-operational principle carried over to a new platform. It is publishable as a *design section*. It becomes partial only if you add (i) a reachable-set or CBF envelope that depends explicitly on the estimated v_b and the bounded belt acceleration, and (ii) measured fault-injection runs (lidar dropout, GICP divergence, offset jump).

---

## 4. Controller comparison under loss of lateral controllability at v_b → 0

| Closest work | What they did | Gap relative to this project |
|---|---|---|
| Pettersen & Fossen, TCST 2000 [V]; Paliotta, Lefeber & Pettersen TCST 2018 [V]; Caharija et al. TCST 2016 [V] | Underactuated ship DP and path following; a current is needed or exploited for control. | The theory of underactuated station keeping with drift is well developed. The treadmill version (drift = belt, nonholonomic unicycle) is a special case of it. |
| Brockett 1983 [UNVERIFIED: not found in the index] | No smooth static feedback stabilises a nonholonomic unicycle at a point. | With v_b ≠ 0 the drift term removes the Brockett obstruction for lateral regulation, which is why the gain schedule works. This is known structure. |
| Han TIE 2009 (ADRC) [V]; Chen et al. TIE 2015 [V]; Værnø et al. CEP 2019 [V] (comparison of DP observers and control models) | ADRC/DOB frameworks; a CEP precedent for an experimental comparison in DP. | Værnø et al. is the template for a CEP-style comparison paper. |

**Verdict: WEAK.** A comparison of PID, MPC and ADRC/DOB is a benchmarking contribution, not a methodological one. RA-L reviewers usually reject this kind of contribution as the headline. CEP accepts it when the comparison is careful and done on hardware. Keep it as a supporting section, using the testbed as the reason for the comparison.

---

## 5. Overall verdict and recommended framing

| Contribution | Novelty | Evidence status | Role in the paper |
|---|---|---|---|
| Testbed: wheeled DP analogue on a treadmill, belt speed never measured | **Partial** (wheeled + DP framing + onboard-only constraint not found; treadmill experiments for legged robots exist) | Measured | Framing, plus the open-source release |
| 1. Offset-induced instability of estimate-based feed-forward | **Partial to strong**, conditional on an analytic bound and joint offset estimation | Measured + simulation | **Primary scientific contribution** |
| 2. IMU belt-acceleration to reduce lag | Partial | Proposal | Secondary result, needs a measured improvement |
| 3. Fault-tolerant station keeping | Weak (known DP / fail-operational principle) | Implemented, not quantified | Design section |
| 4. Controller comparison | Weak | Proposal | Supporting section or a later paper |

**Recommended framing.** "Dynamic positioning on a moving surface without measuring the surface: a ground-robot testbed, and how sensor timing can destabilise estimate-based current feed-forward." The take-away beyond the treadmill: any DP-type loop that feeds back a fused disturbance estimate (ships, mobile manipulators on vessels, robots on conveyors or elevators) inherits a stability limit on the inter-sensor time offset. Good station keeping also makes that offset hard to identify online.

**Venue.**
- **Control Engineering Practice (recommended first choice).** It fits the hardware-heavy, DP-analogue, estimator-in-the-loop story, and has a DP precedent in Værnø et al. 2019. The longer format allows the testbed, the timing analysis and the controller comparison together.
- **IEEE RA-L.** Possible only if the paper is narrowed to contribution 1 plus the testbed, in 6 pages with a strong video. Contributions 3 and 4 would be cut.
- **Mechatronics / ISA Transactions.** Fallbacks for the full systems paper.

**Gaps reviewers will raise (any venue):**
1. **No independent ground truth.** Add a belt-speed encoder or optical tachometer and external pose tracking (motion capture, or a fixed external lidar/camera), used for *evaluation only*. This does not break the rule that belt-speed data never enters the controller or estimator, and without it every RMS number is "estimator-reported".
2. A sweep of the offset (*d* = 0 … 0.25 s) on hardware, compared with the predicted stability boundary.
3. Several belt speeds and ramp profiles, with repeated trials (mean ± std).
4. A statement of what the FTMS setpoint error (up to 11 % low) means for anyone who uses console data as ground truth. This is a small but useful practical finding.

---

## 6. References

Status [V] = retrieved from OpenAlex or arXiv during this check, with metadata matching. Years are the OpenAlex publication year, which can be the online-first year and can differ from the issue year by one. Volume and issue numbers are omitted (not verified); add them from the DOI landing page.

1. V. V. Unhelkar, J. Perez, J. C. Boerkoel, J. Bix, S. Bartscher, J. A. Shah, "Towards control and sensing for an autonomous mobile robotic assistant navigating assembly lines," *Proc. IEEE ICRA*, 2014. doi:10.1109/ICRA.2014.6907464 [V]
2. V. V. Unhelkar, S. Dörr, A. Bubeck, P. A. Lasota, J. Perez, H. C. Siu, et al., "Mobile robots for moving-floor assembly lines: Design, evaluation, and deployment," *IEEE Robot. Autom. Mag.*, 2018. doi:10.1109/MRA.2018.2815639 [V]
3. V. V. Unhelkar, "Introducing mobile robots on the automotive final assembly line: control, sensing and human-robot interaction," S.M. thesis, MIT, 2015 (DSpace@MIT, no DOI). [V, record found] *This may be the "2015" item in your list; check it against your own reference.*
4. J. Englsberger, G. Mesesan, A. Werner, C. Ott, "Torque-based dynamic walking – A long way from simulation to experiment," *Proc. IEEE ICRA*, 2018. doi:10.1109/ICRA.2018.8462862 [V] *(Treadmill content not confirmed from the abstract; check that this is the 2018 paper you mean.)*
5. S. Brennan, A. Alleyne, "The Illinois Roadway Simulator: a mechatronic testbed for vehicle dynamics and control," *IEEE/ASME Trans. Mechatronics*, 5(4), 2000. doi:10.1109/3516.891046 [V]
6. P. Makarun, G. Josipović, M. Švec, et al., "Testing predictive vehicle dynamics control algorithms using a scaled remote controlled car and a roadway simulator," *Int. Conf. EDPE*, 2021. doi:10.1109/EDPE53134.2021.9604086 [V]
7. I. Šolc, P. Makarun, J. Kir Hromatko, et al., "Testing direct yaw moment control using a scaled car and a roadway simulator," *MIPRO*, 2022. doi:10.23919/MIPRO55190.2022.9803431 [V]
8. A. J. Sørensen, "A survey of dynamic positioning control systems," *Annu. Rev. Control*, 2011. doi:10.1016/j.arcontrol.2011.03.008 [V]
9. T. I. Fossen, J. P. Strand, "Passive nonlinear observer design for ships using Lyapunov methods: full-scale experiments with a supply vessel," *Automatica*, 1999. doi:10.1016/S0005-1098(98)00121-6 [V]
10. T. I. Fossen, J. P. Strand, "Nonlinear passive weather optimal positioning control (WOPC) system for ships and rigs: experimental results," *Automatica*, 2001. doi:10.1016/S0005-1098(01)00006-1 [V]
11. K. Y. Pettersen, T. I. Fossen, "Underactuated dynamic positioning of a ship – experimental results," *IEEE Trans. Control Syst. Technol.*, 2000. doi:10.1109/87.865859 [V]
12. S. A. T. Værnø, R. Skjetne, Ø. K. Kjerstad, V. Calabrò, "Comparison of control design models and observers for dynamic positioning of surface vessels," *Control Eng. Pract.*, 2019. doi:10.1016/j.conengprac.2019.01.015 [V]
13. Ø. K. Kjerstad, R. Skjetne, "Disturbance rejection by acceleration feedforward for marine surface vessels," *IEEE Access*, 2016. doi:10.1109/ACCESS.2016.2553719 [V]
14. É. L. de Oliveira, E. A. de Barros, "Acceleration based control strategies applied to ROV station keeping under wave disturbance," *Ocean Eng.*, 2025. doi:10.1016/j.oceaneng.2025.122871 [V]
15. T. R. Torben, A. R. Teel, Ø. K. Kjerstad, E. H. T. Wittemann, R. Skjetne, "A resetting observer for linear time-varying systems with application to dynamic positioning of marine surface vessels," *IEEE Trans. Control Syst. Technol.*, 2023. doi:10.1109/TCST.2023.3331338 [V]
16. Y. Gao, C. Yuan, Y. Gu, "Invariant filtering for legged humanoid locomotion on a dynamic rigid surface," *IEEE/ASME Trans. Mechatronics*, 2022. doi:10.1109/TMECH.2022.3176015 [V] *This is the "invariant filtering in non-inertial environments (T-Mech)" item you could not pin down. Note that it concerns legged robots, not ground robots.*
17. Z. He, S. Teng, T.-Y. Lin, M. Ghaffari, Y. Gu, "Legged robot state estimation within non-inertial environments," arXiv:2403.16252; *IEEE CDC* 2024, doi:10.1109/CDC56724.2024.10886579 [V]
18. F. Mandali, Z. He, Y. Gu, "Proprioceptive invariant state estimation for humanoid robots on non-inertial ground," arXiv:2606.19512, 2026. [V] *New since your list.*
19. I-C. Chang, J. Stewart, P. A. Ioannou, Y. Gu, "Adaptive rejection of unknown hybrid sinusoidal disturbances with application to humanoid walking under unknown ground motion," arXiv:2610.23879, 2026. [V] *New since your list; a disturbance-rejection counterpart for legged robots.*
20. I-C. Chang, X. Huang, T.-Y. Lin, S. Teng, W. Li, et al., "A survey of legged robotics in non-inertial environments: past, present, and future," arXiv:2604.20990, 2026. [V] *Note: the survey covers legged robots only.*
21. S. Misenti, B. Hertel, B. Weng, et al., "Experimental evaluation of commercial quadruped robots: stability and performance in non-inertial environments," *Int. J. Intell. Robot. Appl.*, 2025. doi:10.1007/s41315-024-00412-4 [V]
22. X. Yu, S. Teng, T. Chakhachiro, W. Tong, T. Li, et al., "Fully proprioceptive slip-velocity-aware state estimation for mobile robots via invariant Kalman filtering and disturbance observer," arXiv:2209.15140; *IEEE/RSJ IROS* 2023, doi:10.1109/IROS55552.2023.10342519 [V]
23. A. Trivedi, M. Zolotas, A. Abbas, S. Prajapati, et al., "A probabilistic motion model for skid-steer wheeled mobile robot navigation on off-road terrains," arXiv:2402.18065, 2024. [V]
24. Y. Zhang, Y. Huang, Y. Zhang, C. Li, H. Liu, et al., "Elevator-LIO: Robust LiDAR-inertial odometry for multi-floor navigation under elevator-induced non-inertial motion," arXiv:2605.24495, 2026. [V] *A lidar-inertial estimator in a moving frame; cite it as a related moving-frame estimator.*
25. W.-H. Chen, J. Yang, L. Guo, S. Li, "Disturbance-observer-based control and related methods—An overview," *IEEE Trans. Ind. Electron.*, 2015. doi:10.1109/TIE.2015.2478397 [V]
26. E. Sariyildiz, R. Oboe, K. Ohnishi, "Disturbance observer-based robust control and its applications: 35th anniversary overview," *IEEE Trans. Ind. Electron.*, 2019. doi:10.1109/TIE.2019.2903752 [V]
27. E. Sariyildiz, K. Ohnishi, "Stability and robustness of disturbance-observer-based motion control systems," *IEEE Trans. Ind. Electron.*, 2014. doi:10.1109/TIE.2014.2327009 [V]
28. E. Sariyildiz, S. Hangai, T. Uzunović, et al., "Stability and robustness of the disturbance observer-based motion control systems in discrete-time domain," *IEEE/ASME Trans. Mechatronics*, 2020. doi:10.1109/TMECH.2020.3032115 [V]
29. H. Shim, N. H. Jo, "An almost necessary and sufficient condition for robust stability of closed-loop systems with disturbance observer," *Automatica*, 2008. doi:10.1016/j.automatica.2008.10.009 [V]
30. H. Shim, G. Park, Y. Joo, "Yet another tutorial of disturbance observer: robust stabilization and recovery of nominal performance," *Control Theory Technol.*, 2016. doi:10.1007/s11768-016-6006-9 [V]
31. K.-S. Kim, K.-H. Rew, S. Kim, "Disturbance observer for estimating higher order disturbances in time series expansion," *IEEE Trans. Autom. Control*, 2010. doi:10.1109/TAC.2010.2049522 [V]
32. C. J. Kempf, S. Kobayashi, "Disturbance observer and feedforward design for a high-speed direct-drive positioning table," *IEEE Trans. Control Syst. Technol.*, 1999. doi:10.1109/87.784416 [V]
33. Q.-C. Zhong, J. E. Normey-Rico, "Control of integral processes with dead-time. Part 1: Disturbance observer-based 2DOF control scheme," *IEE Proc. Control Theory Appl.*, 2002. doi:10.1049/ip-cta:20020438 [V]
34. E. Delgado, P. Falcón, M. Díaz-Cacho, A. Barreiro, "Four-channel teleoperation with time-varying delays and disturbance observers," *Math. Probl. Eng.*, 2015. doi:10.1155/2015/574874 [V]
35. J. Han, "From PID to active disturbance rejection control," *IEEE Trans. Ind. Electron.*, 2009. doi:10.1109/TIE.2008.2011621 [V]
36. M. Li, A. I. Mourikis, "Online temporal calibration for camera–IMU systems: Theory and algorithms," *Int. J. Robot. Res.*, 2014. doi:10.1177/0278364913515286 [V]
37. P. Furgale, J. Rehder, R. Siegwart, "Unified temporal and spatial calibration for multi-sensor systems," *IEEE/RSJ IROS*, 2013. doi:10.1109/IROS.2013.6696514 [V]
38. T. Qin, S. Shen, "Online temporal calibration for monocular visual-inertial systems," *IEEE/RSJ IROS*, 2018. doi:10.1109/IROS.2018.8593603 [V]
39. W. Lee, K. Eckenhoff, Y. Yang, P. Geneva, G. Huang, "Visual-inertial-wheel odometry with online calibration," *IEEE/RSJ IROS*, 2020. doi:10.1109/IROS45743.2020.9341161 [V]
40. F. Zhu, Y. Ren, F. Zhang, "Robust real-time LiDAR-inertial initialization," *IEEE/RSJ IROS*, 2022. doi:10.1109/IROS47612.2022.9982225 [V]
41. A. D. Ames, S. Coogan, M. Egerstedt, G. Notomista, K. Sreenath, P. Tabuada, "Control barrier functions: Theory and applications," *ECC*, 2019. doi:10.23919/ECC.2019.8796030 [V]
42. A. Alavi Nasab, R. Badiei, M. H. Asemani, "Safe prescribed time controller for wheeled mobile robots by using control barrier functions as a safety…," *ISA Trans.*, 2025. doi:10.1016/j.isatra.2025.04.024 [V] *(Title truncated in the index.)*
43. C. Paliotta, E. Lefeber, K. Y. Pettersen, "Trajectory tracking and path following for underactuated marine vehicles," *IEEE Trans. Control Syst. Technol.*, 2018. doi:10.1109/TCST.2018.2834518 [V]
44. W. Caharija, K. Y. Pettersen, M. Bibuli, et al., "Integral line-of-sight guidance and control of underactuated marine vehicles: theory, simulations, and experiments," *IEEE Trans. Control Syst. Technol.*, 2016. doi:10.1109/TCST.2015.2504838 [V]
45. Y. Fu, A. Terechko, J. F. Groote, et al., "A formally verified fail-operational safety concept for automated driving," *SAE Int. J. Connected Autom. Veh.*, 2022. doi:10.4271/12-05-01-0002 [V]
46. X. Lin, H. Li, K. Liang, "Fault-tolerant supervisory control for dynamic positioning of ships," *Math. Probl. Eng.*, 2019. doi:10.1155/2019/9134952 [V]

**UNVERIFIED (cited from memory, not found by this search; check before citing):**
- R. W. Brockett, "Asymptotic stability and feedback stabilization," in *Differential Geometric Control Theory*, Birkhäuser, 1983. A book chapter, not indexed with a DOI here.
- T. D. Larsen, N. A. Andersen, O. Ravn, N. K. Poulsen, "Incorporation of time delayed measurements in a discrete-time Kalman filter," *Proc. IEEE CDC*, 1998. Not returned by the index.
- K. Natori, K. Ohnishi et al., communication disturbance observer for time-delay compensation (IEEE TIE, around 2008–2010). Exact paper not identified.
- Unhelkar et al. 2015 (non-thesis item in your list): only the MIT thesis was found.
