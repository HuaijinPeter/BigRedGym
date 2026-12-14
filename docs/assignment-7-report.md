# Beat-Synchronized Squatting on Unitree Go2

**Huaijin Hu (hh833) and Zoey Mo (zm73)** \
Cornell University · MAE 5110 · Assignment 7

**Abstract.** We compared two learned controllers for stationary squatting on a Unitree Go2. One received explicit beat phase and tempo (C), and one tracked a height target with a 13 ms advance (B′+adv). In randomized MuJoCo trials at 4 cm, both reached a 2.0 Hz cutoff for joint synchronization and safety. At 2.25 Hz, both still met the synchronization criteria in 60/60 trials, while reduced vertical loading limited the joint pass rate. On hardware, both controllers tracked an onboard 0.96665 Hz clock over 50 or more scored squats. Their estimated amplitudes were 2.78 and 3.89 cm for B′+adv and C, respectively, against a 6 cm command. Timing transferred to these two runs, while depth tracking fell below the planned gain threshold.

## Introduction and related work

Synchronizing a squat to music requires the robot to reach its lowest point on a beat while maintaining support. Hou et al. [1] used learned phase modulation to synchronize quadruped footfalls. Bi et al. [2] used feedforward and feedback delay compensation to synchronize whole-body dance motions. We isolate vertical motion in a stationary stance and test whether explicit beat phase increases the usable squat rate beyond what a calibrated height controller can achieve. We also examine whether the timing and depth observed in simulation carry over to a physical Go2.

## Methods and experiments

**Controllers.** The reference is $h(\phi)=0.27\,\mathrm{m}-A\cos\phi$, with a squat bottom at phase zero. C receives sine and cosine of phase, frequency, amplitude, and the center-height offset. B′ receives only the height target as its task command. B′+adv evaluates that target 13 ms ahead using a fixed calibration from simulation. Both PPO actors produce 12 joint-position residuals about the same nominal stance. The released stance-v6 simulation actors used one training seed each and 1,000 training iterations [3]. The deploy interface ran at 50 Hz with PD gains 20/0.5 and action smoothing disabled. The simulation baselines were geometric inverse kinematics with joint PD (A), a frozen gait-enabled height policy with and without advance (B0+adv and B0), and the trained reactive policy without advance (B′).

**Simulation.** We used the archived v2 scoring protocol [4]. A rollout passed synchronization if height gain was 0.8–1.2, absolute mean bottom-time error was at most 50 ms, its SD was at most 30 ms, and phase concentration was at least 0.90. Safety required survival, at most 12° tilt, joint-position margin and speed/torque limits, and a minimum total vertical foot load of 0.30 body weights. The cutoff $f^*$ was the highest tested frequency for which at least 95% of trials passed both gates at that and every lower tested frequency. The core grid covered 0.4–2.5 Hz and 2, 4, and 6 cm. At 4 cm we tested the predicted cutoff advantage of at least 0.25 Hz for C. Across amplitudes we compared the observed cutoff trend with the proposed $f^* \propto A^{-1/2}$ scaling.

**Hardware.** One archived run per controller used the trimmed-song profile at 0.96665 Hz, equivalent to every second beat of a 116 BPM track, with a 6 cm steady command. The onboard clock supplied the reference and the logs contain no synchronized audio timestamps. Sport-mode height was sparse during custom control (10 samples for B′+adv and 8 for C). We estimated vertical body motion relative to the mean foot center from the 12 joint encoders, Go2 leg geometry, and IMU orientation [5]. The estimate assumes a level support surface and planted feet. We smoothed the estimate over about 100 ms and scored complete steady cycles, fitting each minimum locally. Positive lag means the estimated squat bottom followed the clock reference after removing the 13 ms command advance from B′+adv. Hardware gain is the mean per-cycle range divided by the 12 cm commanded range.

## Results and discussion

**Simulation operating limits.** At 4 cm, matched randomized trials put both cutoffs at 2.0 Hz. From 0.4 to 1.25 Hz the paired mean timing difference ranged from −6.6 to +4.7 ms across cells. At 2.25 Hz, both policies passed the synchronization gate in all 60 trials, but joint passes fell to 13/60 for B′+adv and 23/60 for C. All failures crossed the total-load floor. Over the three core amplitudes, log–log cutoff slopes were −0.23 for B′+adv and −0.35 for C. Increasing depth lowered the rate limit, and the fitted slopes were sensitive to frequency-grid resolution. The two primary policies each passed 60/60 in every readiness cell at 2 and 3 cm and 0.75, 1.0, and 1.25 Hz. The randomized trials characterize the selected checkpoints. The proposal called for three independent training seeds, and the archive contains one per primary policy.

| Command amplitude | 2 cm | 4 cm | 6 cm |
|:--|--:|--:|--:|
| B′+adv cutoff (Hz) | 2.00 | 2.00 | 1.50 |
| C cutoff (Hz) | 2.25 | 2.00 | 1.50 |

At 0.875 Hz and 4 cm in nominal simulation, all four feet stayed above 5 N throughout scoring for A, B′+adv, and C. The gait-enabled B0 and B0+adv kept all four feet loaded for only 26.4% and 27.2% of the same window [4].

**Music in simulation.** A constant-tempo fit gave 116 BPM for Jay Chou’s *Fa Ru Xue*. On an archived nominal rollout at 4 cm, C reached the squat bottom $4.0\pm0.3$ ms after the scheduled beat (mean ± SD, 266 cycles) with gain 1.02. The archived 3 cm simulated UDP path also preserved depth under 5 ± 3 ms network delay and 2% packet loss, with gains of 0.97 for B′+adv and 1.00 for C. These results use a prepared beat schedule. The microphone feasibility study used simulated audio conditions only [6].

**Hardware transfer.** The logs show a shutdown request after about 80 s of B′+adv custom control and an emergency-stop request after about 56 s of C custom control. Both runs ended in recovery before the planned 284.4 s steady interval. The C log leaves the reason for stopping unknown. Maximum tilt stayed below 5.5°, and all four raw foot-force channels stayed positive during the steady command. Force calibration and slip were unmeasured. Both runs met the timing bounds against the onboard clock but fell below 0.8 gain. Over the first 50 cycles of each run, gains were 0.47 and 0.65. For context, archived randomized trials at 6 cm and 1.0 Hz averaged 0.89 and 0.97 gain (60 trials each). The hardware bundles were labeled `music_v3` and `music_baseline`, and their source training checkpoints remain unverified. The near-tempo simulation values therefore provide context for the depth shortfall.

| Policy | Steady time | Cycles | Lag (ms) | Gain | Peak tilt¹ |
|:--|--:|--:|--:|--:|--:|
| B′+adv | 76.1 s | 72 | +30.5 ± 2.3 | 0.46 | 5.4° |
| C | 52.5 s | 50 | +18.3 ± 2.4 | 0.65 | 5.0° |

Lag is mean ± SD. ¹ Peak tilt covers the full custom-control interval.

![Hardware height variation at 6 cm command amplitude. The solid traces are the encoder and IMU estimates centered on their displayed means. The dashed trace is the unadvanced clock reference.](results/go2rhythm/hardware-2026-12-07/hardware_tracking.png)

## Conclusion and outlook

A 13 ms command advance matched explicit phase conditioning at the 4 cm simulation cutoff. Total foot loading set the observed boundary at the next frequency. Both hardware runs showed repeatable clock timing and reduced depth. Because the hardware trials used one run per controller and a different test condition from the archived music simulation, they cannot isolate the effects of policy inputs, actuator tracking, contact, or height estimation. A matched 6 cm sim-to-real replay using identified checkpoints, synchronized external height and audio, and motor-target versus encoder residuals would help distinguish these explanations. Replication across training seeds is needed to establish whether the observed cutoff and depth differences generalize.

## References and evidence

[1] T. Hou et al. “Music-Driven Legged Robots: Synchronized Walking to Rhythmic Beats.” ICRA, pp. 5357–5363, 2025. [Paper](https://arxiv.org/abs/2503.04063).

[2] T. Bi, P. Fankhauser, C. D. Bellicoso, and M. Hutter. “Real-Time Dance Generation to Music for a Legged Robot.” IROS, pp. 1038–1044, 2018. [Paper](https://doi.org/10.1109/IROS.2018.8593983).

[3] Go2Rhythm stance-v6 checkpoint, training, and evaluation archive. [Release](https://github.com/HuaijinPeter/BigRedGym/releases/tag/go2rhythm-stance_v6).

[4] Proposal-v13 simulation results and per-foot force follow-up. [Evaluation tables](https://github.com/HuaijinPeter/BigRedGym/blob/0b8296ba41eaf757a9938e5defb00d9e18ccc208/docs/results/go2rhythm/README.md) · [Raw trials](https://github.com/HuaijinPeter/BigRedGym/releases/tag/go2rhythm-results-v13).

[5] Assignment 7 hardware telemetry and offline analysis. [Run archives](https://github.com/HuaijinPeter/BigRedGym/releases/tag/mae5110-assignment-7) · [Analysis and run manifest](https://github.com/HuaijinPeter/BigRedGym/tree/dev/docs/results/go2rhythm/hardware-2026-12-07) · [C deployment PR #40](https://github.com/LampLighterLab/BigRedGym/pull/40) · [B′+adv deployment PR #46](https://github.com/LampLighterLab/BigRedGym/pull/46).

[6] Music following with the stance-v6 policies. [Per-cycle results and command-path evaluation](https://github.com/HuaijinPeter/BigRedGym/blob/0b8296ba41eaf757a9938e5defb00d9e18ccc208/docs/results/go2rhythm/music-v6/summary.md).

**Contribution record.** Huaijin Hu led PPO training and music following. Zoey Mo led the IK/PD baseline and evaluation. [Original team repository history](https://github.com/HuaijinPeter/BigRedGym/commits/dev/) · [PPO and music-following history](https://github.com/HuaijinPeter/BigRedGym/commits/feature/rhythm-squat/) · [IK/PD and evaluation history](https://github.com/HuaijinPeter/BigRedGym/commits/feature/ikpd-baseline/).
