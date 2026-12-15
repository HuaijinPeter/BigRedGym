# December 5 Go2 session: 2 cm friction replay

We reran the documented first hardware profile to check whether ground-contact
settings could reproduce the shaking observed during the 2 cm hardware squats.
The previous foot-slip diagnostic used 6 cm.
[December 5 profile](https://github.com/HuaijinPeter/BigRedGym/blob/79c43439fb4fbf9e92c0bc743a98e8f5440cca3b/docs/go2rhythm-hardware.md#session-1-dec-5-fixed-tempo-no-music) ·
[6 cm diagnostic](https://github.com/HuaijinPeter/BigRedGym/releases/tag/go2rhythm-foot-slip-diagnostic-2026-12-06)

## Matched setup

C and B′+adv used the released stance-v6 actor at iteration 1000. The
onboard schedule used 0.96665 Hz and 2 cm about a 0.27 m center. Each trial
had 2 s standing, 2 s ramping in, 12 s at full amplitude, and 2 s ramping out.
B′+adv retained its 13 ms advance. The actor, PD loop and MuJoCo CPU physics
ran at 50 Hz with kp/kd 20/0.5 and action EMA off. There was one deterministic
rollout per policy and surface, with nominal dynamics, seed 123, and a
standardized simulated starting pose. The original deployment observation
and action conversion ran at every tick.

The first four surface settings changed the sliding coefficient while retaining
the nominal pyramidal contact cone. The fifth reproduced the previous
high-friction diagnostic with μ=10, an elliptic cone, an impedance ratio of
100 and three NoSlip iterations. The μ=0.5 case lowered both contacting
surfaces because the model mixes same-priority friction with a maximum.
Each 18 s trace ends early if the simulator flags termination.

## Results

Eight of the ten runs completed the profile. They kept all four feet above
5 N throughout the 12 s steady window, with peak steady tilt below 1.67° and
10–25 Hz roll/pitch gyroscope RMS under 0.070°/s. With high friction and the
NoSlip settings, contact slip RMS fell from 26.44 to 1.41 mm/s for C and
from 14.23 to 1.72 mm/s for B′+adv relative to nominal. The steady gyro RMS
was similar to nominal for both controllers.

| Surface | Policy | Peak tilt (°) | Gyro RMS, 10–25 Hz (°/s) | Slip RMS (mm/s) | Height gain |
| --- | --- | ---: | ---: | ---: | ---: |
| μ=0.5 | C | 0.66 | 0.0697 | 16.55 | 0.976 |
| μ=0.5 | B′+adv | 1.11 | 0.0064 | 8.58 | 0.958 |
| μ=1.0, nominal | C | 0.61 | 0.0654 | 26.44 | 0.984 |
| μ=1.0, nominal | B′+adv | 1.35 | 0.0056 | 14.23 | 0.987 |
| μ=2.0 | C | 0.55 | 0.0555 | 19.06 | 1.060 |
| μ=2.0 | B′+adv | 1.65 | 0.0163 | 13.74 | 0.972 |
| μ=10 + NoSlip | C | 0.82 | 0.0629 | 1.41 | 0.992 |
| μ=10 + NoSlip | B′+adv | 1.67 | 0.0057 | 1.72 | 0.977 |

At μ=10 with the original pyramidal cone, both simulations terminated at
0.22 s during standing. The squat amplitude was still zero. These two runs
have no steady measurements and are included as early-termination traces.

![Steady-state body gyro and contact slip at 2 cm](steady_comparison.png)

The tested settings did not reproduce the reported squat-phase shaking.
The extreme pyramidal case produced an earlier, different failure. Floor
friction on the hardware was unmeasured, and matched December 5 telemetry
was unavailable for a quantitative jitter comparison. These runs test
contact settings in simulation and leave the hardware cause unresolved.

## Reproduce and download

Start with the exported `stance_v6_C` and `stance_v6_Bprime` bundles and
the released run snapshots. The reproduction command is:

```bash
uv run --frozen python -m scripts.go2rhythm.dec5_friction_replay \
  --out logs/go2rhythm_eval/dec5-2cm-friction
```

The [summary CSV](summary.csv) includes standing, ramp-in, steady and ramp-out
windows. Gyro, joint-velocity and target jitter use endpoint detrending and
Hann-windowed band RMS. Gyro RMS averages roll and pitch power. Slip RMS
uses the XY velocity of the spherical foot's estimated ground-contact point
when its vertical foot load exceeds 5 N. Height gain and signed lag come
from a sinusoidal fit to the steady height trace against the nominal phase.

The [release archive](https://github.com/HuaijinPeter/BigRedGym/releases/tag/go2rhythm-dec5-2cm-friction)
contains the ten 50 Hz NPZ traces, summary CSV and manifest with both model
hashes. Foot arrays use FL, FR, RL, RR order. The data contain commanded
and measured height, qpos, gyro, tilt, joint state and targets, observations,
actor outputs, foot loads, contact slip and termination flags. An unmeasured
contact velocity is stored as NaN. The release packages simulation data only.
