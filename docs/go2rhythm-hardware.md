# Go2 rhythm squat deployment

**Team** Zoey Mo (zm73) and Huaijin Hu (hh833)

Use the [dev branch](https://github.com/HuaijinPeter/BigRedGym/tree/dev), the
[team implementation](../go2_deploy/custom_implementation/zm73_hh833.py), and the
[wired and wireless course runbook](../README_DEPLOY.md). The team file follows
the current course `CustomConfig` interface. The loader selects the class by
task name, so the single file provides both PPO policies.

## Checkpoints and offline export

Extract `go2rhythm_stance_v6.zip` from the
[stance-v6 release](https://github.com/HuaijinPeter/BigRedGym/releases/tag/go2rhythm-stance_v6)
at the repository root. Keep each run's saved source snapshot with its
checkpoint. Each released run has one model, `model_1000.pt`. The exporter
chooses the latest model in the named run.

| Policy | Task | Path relative to `logs/` |
| --- | --- | --- |
| C | `go2rhythm` | `go2rhythm/Nov23_15-32-46_stance_v6/model_1000.pt` |
| B′ / B′+adv | `go2rhythm_reactive` | `go2rhythm_reactive/Nov23_15-52-59_stance_v6/model_1000.pt` |

```bash
uv sync --frozen
uv run --frozen python -m scripts.export_go2_policy --task go2rhythm \
  --run_name Nov23_15-32-46_stance_v6 --name stance_v6_C
uv run --frozen python -m scripts.export_go2_policy --task go2rhythm_reactive \
  --run_name Nov23_15-52-59_stance_v6 --name stance_v6_Bprime
```

The bundles go to `logs/policies/stance_v6_C/` and
`logs/policies/stance_v6_Bprime/`. The course deployment tool uses these
directories with `--bundle`. The released actors use the fixed observation scales below. The bundle records scales, posture and
gains. The team script on `dev` supplies the control rate, action filtering
and command schedule, so use the same checkout for export and deployment.
The checkpoints, saved configs and generated bundles stay outside Git.

## Observation and action contract

Pieces appear in the actor's training order. Deployment divides physical
observations by the listed scale before passing them to the actor.

| Piece | Length | Scale |
| --- | ---: | --- |
| Body angular velocity | 3 | 0.3 rad/s |
| Body-frame projected gravity | 3 | 1 |
| Joint angles relative to nominal | 12 | `[1.0472, 2.53075, 0.94247] × 4` rad |
| Joint velocity | 12 | `[2, 2, 4] × 4` rad/s |
| Previous joint-target residual | 12 | `[0.2, 0.3, 0.3] × 4` rad |
| C only, sin and cos of beat phase | 2 | 1 |
| C only, squat frequency | 1 | 2 Hz |
| C only, ramped squat amplitude | 1 | 0.05 m |
| C only, center height minus 0.27 m | 1 | 0.04 m |
| B′ only, reference height minus 0.27 m | 1 | 0.08 m |

C has 47 inputs and B′ has 43. Each emits 12 residuals in FL, FR, RL, RR leg
order, with hip, thigh, calf within each leg. The wireless stack multiplies by
`[0.2, 0.3, 0.3] × 4` rad, adds `[0, 0.9494, -1.8988] × 4` rad, and
maps the target to Unitree motor order. The nominal gains are
`kp = 20 Nm/rad` and `kd = 0.5 Nms/rad`. Use 50 Hz policy control with
action EMA disabled. LowCmd uses zero desired velocity and feed-forward
torque. The simulation clamps torques to its URDF limits. The staff dry run
must check the hardware's motor limits, requested joint targets and stop
behavior. The sim-only IK/PD arm includes velocity and support-torque
feed-forward and needs a separate hardware implementation.

## Full-song fixed-tempo profile

The current default commands **6 cm** amplitude about a **0.27 m** center
at **0.96665 Hz**. The 13 ms advance belongs to B′+adv. There are 2 s standing,
2 s ramping in, **299.259 s at full amplitude**, and 2 s ramping out, for a
305.259 s nominal profile before the controller holds center. The steady
duration is the nearest millisecond to the decoded length of the supplied
44.1 kHz recording of 发如雪 (13,197,312 sample frames).

Launch the bundled actor without `--rhythm_trial` to select this profile.
The built-in phase clock drives the robot. The MuJoCo expectation video uses
the same fixed profile and aligns a copy of the original audio to its nominal
beat grid. The deployed actor still runs at 50 Hz with kp/kd 20/0.5 and EMA off.
The UDP mode retains its separate 3 cm receiver cap. The 6 cm full-song
profile is a simulation expectation pending hardware validation.

## Session 1 (Dec 5): fixed tempo, no music

This record describes the historical `79c4343` checkout.

Run C, then B′+adv, on the built-in schedule. No music plays and nothing streams
to the robot; the laptop only deploys and pulls logs. Both policies run the same
short profile:

| Setting | Value |
| --- | --- |
| Squat frequency | 0.96665 Hz, the squat rate of the H4 song (115.998 BPM, every second beat) |
| Amplitude | 2 cm about the 0.27 m center |
| Profile | 2 s stand, 2 s ramp in, 12 s squats, 2 s ramp out (18 s), then hold the center |
| Control | 50 Hz, kp 20, kd 0.5, action EMA off |

The control settings reach the robot through this branch's `custom_config.py`
and `deploy_config.py`. Deploy from a checkout of this branch: the team file
alone, copied into another checkout, falls back to the course defaults (100 Hz,
kp 30, kd 2, EMA on).

1. Export both bundles as above (`stance_v6_C`, `stance_v6_Bprime`). The
   profile is read from the team file at deploy time, so existing bundles need
   no re-export.
2. Deploy C without `--rhythm_trial`:

   ```bash
   python3 scripts/deploy_go2_remote.py --host unitree@192.168.123.18 \
     --bundle logs/policies/stance_v6_C
   ```

   Check that the terminal prints `Go2RhythmDeploy`. Remote **A** starts the
   profile and **X** is the e-stop. Once the stop procedure has returned the
   robot to recovery, **A** replays the profile from the start.
3. End the C session in recovery (Ctrl+C, then `exit` if a shell prompt
   remains). Deploy B′+adv the same way with
   `--bundle logs/policies/stance_v6_Bprime` and check for
   `Go2RhythmReactiveDeploy`.
4. Pull the logs:
   `python3 scripts/deploy_go2_remote.py --host unitree@192.168.123.18 --pull_logs`.

Wireless runs work the same way. Add `--install` to the step 2 command, unplug,
start with **L1 + R1** and stop with **L2 + R2**. To switch to B′+adv, stop with
L2 + R2 and `--install` `logs/policies/stance_v6_Bprime`. Over the cable,
`tmux attach -t go2_deploy` shows the startup line with the class name.

Note each run's start and end time to match the CSVs with the video.
`control.csv` records the commanded phase and amplitude at every tick. Nominal
beats fall at the first custom-control tick + 2 s + n / 0.96665 s. For B′+adv
the logged phase runs 13 ms ahead of them.

Simulation baseline at this setting (MuJoCo, nominal dynamics, seed 123,
protocol v2, 14 beats): C bottoms land +2.3 ms after the beat with gain 0.98
and 0.6° peak tilt; B′+adv lands −2.5 ms with gain 0.99 and 1.3°. All four
feet stay in contact throughout.

## H4 in Upson 522

Planned for the second session (Dec 6), not for Dec 5.

Follow staff instructions for the initial checks and the first switch to custom
control. Test C first. Use the same precomputed beat map, clip, speaker, volume,
amplitude, center, beat subdivision, and conductor offset for both policies.
B′+adv retains its training-panel **13 ms** advance on the Jetson. Keep the
trained 50 Hz rate, gains, nominal posture and disabled action EMA for the pair.

A wired Ethernet connection carries SSH and the 50 Hz UDP music commands to
the Jetson (port 9870). The laptop plays the clip on a wired speaker and the
robot runs the actor. The Jetson limits amplitude to 3 cm and applies its
acceleration cap, 0.5–1.5 Hz frequency clamp and 2 cm/s amplitude slew.
With no packets for 0.5 s it ramps amplitude to zero. This holds the center under
custom control. The remote **X** is the course e-stop.

### 1. Confirm the cable and prepare the clip

Use the staff-approved Jetson account and address. The course defaults are
laptop `192.168.123.99/24`, Jetson `192.168.123.18`, and Jetson interface
`eth0`. On this Mac, plug in the Ethernet adapter, then use its device from
`networksetup -listallhardwareports`. Set `nic` to that device and run:

```bash
sudo ifconfig "$nic" inet 192.168.123.99 netmask 255.255.255.0 up
route -n get 192.168.123.18 | awk '/interface:/{print $2}'
ping -c 2 192.168.123.18
ssh -o ConnectTimeout=5 unitree@192.168.123.18 'ip -br address; command -v rsync tmux; test -d ~/BigRedGym/thirdparty/unitree_sdk2_python'
```

Leave the cable connected for this session. The Mac uses plain `python3` for
the SSH/rsync deploy wrapper and a local `logs/h4/venv/bin/python` for the audio
conductor. The Jetson uses the course Linux SDK and DDS runtime. On a supported
laptop with the repo's locked environment, the equivalent conductor prefix is
`uv run --frozen --with sounddevice python`. The laptop also needs FFmpeg and
a PortAudio output device (`libportaudio2` on Linux).

This Mac is staged with a steady section of the generated 124 BPM test track
and its beat map (`logs/h4/assets/h4_beats.json`). Every second beat gives about
1.03 Hz. To recreate the fallback from the repository root:

```bash
py=logs/h4/venv/bin/python
"$py" scripts/go2rhythm/make_test_track.py --out logs/h4/assets
"$py" scripts/go2rhythm/beat_map.py logs/h4/assets/test_track_100to124bpm.wav \
  --out logs/h4/assets/h4_beats.json --start 10.6 --duration 11.5 \
  --start_bpm 124 --tempo grid --truth logs/h4/assets/test_track_100to124bpm_truth.json
```

If the team brings the simulation chorus audio, create one beat map for the
58–104 s clip with `beat_map.py SONG.mp3 --start 58 --duration 46 --out MAP.json`.
Check the map and use it for both policies. The proposal caps H4 clips at 60 s.

### 2. Start C, then repeat with B′+adv

In Terminal 1, start a fresh wired trial. The wrapper syncs the working tree
from the repository root into the course checkout on the Jetson. Use the
staff-approved remote checkout. `--rhythm_trial` selects stream mode and stamps
the trial ID in the robot's metadata. Use a unique ID for each run.

```bash
trial=H4-C-01
python3 scripts/deploy_go2_remote.py --host unitree@192.168.123.18 \
  --bundle logs/policies/stance_v6_C --rhythm_trial "$trial"
```

Verify the printed bundle and `Go2RhythmDeploy`. Once staff clears the trial,
press remote **A** and confirm that the robot is stationary at zero amplitude
while awaiting music. In Terminal 2, with the same trial ID:

```bash
trial=H4-C-01
mkdir -p "logs/h4/trials/$trial"
logs/h4/venv/bin/python scripts/go2rhythm/stream_song.py \
  --beats logs/h4/assets/h4_beats.json --robot 192.168.123.18 \
  --every 2 --amp 0.02 --center 0.0 --offset_ms 0 \
  --log "logs/h4/trials/$trial/conductor.csv"
```

Start video with audible music before the clip, keeping the body and all four
feet visible. Use `q` in the conductor for a normal ramp-down. For aborts,
use remote **X** under the staff stop procedure. After returning to recovery
and following staff's shutdown instructions, press Ctrl+C in Terminal 1 and
then enter `exit` at the tmux shell prompt to clear the session.

For B′+adv, repeat both commands with `trial=H4-Badv-01` and
`--bundle logs/policies/stance_v6_Bprime` in Terminal 1. Verify
`Go2RhythmReactiveDeploy`. If staff approves calibration, `]` advances phase
by 10 ms and `[` delays it by 10 ms in the conductor. Use a separate trial ID
for calibration. Put the same final `--offset_ms` in both measured runs.
If staff adjusts amplitude or center, repeat the pair with those settings.

### 3. Retrieve and match the evidence

```bash
python3 scripts/deploy_go2_remote.py --host unitree@192.168.123.18 --pull_logs
grep -El 'H4-C-01|H4-Badv-01' logs/deploy/*/meta.json
```

Keep each matching `logs/deploy/<timestamp>/` directory with its conductor CSV,
beat map, audio hash, video with sound, and staff-provided CSVs. Log the trial ID
and time window for staff and record interventions and the reason for any abort.
`control.csv` includes the applied phase, frequency, amplitude and center,
the last UDP sequence and packet age, and timeout state. Join
`rhythm_packet_seq` to conductor `seq` within a trial. Use the video/audio for
end-to-end bottom timing. The laptop and Jetson monotonic clocks have separate
origins. Use `sportmodestate.csv` body height only if it remains valid and
sampled during low-level control. Otherwise use calibrated video or the
staff-approved height estimate. Use lowstate IMU, temperatures and foot loads
for tilt, motor temperature and contact, and flag missing channels.

Report matched steady-state beat errors (mean and SD), phase lock, height gain,
tilt, contact, temperature and interventions. Keep the proposal's criteria and
staff stop limits in view. The [music-v6 results](results/go2rhythm/music-v6/summary.md)
and [proposal v13](rhythm_squatting_proposal_v13.md) document the simulation
evidence and physical assessment.

## Offline validation

Both released actors exported and reloaded as TorchScript. For each actor,
550 samples at 50 Hz used MuJoCo state converted to synthetic Unitree
messages. The test compared the full scaled observation, frozen actor
output and final absolute joint target. Across both actors the largest
absolute difference was 1.9e-6 in the observation and 1.8e-6 in the raw
actor output. Unitree SDK/DDS, the Jetson control loop and physical motion
remain for the staff dry run.

Checkpoint SHA-256 values:

- C: `12c0f14fad158f11fde216293016df1bb90a122fe8f2c4ced12ffc49034eb9dc`
- B′: `ff1dc80705ccab38a7c2efb0ecd0726717af266cf77a61f094f0752123f16138`
