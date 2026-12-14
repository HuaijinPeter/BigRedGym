# December 7 Go2Rhythm hardware data

The archive names use the deployment logger's timestamps. Each archive contains `control.csv`, `lowstate.csv`, `sportmodestate.csv`, `meta.json`, `exit.json`, and `terminal.log`. The public copies preserve the telemetry and terminal log byte for byte. The local training directory in `meta.json` was made repository-relative.

| Policy | Archive | Deployment source recorded in `meta.json` | Bundle label |
| --- | --- | --- | --- |
| B′+adv | [2026-12-07_08-12-20.zip](https://github.com/HuaijinPeter/BigRedGym/releases/download/mae5110-assignment-7/2026-12-07_08-12-20.zip) | [`a4652fe`](https://github.com/CMDHL/BigRedGym/commit/a4652fe349115750cc9c3c51ad47da1ae58366d4) | `music_v3` |
| C | [2026-12-07_08-23-32.zip](https://github.com/HuaijinPeter/BigRedGym/releases/download/mae5110-assignment-7/2026-12-07_08-23-32.zip) | [`5368cdc`](https://github.com/CMDHL/BigRedGym/commit/5368cdc6f6705f07d3ee85f168ba74c0755f8562) | `music_baseline` |

The Git commits identify the deployment code. The exported actor SHA-256 values and training run labels are in the run metadata. The training checkpoint files for these specific exports were unavailable for verification.

- [Assignment 7 report (PDF)](https://github.com/HuaijinPeter/BigRedGym/releases/download/mae5110-assignment-7/assignment-7-report.pdf) · [editable Markdown](../../../assignment-7-report.md)
- [Per-cycle timing and gain](hardware_cycles.csv) · [aggregate run metrics](hardware_summary.json) · [height trace](hardware_tracking.png)

## Reproduce the offline analysis

With NumPy, SciPy, and Matplotlib installed, run the command below from this directory. Pass the paths to the two downloaded ZIPs. The script reads the recorded telemetry and writes its results to the first argument, which is an existing output directory.

```sh
mkdir -p /tmp/go2rhythm-hardware-results
python analyze_hardware.py /tmp/go2rhythm-hardware-results \
  /path/to/2026-12-07_08-12-20.zip /path/to/2026-12-07_08-23-32.zip
```
