"""Summarize fixed-clock timing from the two captured Go2 deployment ZIPs.

Usage: python analyze_hardware.py OUTPUT_DIR FIRST_ZIP SECOND_ZIP
Dependencies: NumPy, SciPy, Matplotlib. No simulator or robot is accessed.
"""

import csv
import io
import json
import sys
from pathlib import Path
from zipfile import ZipFile

import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import savgol_filter
from scipy.spatial.transform import Rotation


def read_columns(archive, filename, columns, state=None):
    member = next(name for name in archive.namelist() if name.endswith('/' + filename))
    with archive.open(member) as raw:
        reader = csv.reader(io.TextIOWrapper(raw))
        header = next(reader)
        indices = [header.index(column) for column in columns]
        state_index = header.index('state')
        return np.array([
            [float(row[index]) for index in indices]
            for row in reader if state is None or row[state_index] == state
        ])


def height_and_tilt(q, quat):
    # Go2 URDF geometry, in Unitree order FR, FL, RR, RL.
    hip, thigh, calf = q.reshape(-1, 4, 3).transpose(2, 0, 1)
    hip_x = np.array([0.1934, 0.1934, -0.1934, -0.1934])
    side = np.array([-1, 1, -1, 1])
    lateral = side * 0.0955
    leg_z = -0.213 * (np.cos(thigh) + np.cos(thigh + calf))
    foot_body = np.stack((
        hip_x - 0.213 * (np.sin(thigh) + np.sin(thigh + calf)),
        side * 0.0465 + lateral * np.cos(hip) - leg_z * np.sin(hip),
        lateral * np.sin(hip) + leg_z * np.cos(hip),
    ), axis=-1)
    vertical = Rotation.from_quat(quat, scalar_first=True).as_matrix()[:, 2, :]
    foot_height = np.einsum('tfi,ti->tf', foot_body, vertical)
    tilt = np.degrees(np.arccos(np.clip(vertical[:, 2], -1, 1)))
    return -foot_height.mean(axis=1), tilt


def analyze(path):
    with ZipFile(path) as archive:
        meta = json.loads(archive.read(next(n for n in archive.namelist() if n.endswith('/meta.json'))))
        state = 'CUSTOM_CTRL'
        control = read_columns(archive, 'control.csv', [
            't', 'rhythm_phase', 'rhythm_frequency', 'rhythm_amplitude',
        ], state)
        low = read_columns(archive, 'lowstate.csv', [
            't', *[f'motor{i}_q' for i in range(12)],
            *[f'imu_quat_{c}' for c in 'wxyz'], *[f'foot_force_{i}' for i in range(4)],
            *[f'motor{i}_temperature' for i in range(12)],
        ], state)
        sport_rows = len(read_columns(archive, 'sportmodestate.csv', ['t'], state))

    clock, phase, frequency, amplitude = control.T
    f = float(np.median(frequency))
    assert np.allclose(frequency, f) and np.all(np.diff(clock) > 0)
    advance = meta['custom']['advance_s']
    # Undo the command advance so both policies use the unadvanced clock.
    logged_phase = np.unwrap(phase)
    reference = logged_phase - 2 * np.pi * f * advance
    steady = np.isclose(amplitude, amplitude.max(), rtol=0, atol=1e-6)
    start, end = clock[steady][[0, -1]]
    assert np.all(steady[np.searchsorted(clock, start):])
    t = low[:, 0]
    assert np.all(np.diff(t) > 0)
    h, tilt = height_and_tilt(low[:, 1:13], low[:, 13:17])
    dt = 0.002
    t_grid = np.arange(t[0], t[-1], dt)
    h_grid = np.interp(t_grid, t, h)

    def score(window):
        smoothed = savgol_filter(h_grid, window, 3)
        complete = (start + 0.5 / f, min(end, t_grid[-1]) - 0.5 / f)
        beat_phase = 2 * np.pi * np.arange(1, int(reference[-1] / (2 * np.pi)) + 1)
        positive = logged_phase > 0
        beats = np.interp(beat_phase, reference[positive], clock[positive])
        beats = beats[(beats >= complete[0]) & (beats <= complete[1])]
        cycles = []
        for beat in beats:
            left, right = np.searchsorted(t_grid, [beat - 0.5 / f, beat + 0.5 / f])
            values = smoothed[left:right]
            bottom = left + np.argmin(values)
            assert left < bottom < right - 1
            before, minimum, after = smoothed[bottom - 1:bottom + 2]
            offset = 0.5 * (before - after) / (before - 2 * minimum + after)
            bottom_time = t_grid[bottom] + dt * offset
            gain = (values.max() - values.min()) / (2 * amplitude.max())
            cycles.append((beat - clock[0], (bottom_time - beat) * 1000, gain))
        return smoothed, np.array(cycles)

    smoothed, cycles = score(51)
    name = 'Bprime+adv' if 'reactive' in meta['task_name'] else 'C'
    steady_low = (t >= start) & (t <= end)
    details = dict(
        policy=name, custom_s=float(clock[-1] - clock[0]), steady_s=float(end - start),
        freq_hz=f, command_amplitude_m=float(amplitude.max()),
        control_rows=len(control), lowstate_rows=len(low), sport_rows=sport_rows,
        cycles=len(cycles), lag_ms=float(cycles[:, 1].mean()),
        sd_ms=float(cycles[:, 1].std(ddof=1)), gain=float(cycles[:, 2].mean()),
        peak_steady_tilt_deg=float(tilt[steady_low].max()),
        peak_custom_tilt_deg=float(tilt.max()), max_custom_motor_temp_c=float(low[:, 21:].max()),
        steady_four_positive_pct=float(100 * (low[steady_low, 17:21] > 0).all(axis=1).mean()),
        steady_force_min=low[steady_low, 17:21].min(axis=0).tolist(),
        sensitivity_ms=[float(score(win)[1][:, 1].mean()) for win in (41, 61)],
        control_step_ms=(1000 * np.quantile(np.diff(clock), [0.01, 0.5, 0.99])).tolist(),
    )
    ref_height = -amplitude * np.cos(reference)
    return details, cycles, t_grid - clock[0], smoothed, clock - clock[0], ref_height


def main():
    output = Path(sys.argv[1])
    results = [analyze(Path(path)) for path in sys.argv[2:]]
    output.joinpath('hardware_summary.json').write_text(
        json.dumps([result[0] for result in results], indent=2) + '\n'
    )
    with output.joinpath('hardware_cycles.csv').open('w', newline='') as file:
        writer = csv.writer(file, lineterminator='\n')
        writer.writerow(['policy', 'reference_bottom_s', 'bottom_minus_reference_ms', 'height_gain'])
        for details, cycles, *_ in results:
            writer.writerows((details['policy'], *[f'{value:.6f}' for value in cycle]) for cycle in cycles)

    plt.rcParams.update({'font.size': 9, 'axes.spines.top': False, 'axes.spines.right': False})
    figure, axes = plt.subplots(1, 2, figsize=(7.1, 2.0), sharey=True, layout='constrained')
    for ax, result, color in zip(axes, results, ('#236988', '#a25028'), strict=True):
        details, _, time, height, control_time, reference = result
        label = 'B′+adv' if details['policy'] == 'Bprime+adv' else 'C'
        window = (time >= 8) & (time <= 12)
        ax.plot(control_time, reference * 100, '--', lw=1.05, color='#5d6471', label='Clock reference')
        ax.plot(time, 100 * (height - height[window].mean()), lw=1.35, color=color, label='Encoder + IMU estimate')
        ax.set(xlim=(8, 12), xticks=(8, 9, 10, 11, 12), title=label, xlabel='Time in custom control (s)')
        ax.grid(axis='y', alpha=0.23)
    axes[0].set_ylabel('Height variation (cm)')
    axes[1].legend(loc='upper right', fontsize=7.2, frameon=True, framealpha=0.95)
    figure.savefig(output / 'hardware_tracking.png', dpi=180)
    figure.savefig(output / 'hardware_tracking.pdf')


if __name__ == '__main__':
    main()
