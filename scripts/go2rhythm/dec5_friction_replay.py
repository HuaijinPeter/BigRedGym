"""Replay the documented Dec 5 hardware profile and measure simulated jitter."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
from types import SimpleNamespace

import mujoco
import numpy as np
import torch

from go2_deploy.policy_bundle import load_bundle
from go2_deploy.state import State
from go2_deploy.utility import deploy_utility
from gym.utils.helpers import set_seed
from gym.utils.original_cfg import original_task_from_run

HARDWARE_PROFILE_REV = "79c43439fb4fbf9e92c0bc743a98e8f5440cca3b"
SEED = 123
FREQUENCY_HZ, AMPLITUDE_M, CENTER_M = 0.96665, 0.02, 0.27
STAND_S, RAMP_S, STEADY_S = 2.0, 2.0, 12.0
DURATION_S = STAND_S + 2 * RAMP_S + STEADY_S
WINDOWS = {"stand": (0, 2), "ramp_in": (2, 4), "steady": (4, 16), "ramp_out": (16, 18)}
POLICIES = {"C": ("stance_v6_C", 0.0), "Bprime_adv": ("stance_v6_Bprime", 0.013)}
SURFACES = {
    "low": (0.5, False),
    "nominal": (1.0, False),
    "moderate_mu": (2.0, False),
    "high_mu": (10.0, False),
    "high_mu_noslip": (10.0, True),
}


def build_env(cfg, run):
    with original_task_from_run(cfg.task_name, run) as (task, env_cfg, train_cfg):
        from gym.envs.base.domain_randomization import (
            apply_domain_randomization_override,
        )
        from gym.envs.base.mujoco_cpu_backend import MuJocoCPUBackend

        env_cfg.env.num_envs = 1
        env_cfg.env.episode_length_s = DURATION_S + 5
        env_cfg.commands.resampling_time = DURATION_S + 5
        env_cfg.commands.tempo_switch_prob = 0.0
        env_cfg.init_state.reset_mode = "reset_to_basic"
        env_cfg.push_robots.toggle = False
        env_cfg.seed = set_seed(SEED)
        ctrl = env_cfg.control
        assert ctrl.ctrl_frequency == ctrl.desired_sim_frequency == cfg.ctrl_freq == 50
        assert set(ctrl.stiffness.values()) == {cfg.kp} == {20.0}
        assert set(ctrl.damping.values()) == {cfg.kd} == {0.5}
        assert not cfg.exp_moving_avg and cfg.obs_vector == train_cfg.actor.obs
        assert train_cfg.actor.actions == ["dof_pos_target"]
        ctrl.decimation = 1
        ctrl.ctrl_dt = env_cfg.sim_dt = 1 / cfg.ctrl_freq
        apply_domain_randomization_override(env_cfg, "off")
        env = task(env_cfg, "cpu", headless=True, backend=MuJocoCPUBackend())
    torch.testing.assert_close(env.default_dof_pos.reshape(-1), cfg.default_dof_pos)
    return env


def contact_settings(model, mu, noslip):
    floors = np.flatnonzero(
        (model.geom_bodyid == 0) & (model.geom_type == mujoco.mjtGeom.mjGEOM_PLANE)
    )
    assert len(floors) == 1 and model.npair == 0
    floor = int(floors[0])
    assert model.geom_friction[floor, 0] == 1.0
    assert model.opt.cone == mujoco.mjtCone.mjCONE_PYRAMIDAL
    assert model.opt.impratio == 1 and model.opt.noslip_iterations == 0
    if mu < 1.0:
        # Same-priority geoms use the larger coefficient. Lower both surfaces.
        model.geom_friction[:, 0] = mu
    else:
        model.geom_friction[floor, 0] = mu
    if noslip:
        model.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        model.opt.impratio = 100
        model.opt.noslip_iterations = 3
        model.opt.noslip_tolerance = 1e-10
    return floor, {
        "mu": mu,
        "cone": mujoco.mjtCone(model.opt.cone).name,
        "impratio": float(model.opt.impratio),
        "noslip_iterations": int(model.opt.noslip_iterations),
        "noslip_tolerance": float(model.opt.noslip_tolerance),
    }


def loaded_slip(model, data, floor, body_to_foot, loads, jacobian):
    speed = np.full(4, np.nan)
    for con in data.contact:
        if con.efc_address < 0 or floor not in con.geom:
            continue
        other = int(con.geom[1] if con.geom[0] == floor else con.geom[0])
        body = int(model.geom_bodyid[other])
        index = body_to_foot.get(body)
        if index is None or loads[index] <= 5:
            continue
        assert model.geom_type[other] == mujoco.mjtGeom.mjGEOM_SPHERE
        point = data.geom_xpos[other].copy()
        point[2] -= model.geom_size[other, 0]
        mujoco.mj_jac(model, data, jacobian, None, point, body)
        speed[index] = np.linalg.norm(jacobian[:2] @ data.qvel)
    return speed


@torch.inference_mode()
def rollout(actor, cfg, env, floor):
    impl = cfg.custom_impl
    controller = SimpleNamespace(
        cfg=cfg,
        obs_vec_size=cfg.obs_dim(),
        last_action=torch.zeros(2, 12),
        _state=State.CUSTOM_CTRL,
        **impl.get_custom_buffers_dict(),
    )
    sdk = deploy_utility.QGYM_TO_UNITREE_JOINT_IDX
    scale = torch.tensor(cfg.DeployScaling.dof_pos_target)
    backend = env._backend
    model, data = backend._mjm, backend._datas[0]
    foot_inds = env.feet_indices.tolist()
    foot_ids = backend._canonical_to_native_body_np[foot_inds]
    assert len(foot_ids) == 4
    body_to_foot = {int(body): i for i, body in enumerate(foot_ids)}
    jacobian = np.empty((3, model.nv))
    trace = {
        name: []
        for name in (
            "time_s",
            "qpos",
            "height_m",
            "nominal_height_m",
            "policy_reference_height_m",
            "gyro_rad_s",
            "tilt_deg",
            "q_rad",
            "dq_rad_s",
            "obs",
            "raw_action",
            "target_rad",
            "foot_center_xy_m",
            "foot_load_n",
            "slip_m_s",
            "terminated",
        )
    }
    for tick in range(round(DURATION_S * cfg.ctrl_freq)):
        t = tick / cfg.ctrl_freq
        impl.update_custom_buffers(controller, t)
        gyro = env.base_ang_vel[0].numpy().copy()
        message = SimpleNamespace(
            motor_state=[
                SimpleNamespace(q=q, dq=dq)
                for q, dq in zip(
                    env.dof_pos[0, sdk].tolist(), env.dof_vel[0, sdk].tolist()
                )
            ],
            imu_state=SimpleNamespace(
                quaternion=env.base_quat[0, [3, 0, 1, 2]].tolist(),
                gyroscope=gyro.tolist(),
            ),
        )
        obs = deploy_utility.lowstate_to_obs(controller, message)
        raw_action = actor(obs)
        action = raw_action * scale
        assert torch.isfinite(action).all()
        absolute_target = deploy_utility.action_to_target_pos(controller, action)
        loads = env.contact_forces[0, foot_inds, 2].numpy().copy()
        elapsed = max(0.0, t - STAND_S)
        nominal_amp = AMPLITUDE_M * max(
            0.0, min(1.0, elapsed / RAMP_S, (2 * RAMP_S + STEADY_S - elapsed) / RAMP_S)
        )
        row = (
            t,
            data.qpos.copy(),
            float(env.base_height[0, 0]),
            CENTER_M - nominal_amp * math.cos(math.tau * FREQUENCY_HZ * elapsed),
            CENTER_M - controller.rhythm_amplitude * math.cos(controller.rhythm_phase),
            gyro,
            math.degrees(math.acos(float((-env.projected_gravity[0, 2]).clamp(-1, 1)))),
            env.dof_pos[0].numpy().copy(),
            env.dof_vel[0].numpy().copy(),
            obs.numpy().copy(),
            raw_action.numpy().copy(),
            absolute_target.numpy().copy(),
            data.xpos[foot_ids, :2].copy(),
            loads,
            loaded_slip(model, data, floor, body_to_foot, loads, jacobian),
            bool(env.terminated[0]),
        )
        for series, value in zip(trace.values(), row, strict=True):
            series.append(value)
        if row[-1]:
            break
        controller.last_action[0].copy_(action)
        env.dof_pos_target[0].copy_(action)
        env.dof_vel_target.zero_()
        env.tau_ff.zero_()
        env.step()
    return {name: np.asarray(values) for name, values in trace.items()}


def band_rms(series, hz, cutoff):
    """Hann-windowed, endpoint-detrended RMS, consistent with the trot gate."""
    ramp = np.linspace(0, 1, len(series))[:, None]
    detrended = series - (series[0] + ramp * (series[-1] - series[0]))
    window = np.hanning(len(series))
    power = (
        abs(np.fft.rfft(detrended * window[:, None], axis=0, norm="forward")) ** 2 * 2
    )
    if len(series) % 2 == 0:
        power[-1] *= 0.5
    band = np.fft.rfftfreq(len(series), 1 / hz) >= cutoff
    return float(np.sqrt(power[band].sum(axis=0).mean() / np.mean(window**2)))


def summarize(trace, hz, surface, policy):
    t = trace["time_s"]
    rows = []
    failure = trace["terminated"]
    termination_s = float(t[failure][0]) if failure.any() else None
    for window, (lo, hi) in WINDOWS.items():
        mask = (t >= lo) & (t < hi) & ~failure
        complete = np.count_nonzero(mask) == round((hi - lo) * hz)
        slip = trace["slip_m_s"][mask]
        active = slip[np.isfinite(slip)]
        loaded = trace["foot_load_n"][mask] > 5
        assert len(active) >= 0.9 * np.count_nonzero(loaded)
        gyro = np.degrees(trace["gyro_rad_s"][mask, :2])
        metrics = {
            "surface": surface,
            "policy": policy,
            "window": window,
            "window_complete": complete,
            "first_termination_s": termination_s,
        }
        if complete:
            metrics |= {
                "tilt_peak_deg": float(trace["tilt_deg"][mask].max()),
                "gyro_xy_3_to_25_hz_rms_deg_s": band_rms(gyro, hz, 3),
                "gyro_xy_10_to_25_hz_rms_deg_s": band_rms(gyro, hz, 10),
                "target_10_to_25_hz_rms_rad": band_rms(
                    trace["target_rad"][mask], hz, 10
                ),
                "joint_dq_10_to_25_hz_rms_rad_s": band_rms(
                    trace["dq_rad_s"][mask], hz, 10
                ),
                "loaded_slip_rms_mm_s": float(1000 * np.sqrt(np.mean(active**2)))
                if len(active)
                else None,
                "all_feet_loaded_fraction": float(loaded.all(axis=1).mean()),
            }
        if window == "steady" and complete:
            phase = math.tau * FREQUENCY_HZ * (t[mask] - STAND_S)
            design = np.column_stack(
                [np.ones_like(phase), np.cos(phase), np.sin(phase)]
            )
            _, c, s = np.linalg.lstsq(design, trace["height_m"][mask], rcond=None)[0]
            metrics["height_gain_fit"] = math.hypot(c, s) / AMPLITUDE_M
            metrics["height_fit_lag_ms"] = (
                1000 * math.atan2(-s, -c) / (math.tau * FREQUENCY_HZ)
            )
        rows.append(metrics)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--bundles", type=Path, default=Path("logs/policies"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(1)
    manifest = {
        "hardware_profile_documented_at": HARDWARE_PROFILE_REV,
        "repository_base": subprocess.check_output(
            ["git", "rev-parse", "HEAD"], text=True
        ).strip(),
        "mujoco": mujoco.__version__,
        "torch": str(torch.__version__),
        "backend": "MuJoCo CPU",
        "seed": SEED,
        "control_hz": 50,
        "physics_hz": 50,
        "frequency_hz": FREQUENCY_HZ,
        "amplitude_m": AMPLITUDE_M,
        "center_m": CENTER_M,
        "segments_s": [STAND_S, RAMP_S, STEADY_S, RAMP_S],
        "kp": 20,
        "kd": 0.5,
        "ema": False,
        "windows_s": WINDOWS,
        "foot_order": ["FL", "FR", "RL", "RR"],
        "policy": {},
        "surface": {},
    }
    rows = []
    for policy, (bundle, advance) in POLICIES.items():
        actor, cfg = load_bundle(args.bundles / bundle)
        impl = cfg.custom_impl
        impl.schedule_source = "fixed"
        impl.frequency_hz, impl.amplitude_m, impl.center_offset_m = (
            FREQUENCY_HZ,
            AMPLITUDE_M,
            0.0,
        )
        impl.stand_s, impl.ramp_s, impl.steady_s = STAND_S, RAMP_S, STEADY_S
        assert impl.advance_s == advance
        run = Path(cfg.bundle_meta["provenance"]["run_dir"])
        if not run.is_dir():
            run = Path("logs", cfg.task_name, run.name)
        digest = hashlib.sha256((run / "model_1000.pt").read_bytes()).hexdigest()
        manifest["policy"][policy] = {
            "task": cfg.task_name,
            "advance_s": advance,
            "run": run.name,
            "checkpoint": "model_1000.pt",
            "checkpoint_sha256": digest,
            "actor_sha256": cfg.bundle_meta["policy_sha256"],
        }
        for surface, (mu, noslip) in SURFACES.items():
            env = build_env(cfg, run)
            try:
                floor, contact = contact_settings(env._backend._mjm, mu, noslip)
                manifest["surface"][surface] = contact
                trace = rollout(actor, cfg, env, floor)
            finally:
                env._backend.close()
            np.savez_compressed(args.out / f"{policy}_{surface}.npz", **trace)
            metrics = summarize(trace, cfg.ctrl_freq, surface, policy)
            rows.extend(metrics)
            print(json.dumps(metrics[2]), flush=True)
    with (args.out / "summary.csv").open("w", newline="") as file:
        columns = list(dict.fromkeys(key for row in rows for key in row))
        writer = csv.DictWriter(file, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)
    (args.out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")


if __name__ == "__main__":
    main()
