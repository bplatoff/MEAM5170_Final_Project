"""Offline Task 2.5 checks for the Phase 2 tube MPC, with carried or measured QP starts."""
import argparse
import csv
import json
from pathlib import Path
from dataclasses import replace

import numpy as np
import yaml

from planning.robust_control.friction_tube import p_norm_to_position_radius
from trackA.mid_layer.config import MidLayerConfig
from trackA.mid_layer.tube import TubeTracker
from trackC.course import Course
from trackC.metrics import (
    CMD_FN_MIN,
    LIMIT_FRACTION_OF_CONE,
    SLIP_WINDOW_STEPS,
    foot_signals,
    slip_windows,
)


FRICTION_FACES = 16  # Track A 2.6's inscribed per-foot pyramid


def friction_face_utilization(forces, foot_x, cfn, course, mu):
    """Largest commanded face projection divided by its bound, per sample.

    The flat-course frame is exact. On slopes the logged foot position
    estimates the surface frame used for the last held MPC force command.
    """
    theta = np.where((course.x1 < foot_x) & (foot_x < course.x2), course.theta, 0.0)
    forward = forces[:, 0] * np.cos(theta) + forces[:, 2] * np.sin(theta)
    lateral = forces[:, 1]
    angles = np.arange(FRICTION_FACES) * (2.0 * np.pi / FRICTION_FACES)
    projections = forward[:, None] * np.cos(angles) + lateral[:, None] * np.sin(angles)
    bound = mu * np.cos(np.pi / FRICTION_FACES) * cfn
    return np.divide(projections.max(axis=1), bound, out=np.full(len(cfn), np.nan),
                     where=(cfn > CMD_FN_MIN) & (bound > 0))


def analyze(log, course, cfg):
    """Return a run summary and one row of diagnostics per completed feedback interval."""
    if not cfg.use_qp:
        raise ValueError("Task 2.5 analysis expects a tube MPC run")
    sim_dt = float(log["sim_dt"])
    t = log["t"]
    if not np.isfinite(sim_dt) or sim_dt <= 0 or not np.all(np.isfinite(t)):
        raise ValueError("expected finite timestamps and a positive simulator step")
    stride = round(cfg.dt_fb / sim_dt)
    if stride < 1 or not np.isclose(stride * sim_dt, cfg.dt_fb, rtol=0, atol=1e-9):
        raise ValueError("simulation step must evenly divide the feedback period")
    if not np.allclose(np.diff(t), sim_dt, rtol=0, atol=1e-9):
        raise ValueError("log is missing simulation samples or has irregular timings")
    if not np.isclose(SLIP_WINDOW_STEPS * sim_dt, 0.02, rtol=0, atol=1e-9):
        raise ValueError("Track C's slip rule expects a 20 ms window at 2 ms per sample")

    ticks = np.arange(0, len(t), stride)
    if len(ticks) < 2:
        raise ValueError("need at least one complete feedback interval")
    src, dst = ticks[:-1], ticks[1:]

    tube = TubeTracker(cfg)
    A, B = tube.model["A"], tube.model["B"]
    x = np.column_stack((log["base_pos"][:, :2], log["base_lin_vel"][:, :2]))
    x_nom, a_nom = log["mid_x_nom"], log["mid_a_nom"]
    alpha = log["mid_tube_alpha"]

    def pnorm(e):
        return np.sqrt(np.einsum("ni,ij,nj->n", e, tube.P, e))

    # The runner writes one row before each simulation step and holds the
    # mid-layer diagnostics between feedback updates. A goal row can end the
    # run before a new update, so only check the controller channels at src.
    if not np.allclose(pnorm(x[src] - x_nom[src]), log["mid_e_pnorm"][src],
                       rtol=1e-7, atol=1e-8):
        raise ValueError("measured state does not align with the logged feedback updates")
    qp_tick = np.arange(len(src)) % cfg.qp_substeps == 0
    reset = (qp_tick & ~log["mid_qp_fallback"][src].astype(bool)
             if cfg.qp_start == "measured" else np.zeros(len(src), dtype=bool))
    if not np.allclose(x_nom[src[reset]], x[src[reset]], rtol=0, atol=1e-8):
        raise ValueError("successful measured QP updates do not match measured-state resets")
    if not np.allclose(alpha[src[reset]], 0.0, rtol=0, atol=1e-8):
        raise ValueError("tube width did not reset with the measured nominal state")
    if not np.isclose(alpha[src[0]], pnorm(x[src[:1]] - x_nom[src[:1]])[0], rtol=1e-7, atol=1e-8):
        raise ValueError("initial tube width does not match the initial tracking error")

    # Advance the old nominal and its bound through each completed interval.
    # Both QP modes propagate the same error model; only measured starts reset.
    nominal_next = x_nom[src] @ A.T + a_nom[src] @ B.T
    w = x[dst] - (x[src] @ A.T + log["mid_a_cmd"][src] @ B.T)
    e_before_reset = x[dst] - nominal_next
    w_norm, e_norm = pnorm(w), pnorm(e_before_reset)
    alpha_next = tube.rho * alpha[src] + tube.r_w
    radius_next = p_norm_to_position_radius(alpha_next, tube.P)
    e_xy = np.linalg.norm(e_before_reset[:, :2], axis=1)

    # The last destination can be a terminal row without a fresh feedback update.
    # Check continuity at every other destination, excluding measured-state resets.
    continuous = ~reset[1:]
    if not np.allclose(alpha[src[1:]][continuous], alpha_next[:-1][continuous],
                       rtol=1e-7, atol=1e-8):
        raise ValueError("logged tube widths do not match the configured disturbance model and QP start mode")
    if not np.allclose(x_nom[src[1:]][continuous], nominal_next[:-1][continuous],
                       rtol=1e-7, atol=1e-8):
        raise ValueError("nominal state did not propagate continuously; check QP mode and controller version")
    if not np.allclose(e_norm[:-1][continuous], log["mid_e_pnorm"][src[1:]][continuous],
                       rtol=1e-7, atol=1e-8):
        raise ValueError("reconstructed drift does not match the propagated nominal")
    yaw_error = log["mid_yaw_error"][src]
    heading_displacement = 2.0 * np.max(np.abs(cfg.circle_offsets)) * np.sin(yaw_error / 2.0)
    saturated = log["mid_cmd_saturated"][src].astype(bool)
    transitions = np.flatnonzero(np.diff(np.r_[False, saturated, False]))
    longest_saturated = (transitions[1::2] - transitions[::2]).max(initial=0)
    peak = int(np.argmax(w_norm))

    # Rotate the velocity-prediction error into the body axes at command time.
    # This diagnoses the response under lag_inverse using Jacob's existing fit.
    yaw = log["yaw"][src]
    cos_yaw, sin_yaw = np.cos(yaw), np.sin(yaw)
    dv_forward = cos_yaw * w[:, 2] + sin_yaw * w[:, 3]
    dv_lateral = -sin_yaw * w[:, 2] + cos_yaw * w[:, 3]

    in_stance = np.zeros((len(t), 4), dtype=bool)
    near_limit = in_stance.copy()
    above_mu_lo = in_stance.copy()
    slip = np.zeros(len(t), dtype=bool)
    contact = log["feet_contact"]
    for leg in range(4):
        signal = foot_signals(log, course, leg)
        in_stance[:, leg] = signal["cfn"] > CMD_FN_MIN
        utilization = friction_face_utilization(
            log["mpc_grf"][:, leg], log["feet_pos"][:, leg, 0], signal["cfn"], course, cfg.mu_lo
        )
        near_limit[:, leg] = utilization >= LIMIT_FRACTION_OF_CONE
        # This compares with the configured lower bound, not the ground truth
        # friction of each tile.
        above_mu_lo[:, leg] = in_stance[:, leg] & (signal["cr"] > cfg.mu_lo + 1e-9)
        for onset, _ in slip_windows(signal, contact[:, leg]):
            slip[onset:onset + SLIP_WINDOW_STEPS] = True

    # Associate force flags with completed intervals. The force in row j is
    # the latest solve already available when j was logged.
    interval_limit = near_limit[:dst[-1]].reshape(-1, stride, 4).any(axis=(1, 2))
    interval_above = above_mu_lo[:dst[-1]].reshape(-1, stride, 4).any(axis=(1, 2))
    interval_slip = slip[:dst[-1]].reshape(-1, stride).any(axis=1)
    stance_count = int(in_stance.sum())
    tol = 1e-8
    ratios = np.divide(e_norm, alpha_next, out=np.zeros_like(e_norm), where=alpha_next > 0)
    max_ratio = None if np.any((alpha_next == 0) & (e_norm > tol)) else float(ratios.max())
    summary = {
        "feedback_intervals": len(src),
        "feedback_dt_s": cfg.dt_fb,
        "qp_resets_at_interval_starts": int(reset.sum()),
        "conversion": cfg.conversion,
        "qp_start": cfg.qp_start,
        "r_w_pnorm": tube.r_w,
        "max_disturbance_pnorm": float(w_norm[peak]),
        "peak_disturbance_time_s": float(t[src[peak]]),
        "peak_disturbance_x_m": float(x[src[peak], 0]),
        "peak_disturbance_y_m": float(x[src[peak], 1]),
        "disturbance_exceedances": int(np.count_nonzero(w_norm > tube.r_w + tol)),
        "max_additional_r0_observed_pnorm": float(max(0.0, w_norm.max() - tube.r_w)),
        "max_tracking_error_pnorm": float(e_norm.max()),
        "tube_exceedances": int(np.count_nonzero(e_norm > alpha_next + tol)),
        "max_error_over_tube_before_reset": max_ratio,
        "max_horizontal_tracking_error_m": float(e_xy.max()),
        "max_yaw_error_rad": float(yaw_error.max()),
        "yaw_limit_rad": cfg.eps_yaw,
        "max_yaw_circle_shift_m": float(heading_displacement.max()),
        "yaw_exceedances": int(np.count_nonzero(yaw_error > cfg.eps_yaw + tol)),
        "saturated_intervals": int(saturated.sum()),
        "longest_saturated_stretch_s": float(longest_saturated * cfg.dt_fb),
        "forward_velocity_residual_rms_mps": float(np.sqrt(np.mean(dv_forward**2))),
        "lateral_velocity_residual_rms_mps": float(np.sqrt(np.mean(dv_lateral**2))),
        "friction_faces": FRICTION_FACES,
        "commanded_stance_near_pyramid_limit_fraction": (
            float(near_limit.sum() / stance_count) if stance_count else None
        ),
        "commanded_stance_above_mu_lo_fraction": (
            float(above_mu_lo.sum() / stance_count) if stance_count else None
        ),
        "intervals_overlapping_slip_windows": int(interval_slip.sum()),
    }
    columns = {
        "t_start_s": t[src],
        "t_end_s": t[dst],
        "disturbance_pnorm": w_norm,
        "r_w_pnorm": np.full(len(src), tube.r_w),
        "tracking_error_pnorm_before_reset": e_norm,
        "alpha_before_reset": alpha_next,
        "horizontal_tracking_error_m": e_xy,
        "tube_radius_m": radius_next,
        "yaw_error_rad_at_start": yaw_error,
        "saturated": saturated,
        "reset_at_start": reset,
        "forward_velocity_residual_mps": dv_forward,
        "lateral_velocity_residual_mps": dv_lateral,
        "near_pyramid_limit": interval_limit,
        "commanded_ratio_above_mu_lo": interval_above,
        "slip_window": interval_slip,
    }
    return summary, columns


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path, help="main NPZ from run_midlayer, using the agreed default config")
    parser.add_argument("--course", type=Path, help="override the course YAML path stored in the log")
    parser.add_argument("--csv", type=Path, help="write one row per 20 ms feedback interval")
    defaults = MidLayerConfig()
    parser.add_argument("--qp-start", choices=("carried", "measured"), default=defaults.qp_start,
                        help="QP start mode used for the logged run (default: current controller default)")
    parser.add_argument("--r0", type=float, default=defaults.r0, help="residual disturbance allowance used for the run")
    args = parser.parse_args()
    try:
        with np.load(args.log, allow_pickle=False) as log:
            course_path = args.course or Path(str(log["course_file"].item()))
            with course_path.open() as stream:
                course = Course(yaml.safe_load(stream)["course"])
            summary, columns = analyze(log, course, replace(defaults, qp_start=args.qp_start, r0=args.r0))
    except (OSError, KeyError, ValueError) as exc:
        parser.exit(2, f"Task 2.5 analysis failed: {exc}\n")
    if args.csv:
        with args.csv.open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(columns)
            writer.writerows(zip(*columns.values()))
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
