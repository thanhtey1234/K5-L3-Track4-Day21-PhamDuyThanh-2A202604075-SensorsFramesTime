"""ST3: paired Monte Carlo experiment on chessboard image coverage.

Run with the separate stretch environment, e.g.::

    .venv-stretch/Scripts/python.exe stretch/calib_coverage.py --trials 30

Only synthetic observations are used. Seed 20261207 is a calendar seed chosen
before simulation, independent of all lab logs/answers. Each trial has new poses
and noise; paired datasets share board, depth, rotation, and pixel-noise draws.
Only lateral translation changes. All five Brown-Conrady distortion coefficients
and fx, fy, cx, cy are fitted; no true intrinsics initialize the optimizer.

OpenCV projection/calibration API reference:
https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

IMAGE_SIZE = (1280, 720)
TRUE_K = np.array([[900., 0., 640.], [0., 880., 360.], [0., 0., 1.]])
TRUE_D = np.array([-0.15, 0.04, 0.001, -0.001, 0.02])
BOARD = np.zeros((54, 3), dtype=np.float32)
BOARD[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2) * 0.03
BOARD[:, :2] -= BOARD[:, :2].mean(axis=0)


def make_paired_views(seed: int, noise_px: float = 0.25, n_views: int = 18):
    """Generate visible 9x6 corner boards with varied pitch/yaw/roll and depth.

    Full coverage visits a 3x3 image grid twice by default; center coverage uses
    the same per-view jitter around the principal point. Board metric size and
    distance are identical per pair (perspective naturally changes at the edges).
    """
    rng = np.random.default_rng(seed)
    views = {"center": [], "full": []}
    grid = np.array([(x, y) for y in (-225., 0., 225.)
                     for x in (-440., 0., 440.)])
    for i in range(n_views):
        rvec = np.deg2rad(rng.uniform([-30, -30, -15], [30, 30, 15]))
        depth = rng.uniform(1.15, 1.55)
        jitter = rng.uniform(-12., 12., size=2)
        noise = rng.normal(0., noise_px, (len(BOARD), 2))
        for mode in views:
            offset = jitter + (grid[i % 9] if mode == "full" else 0.)
            tvec = np.array([offset[0] / TRUE_K[0, 0] * depth,
                             offset[1] / TRUE_K[1, 1] * depth, depth])
            clean = cv2.projectPoints(BOARD, rvec, tvec, TRUE_K,
                                      TRUE_D)[0].reshape(-1, 2)
            if not (np.all(clean > [0, 0]) and np.all(clean < IMAGE_SIZE)):
                raise ValueError("Synthetic board escaped the image")
            views[mode].append({"image": (clean + noise).astype(np.float32),
                                "clean": clean, "rvec": rvec.copy(),
                                "tvec": tvec})
    return views


def fit_camera(views):
    """Jointly fit intrinsics, five distortion terms, and each board pose."""
    rms, K, distortion, _, _ = cv2.calibrateCamera(
        [BOARD] * len(views), [v["image"] for v in views], IMAGE_SIZE,
        None, None, criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT,
                              150, 1e-10))
    return {"rms_px": float(rms), "K": K, "distortion": distortion.ravel()}


def heldout_rms(views, K, distortion):
    """Forward-projection RMS on noiseless full-FOV corners at KNOWN test poses.

    Known simulation poses avoid inverse-distortion/solvePnP divergence when
    central calibration produces wildly unconstrained radial coefficients.
    This diagnostic includes principal-point bias; unlike training RMS, poses
    cannot absorb it. It is not an operational pose-estimation accuracy score.
    """
    residuals = []
    for view in views:
        predicted = cv2.projectPoints(BOARD, view["rvec"], view["tvec"], K,
                                     distortion)[0].reshape(-1, 2)
        residuals.extend(np.sum((predicted.astype(np.float64) - view["clean"]) ** 2,
                                axis=1))
    return float(np.sqrt(np.mean(residuals)))


def summarize(values):
    values = np.asarray(values, dtype=float)
    return {"mean": float(np.mean(values)), "median": float(np.median(values)),
            "std": float(np.std(values)),
            "p05": float(np.percentile(values, 5)),
            "p95": float(np.percentile(values, 95)),
            "min": float(values.min()), "max": float(values.max())}


def run_experiment(trials=30, seed=20261207, noise_px=0.25):
    if trials < 1 or noise_px < 0 or not np.isfinite(noise_px):
        raise ValueError("trials must be positive; noise must be finite and nonnegative")
    streams = np.random.SeedSequence(seed).spawn(trials + 1)
    heldout_seed = int(streams[0].generate_state(1)[0])
    heldout = make_paired_views(heldout_seed, noise_px=0)["full"]
    records = []
    for index, stream in enumerate(streams[1:]):
        trial_seed = int(stream.generate_state(1)[0])
        paired = make_paired_views(trial_seed, noise_px=noise_px)
        record = {"index": index, "seed": trial_seed}
        for mode, views in paired.items():
            fit = fit_camera(views)
            focal_error = np.abs(np.diag(fit["K"])[:2] - np.diag(TRUE_K)[:2])
            points = np.concatenate([v["clean"] for v in views])
            hull = cv2.convexHull(points.astype(np.float32))
            record[mode] = {
                "train_rms_px": fit["rms_px"],
                "focal_error_px": float(focal_error.mean()),
                "focal_error_percent": float(np.mean(
                    focal_error / np.diag(TRUE_K)[:2]) * 100),
                "heldout_rms_px": heldout_rms(heldout, fit["K"], fit["distortion"]),
                "K": fit["K"].tolist(), "distortion": fit["distortion"].tolist(),
                "coverage_hull_fraction": float(cv2.contourArea(hull) /
                                                np.prod(IMAGE_SIZE)),
                "corner_bounds_px": [points.min(axis=0).tolist(),
                                      points.max(axis=0).tolist()]}
        records.append(record)
    metrics = ("train_rms_px", "focal_error_px", "focal_error_percent",
               "heldout_rms_px", "coverage_hull_fraction")
    summary = {mode: {key: summarize([r[mode][key] for r in records])
                      for key in metrics} for mode in ("center", "full")}
    differences = {key: summarize([r["center"][key] - r["full"][key]
                                   for r in records]) for key in metrics}
    return {"experiment": "ST3", "seed": seed, "n_trials": trials,
            "noise_sigma_px_per_coordinate": noise_px, "views_per_mode": 18,
            "corners_per_view": 54, "square_size_m": 0.03,
            "board_inner_corners": [9, 6], "depth_range_m": [1.15, 1.55],
            "rodrigues_component_ranges_deg": [[-30, 30], [-30, 30], [-15, 15]],
            "full_grid_offsets_px": {"x": [-440, 0, 440], "y": [-225, 0, 225]},
            "center_jitter_range_px_per_axis": [-12, 12],
            "heldout_views": len(heldout),
            "image_size_px": list(IMAGE_SIZE), "true_K": TRUE_K.tolist(),
            "true_distortion": TRUE_D.tolist(), "heldout_seed": heldout_seed,
            "versions": {"numpy": np.__version__, "opencv": cv2.__version__},
            "focal_error_definition": "mean(abs(fx_hat-fx), abs(fy_hat-fy)) in px",
            "rms_definition": "sqrt(mean(du**2+dv**2)) per 2D corner in px",
            "design": "Paired rotations/depth/noise; only lateral translation changes. "
                      "18 diverse 3D poses per mode. Independent noiseless full-FOV "
                      "test set at known simulation poses (no pose refit). Five distortion "
                      "terms estimated; no intrinsic guess or parameter constraints.",
            "limitations": "Synthetic correct camera model, planar boards and iid "
                            "Gaussian corner noise; no blur, missed corners, rolling "
                            "shutter or lens-model mismatch. Finite trials illustrate "
                            "rather than prove central coverage always worsens f. "
                            "Same board distance does not force identical projected "
                            "pixel area under off-axis perspective/distortion.",
            "summary": summary, "paired_center_minus_full": differences,
            "full_has_lower_focal_error_count": sum(
                r["full"]["focal_error_px"] < r["center"]["focal_error_px"]
                for r in records), "trials": records}


def save_plot(report, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(13, 4.2), constrained_layout=True)
    for ax, metric, title, units in zip(
            axes, ("train_rms_px", "focal_error_px", "heldout_rms_px"),
            ("Training reprojection", "Focal length error", "Withheld full-FOV, known pose"),
            ("Corner RMS (px)", "Mean absolute fx/fy error (px)", "Corner RMS (px)")):
        for trial in report["trials"]:
            ax.plot([0, 1], [trial["center"][metric], trial["full"][metric]],
                    color="0.75", linewidth=0.7, zorder=1)
        for x, mode, marker, color in [(0, "center", "o", "#0072B2"),
                                       (1, "full", "^", "#D55E00")]:
            values = [r[mode][metric] for r in report["trials"]]
            ax.scatter([x] * len(values), values, s=24, marker=marker,
                       color=color, label=mode.title(), zorder=2, alpha=0.75)
        ax.set(xticks=[0, 1], xticklabels=["Center", "Full image"],
               ylabel=units, title=title, xlim=(-0.35, 1.35))
        ax.set_ylim(bottom=0)
        ax.grid(axis="y", alpha=0.2)
    axes[2].set_yscale("symlog", linthresh=1)
    axes[2].set_ylabel("Corner RMS (px; symlog above 1 px)")
    axes[0].legend(loc="best", frameon=False)
    fig.suptitle(f"ST3: {report['n_trials']} paired trials; "
                 f"corner noise sigma = {report['noise_sigma_px_per_coordinate']} px/axis\n"
                 "Lines connect matched trials; all trials shown")
    fig.savefig(path, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=30)
    parser.add_argument("--seed", type=int, default=20261207)
    parser.add_argument("--noise-px", type=float, default=0.25)
    parser.add_argument("--out-dir", type=Path, default=Path("results"))
    args = parser.parse_args()
    if args.trials < 1 or args.seed < 0 or args.noise_px < 0 or not np.isfinite(args.noise_px):
        parser.error("trials must be positive, seed nonnegative, noise finite and nonnegative")
    report = run_experiment(args.trials, args.seed, args.noise_px)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    (args.out_dir / "stretch_ST3.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    save_plot(report, args.out_dir / "stretch_ST3.png")
    print(json.dumps(report["summary"], indent=2))


if __name__ == "__main__":
    main()
