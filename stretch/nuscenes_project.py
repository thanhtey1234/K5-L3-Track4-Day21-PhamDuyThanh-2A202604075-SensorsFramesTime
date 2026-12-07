"""Stretch ST1: chiếu LiDAR nuScenes-mini lên CAM_FRONT, có và không có bù ego-motion. Xem docs/STRETCH.md."""

import argparse
import json
from pathlib import Path

import numpy as np


def rotation(quaternion):
    """Active rotation from nuScenes' wxyz quaternion."""
    q = np.asarray(quaternion, dtype=float)
    norm = np.linalg.norm(q)
    if q.shape != (4,) or not np.isfinite(norm) or norm == 0:
        raise ValueError("Expected a finite nonzero wxyz quaternion")
    w, x, y, z = q / norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def camera_points(points, lidar_calibration, camera_calibration,
                  lidar_pose, camera_pose):
    """Row-vector points: LiDAR -> ego(lidar) -> global -> ego(camera) -> camera.

    With both poses None the two ego frames are identified (naive baseline).
    """
    points = np.asarray(points, dtype=float)
    points = points @ rotation(lidar_calibration["rotation"]).T
    points = points + lidar_calibration["translation"]
    if lidar_pose is not None and camera_pose is not None:
        points = points @ rotation(lidar_pose["rotation"]).T + lidar_pose["translation"]
        points = (points - camera_pose["translation"]) @ rotation(camera_pose["rotation"])
    return (points - camera_calibration["translation"]) @ rotation(camera_calibration["rotation"])


def project_pair(points, lidar_calibration, camera_calibration, lidar_pose,
                 camera_pose, intrinsic, width, height):
    """Return two Nx2 projections and a joint visibility mask, without reordering."""
    projections, masks = [], []
    for lp, cp in [(None, None), (lidar_pose, camera_pose)]:
        xyz = camera_points(points, lidar_calibration, camera_calibration, lp, cp)
        pixels = xyz @ np.asarray(intrinsic, dtype=float).T
        with np.errstate(divide="ignore", invalid="ignore"):
            uv = pixels[:, :2] / pixels[:, 2, None]
        # Match the devkit's 1 m depth threshold and one-pixel image margin.
        valid = (np.isfinite(uv).all(axis=1) & (xyz[:, 2] > 1.)
                 & (uv[:, 0] > 1) & (uv[:, 0] < width-1)
                 & (uv[:, 1] > 1) & (uv[:, 1] < height-1))
        projections.append(uv)
        masks.append(valid)
    return projections[0], projections[1], masks[0] & masks[1]


def ego_speed(lidar, sample_data, poses):
    """3D ego speed (m/s), central difference or one-sided at a scene endpoint."""
    before = sample_data[lidar["prev"]] if lidar.get("prev") else lidar
    after = sample_data[lidar["next"]] if lidar.get("next") else lidar
    seconds = (after["timestamp"] - before["timestamp"]) * 1e-6
    if seconds <= 0:
        raise ValueError("Cannot estimate speed without distinct neighboring LiDAR times")
    start = np.array(poses[before["ego_pose_token"]]["translation"])
    stop = np.array(poses[after["ego_pose_token"]]["translation"])
    return float(np.linalg.norm(stop - start) / seconds)


def data_path(root, relative):
    root = Path(root).resolve()
    path = (root / relative).resolve()
    if not path.is_relative_to(root):
        raise ValueError(f"nuScenes path is outside dataroot: {relative}")
    if not path.is_file():
        raise FileNotFoundError(f"Missing nuScenes file: {path}; extract v1.0-mini under --dataroot")
    return path


def load_tables(dataroot, version):
    """Read official JSON tables directly; no devkit monkeypatch or core dependency changes."""
    tables = {}
    for name in ["scene", "sample", "sample_data", "ego_pose", "calibrated_sensor", "sensor"]:
        path = data_path(dataroot, f"{version}/{name}.json")
        tables[name] = {row["token"]: row for row in json.loads(path.read_text(encoding="utf-8"))}
    return tables


def select_samples(tables, count):
    """Round-robin scenes sorted by name: first sample per scene, then next, etc."""
    if count < 1:
        raise ValueError("--samples must be positive")
    pending = [scene["first_sample_token"] for scene in
               sorted(tables["scene"].values(), key=lambda scene: scene["name"])]
    selected = []
    while pending and len(selected) < count:
        following = []
        for token in pending:
            sample = tables["sample"][token]
            selected.append(sample)
            if len(selected) == count:
                return selected
            if sample["next"]:
                following.append(sample["next"])
        pending = following
    raise ValueError(f"Requested {count} samples but dataset contains only {len(selected)}")


def run(dataroot, version="v1.0-mini", samples=10, out_dir="results"):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    tables = load_tables(dataroot, version)
    selected = select_samples(tables, samples)
    channels = {}
    for row in tables["sample_data"].values():
        if row["is_key_frame"]:
            calibration = tables["calibrated_sensor"][row["calibrated_sensor_token"]]
            channel = tables["sensor"][calibration["sensor_token"]]["channel"]
            channels[(row["sample_token"], channel)] = row
    records, overlays = [], []
    for sample in selected:
        lidar = channels[(sample["token"], "LIDAR_TOP")]
        camera = channels[(sample["token"], "CAM_FRONT")]
        raw = np.fromfile(data_path(dataroot, lidar["filename"]), dtype="<f4")
        if raw.size % 5 or not raw.size:
            raise ValueError(f"Invalid nuScenes five-float LiDAR records: {lidar['filename']}")
        points = raw.reshape(-1, 5)[:, :3]
        image_path = data_path(dataroot, camera["filename"])
        lc = tables["calibrated_sensor"][lidar["calibrated_sensor_token"]]
        cc = tables["calibrated_sensor"][camera["calibrated_sensor_token"]]
        uv_a, uv_b, common = project_pair(
            points, lc, cc, tables["ego_pose"][lidar["ego_pose_token"]],
            tables["ego_pose"][camera["ego_pose_token"]],
            cc["camera_intrinsic"], camera["width"], camera["height"])
        if not common.any():
            raise ValueError(f"No jointly visible LiDAR points for sample {sample['token']}")
        displacement = np.linalg.norm(uv_a[common] - uv_b[common], axis=1)
        scene = tables["scene"][sample["scene_token"]]
        records.append({"sample_token": sample["token"], "scene": scene["name"],
                        "lidar_token": lidar["token"], "camera_token": camera["token"],
                        "lidar_file": lidar["filename"], "camera_file": camera["filename"],
                        "lidar_timestamp_us": lidar["timestamp"], "camera_timestamp_us": camera["timestamp"],
                        "camera_minus_lidar_ms": (camera["timestamp"]-lidar["timestamp"])*1e-3,
                        "ego_speed_m_s": ego_speed(lidar, tables["sample_data"], tables["ego_pose"]),
                        "total_lidar_points": len(points), "common_visible_points": int(common.sum()),
                        "median_displacement_px": float(np.median(displacement))})
        overlays.append((image_path, uv_a[common], uv_b[common]))

    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(8, 5), constrained_layout=True)
    scatter = ax.scatter([r["ego_speed_m_s"] for r in records],
                         [r["median_displacement_px"] for r in records],
                         c=[r["camera_minus_lidar_ms"] for r in records], cmap="viridis", s=55)
    stationary_label = 0
    for r in records:
        offset = (5, 5)
        if r["ego_speed_m_s"] < .2:
            offset = (8, 12 + 14 * stationary_label)
            stationary_label += 1
        ax.annotate(r["scene"], (r["ego_speed_m_s"], r["median_displacement_px"]),
                    xytext=offset, textcoords="offset points", fontsize=7)
    ax.margins(x=.12, y=.12)
    ax.set(xlabel="Ego speed at LiDAR time (m/s)", ylabel="Median displacement (pixels)",
           title="nuScenes-mini: same points, two ego-pose assumptions")
    ax.grid(alpha=.25)
    fig.colorbar(scatter, ax=ax, label="Camera minus LiDAR time (ms)")
    fig.savefig(out_dir / "stretch_ST1_speed.png", dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots((samples+1)//2, 2, figsize=(14, 3.5*((samples+1)//2)),
                              squeeze=False, constrained_layout=True)
    for ax, record, (image_path, uv_a, uv_b) in zip(axes.flat, records, overlays):
        ax.imshow(plt.imread(image_path))
        # Limit drawn points only; all common points contribute to the metric.
        stride = max(1, len(uv_a)//1000)
        ax.scatter(*uv_a[::stride].T, s=3, marker="x", linewidths=.4,
                   c="#ffb000", label="LiDAR ego pose only")
        ax.scatter(*uv_b[::stride].T, s=2, marker=".",
                   c="#00d9ff", label="Camera-time ego pose")
        ax.set_title(f"{record['scene']} | {record['ego_speed_m_s']:.2f} m/s | "
                     f"median {record['median_displacement_px']:.2f} px", fontsize=9)
        ax.axis("off")
    for ax in list(axes.flat)[samples:]:
        ax.axis("off")
    axes.flat[0].legend(loc="upper right", markerscale=3, fontsize=7)
    fig.savefig(out_dir / "stretch_ST1_projections.png", dpi=140)
    plt.close(fig)
    result = {"dataset": "nuScenes", "version": version, "sample_count": samples,
              "selection": "Round-robin scenes sorted by name, first keyframe per scene before subsequent keyframes",
              "baseline": "LiDAR extrinsics -> ego(lidar) treated as ego(camera) -> inverse camera extrinsics",
              "compensated": "LiDAR extrinsics -> ego(lidar) -> global -> inverse ego(camera) -> inverse camera extrinsics",
              "visibility": "Same point indices in both projections; camera depth > 1 m and 1 pixel image margin",
              "speed_method": "Norm of 3D ego translation finite difference over neighboring LiDAR sample_data timestamps; one-sided at endpoints",
              "limitations": "Ego motion only; no per-point scan deskew, dynamic-object compensation or occlusion test. Displacement compares assumptions, not ground-truth reprojection error.",
              "median_of_sample_medians_px": float(np.median([r["median_displacement_px"] for r in records])),
              "samples": records,
              "figures": ["stretch_ST1_speed.png", "stretch_ST1_projections.png"]}
    (out_dir / "stretch_ST1.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataroot", type=Path, required=True)
    parser.add_argument("--version", default="v1.0-mini", choices=["v1.0-mini"])
    parser.add_argument("--samples", type=int, default=10)
    parser.add_argument("--out-dir", type=Path, default=Path("results"))
    args = parser.parse_args()
    try:
        result = run(args.dataroot, args.version, args.samples, args.out_dir)
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f"ST1: {exc}\n")
    print(json.dumps({"sample_count": result["sample_count"],
                      "median_of_sample_medians_px": result["median_of_sample_medians_px"]}, indent=2))
