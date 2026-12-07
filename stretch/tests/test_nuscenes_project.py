"""Independent analytic geometry checks; no nuScenes data or hidden logs."""
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest


@pytest.fixture
def st1():
    path = Path(__file__).parents[1] / "nuscenes_project.py"
    spec = importlib.util.spec_from_file_location("nuscenes_project", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def pose(x=0, y=0, z=0, yaw=0):
    return {"translation": [x, y, z],
            "rotation": [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]}


def test_translation_compensation_has_known_pixel_shift(st1):
    points = np.array([[0., 0., 10.], [1., 0., 20.]])
    intrinsic = np.array([[100., 0, 50], [0, 100., 50], [0, 0, 1]])
    uv_a, uv_b, valid = st1.project_pair(points, pose(), pose(), pose(),
                                        pose(x=1), intrinsic, 100, 100)
    np.testing.assert_allclose(uv_a, [[50, 50], [55, 50]])
    np.testing.assert_allclose(uv_b, [[40, 50], [50, 50]])
    np.testing.assert_array_equal(valid, [True, True])
    assert np.median(np.linalg.norm(uv_a[valid] - uv_b[valid], axis=1)) == 7.5


def test_full_rotations_extrinsics_and_ego_pose(st1):
    # LiDAR x becomes ego y; global pose rotates it again. Camera pose
    # and extrinsic are inverted, in reverse order.
    result = st1.camera_points(np.array([[1., 0., 10.]]),
                               pose(x=1, yaw=np.pi/2),
                               pose(y=2, yaw=np.pi/2),
                               pose(y=1, yaw=np.pi/2),
                               pose(x=2, yaw=np.pi/2))
    # Intermediate xy: (1,1) -> (-1,2) -> (2,3) -> (1,-2).
    np.testing.assert_allclose(result, [[1., -2., 10.]], atol=1e-12)


def test_identical_times_cancel_any_global_pose(st1):
    points = np.array([[2., 3., 10.], [4., 1., 8.]])
    ego = pose(x=100, y=-200, yaw=1.23)
    expected = st1.camera_points(points, pose(x=1), pose(y=2), None, None)
    actual = st1.camera_points(points, pose(x=1), pose(y=2), ego, ego)
    np.testing.assert_allclose(actual, expected, atol=1e-12)


def test_common_mask_preserves_point_identity(st1):
    intrinsic = np.array([[100., 0, 50], [0, 100., 50], [0, 0, 1]])
    points = np.array([[0., 0., 10.], [-4.5, 0., 10.], [0, 0, -10.],
                       [np.nan, 0, 10.], [4., 0., 10.]])
    _, _, common = st1.project_pair(points, pose(), pose(), pose(),
                                    pose(x=2), intrinsic, 100, 100)
    np.testing.assert_array_equal(common, [True, False, False, False, True])


@pytest.mark.parametrize("prev,next_,expected", [("a", "c", 5), ("", "c", 5), ("a", "", 5)])
def test_speed_uses_seconds_and_handles_endpoints(st1, prev, next_, expected):
    rows = {"a": {"timestamp": 1_000_000, "ego_pose_token": "pa"},
            "b": {"timestamp": 2_000_000, "ego_pose_token": "pb", "prev": prev, "next": next_},
            "c": {"timestamp": 3_000_000, "ego_pose_token": "pc"}}
    poses = {"pa": pose(), "pb": pose(x=3, y=4), "pc": pose(x=6, y=8)}
    assert st1.ego_speed(rows["b"], rows, poses) == expected


def test_quaternion_normalizes_and_rejects_zero(st1):
    np.testing.assert_allclose(st1.rotation([2, 0, 0, 0]), np.eye(3))
    with pytest.raises(ValueError):
        st1.rotation([0, 0, 0, 0])


def test_data_paths_cannot_escape_root(st1, tmp_path):
    with pytest.raises(ValueError, match="outside"):
        st1.data_path(tmp_path, "../secret.bin")
    with pytest.raises(FileNotFoundError, match="Missing nuScenes"):
        st1.data_path(tmp_path, "samples/missing.bin")


def test_selection_is_round_robin_by_scene_name_and_rejects_short_dataset(st1):
    tables = {"scene": {"b": {"name": "b", "first_sample_token": "b0"},
                        "a": {"name": "a", "first_sample_token": "a0"}},
              "sample": {"a0": {"token": "a0", "next": "a1"},
                         "a1": {"token": "a1", "next": ""},
                         "b0": {"token": "b0", "next": ""}}}
    assert [s["token"] for s in st1.select_samples(tables, 3)] == ["a0", "b0", "a1"]
    with pytest.raises(ValueError, match="only 3"):
        st1.select_samples(tables, 4)


def test_official_table_format_to_generated_artifacts(st1, tmp_path):
    """A tiny synthetic dataset tests IO only; never used as submitted ST1 evidence."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    data = tmp_path / "data"
    metadata = data / "v1.0-mini"
    metadata.mkdir(parents=True)
    intrinsic = [[100., 0, 50], [0, 100., 50], [0, 0, 1]]
    rows = {
        "scene": [{"token": "scene", "name": "synthetic-io-test", "first_sample_token": "sample"}],
        "sample": [{"token": "sample", "scene_token": "scene", "next": ""}],
        "sensor": [{"token": "ls", "channel": "LIDAR_TOP"}, {"token": "cs", "channel": "CAM_FRONT"}],
        "calibrated_sensor": [dict(pose(), token="lc", sensor_token="ls"),
                              dict(pose(), token="cc", sensor_token="cs", camera_intrinsic=intrinsic)],
        "ego_pose": [dict(pose(), token="lp"), dict(pose(x=1), token="cp"), dict(pose(x=5), token="np")],
        "sample_data": [{"token": "lidar", "timestamp": 1_000_000, "is_key_frame": True,
                         "sample_token": "sample", "calibrated_sensor_token": "lc",
                         "ego_pose_token": "lp", "filename": "lidar.bin", "prev": "", "next": "next"},
                        {"token": "camera", "timestamp": 1_100_000, "is_key_frame": True,
                         "sample_token": "sample", "calibrated_sensor_token": "cc",
                         "ego_pose_token": "cp", "filename": "camera.png", "width": 100, "height": 100},
                        {"token": "next", "timestamp": 2_000_000, "is_key_frame": False,
                         "ego_pose_token": "np"}]}
    for name, table in rows.items():
        (metadata / f"{name}.json").write_text(json.dumps(table), encoding="utf-8")
    np.array([[0, 0, 10, 1, 0]], dtype="<f4").tofile(data / "lidar.bin")
    plt.imsave(data / "camera.png", np.zeros((100, 100, 3)))
    output = tmp_path / "output"
    result = st1.run(data, samples=1, out_dir=output)
    assert result["sample_count"] == 1
    record = result["samples"][0]
    assert record["common_visible_points"] == 1
    assert record["median_displacement_px"] == 10
    assert record["camera_minus_lidar_ms"] == 100
    assert record["ego_speed_m_s"] == 5
    assert json.loads((output / "stretch_ST1.json").read_text()) == result
    assert all((output / name).stat().st_size > 1000 for name in result["figures"])
