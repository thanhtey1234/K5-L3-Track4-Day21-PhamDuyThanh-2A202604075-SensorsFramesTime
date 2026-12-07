"""ST3 tests use only synthetic points, never lab fixtures or generated logs."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "calib_coverage.py"


def load_simulation():
    spec = importlib.util.spec_from_file_location("calib_coverage", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
    except SystemExit:
        pytest.fail("ST3 simulation is still the unimplemented scaffold")
    return module


def test_noiseless_chessboard_calibration_recovers_intrinsics():
    sim = load_simulation()
    views = sim.make_paired_views(seed=123, noise_px=0.0)
    for mode in ("center", "full"):
        fit = sim.fit_camera(views[mode])
        np.testing.assert_allclose(fit["K"], sim.TRUE_K, atol=0.05)
        assert fit["rms_px"] < 0.0001


def test_coverage_comparison_preserves_pose_depth_size_and_pixel_noise():
    sim = load_simulation()
    views = sim.make_paired_views(seed=234, noise_px=0.25)
    center, full = views["center"], views["full"]
    assert len(center) == len(full) >= 12
    for a, b in zip(center, full):
        np.testing.assert_array_equal(a["rvec"], b["rvec"])
        assert a["tvec"][2] == b["tvec"][2]
        np.testing.assert_allclose(a["image"] - a["clean"],
                                   b["image"] - b["clean"], atol=0.00013)
        for view in (a, b):
            assert np.all(view["clean"] > [0, 0])
            assert np.all(view["clean"] < sim.IMAGE_SIZE)
    c = np.concatenate([v["clean"] for v in center])
    f = np.concatenate([v["clean"] for v in full])
    assert np.ptp(c[:, 0]) < 0.4 * sim.IMAGE_SIZE[0]
    assert np.ptp(c[:, 1]) < 0.4 * sim.IMAGE_SIZE[1]
    assert np.ptp(f[:, 0]) > 0.7 * sim.IMAGE_SIZE[0]
    assert np.ptp(f[:, 1]) > 0.7 * sim.IMAGE_SIZE[1]


def test_heldout_metric_detects_distortion_error():
    sim = load_simulation()
    heldout = sim.make_paired_views(seed=345, noise_px=0)["full"]
    assert sim.heldout_rms(heldout, sim.TRUE_K, sim.TRUE_D) < 0.0001
    wrong_d = sim.TRUE_D.copy()
    wrong_d[0] += 0.1
    assert sim.heldout_rms(heldout, sim.TRUE_K, wrong_d) > 0.1


def test_heldout_uses_known_pose_so_inverse_distortion_cannot_diverge():
    sim = load_simulation()
    heldout = sim.make_paired_views(seed=345, noise_px=0)["full"]
    shifted_k = sim.TRUE_K.copy()
    shifted_k[0, 2] += 10.0
    # A 10 px principal-point shift moves every prediction 10 px horizontally.
    assert sim.heldout_rms(heldout, shifted_k, sim.TRUE_D) == pytest.approx(10.0, abs=0.0001)


def test_cli_emits_every_trial_and_aggregates_actual_values(tmp_path):
    result = subprocess.run([sys.executable, str(SCRIPT), "--trials", "2",
                             "--seed", "456", "--out-dir", str(tmp_path)],
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stderr or result.stdout
    report = json.loads((tmp_path / "stretch_ST3.json").read_text())
    assert len(report["trials"]) == 2
    for mode in ("center", "full"):
        values = [t[mode]["focal_error_px"] for t in report["trials"]]
        assert np.mean(values) == pytest.approx(
            report["summary"][mode]["focal_error_px"]["mean"])
        assert all(t[mode]["train_rms_px"] < 1 for t in report["trials"])
    assert (tmp_path / "stretch_ST3.png").stat().st_size > 10000
