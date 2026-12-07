"""ST2: camera-free LiDAR/odometry clock alignment.

Positive tau means LiDAR stamps are late: physical time = stamp + t_rel - tau.
Only load_log is shared with the core lab; no camera observations or CP5 outputs
enter this estimate. Run: python stretch/xcorr_offset.py --log data/my_log
"""
from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lib.io import load_log, write_json


def wall_yaw_series(lidar):
    """Fit a moving 2D wall normal at mean point time in each scan.

    n(alpha + omega*dt).p = distance models rotation within a scan.
    All three parameters come from LiDAR alone. Normal translation is neglected:
    jointly fitting it is nearly degenerate with angle for a scanning wall.
    Doubling angles before unwrapping removes PCA's arbitrary normal sign.
    """
    times, angles, residuals, references = [], [], [], []
    p = lidar['points']
    for scan in np.unique(lidar['scan_id']):
        q = p[(lidar['scan_id'] == scan) & (lidar['label'] == 0)]
        if len(q) < 20:
            continue
        xy = q[:, :2]
        ref = np.mean(q[:, 3])
        dt = q[:, 3]-ref
        centered = xy-xy.mean(axis=0)
        _, vectors = np.linalg.eigh(centered.T @ centered)
        normal = vectors[:, 0]
        params = np.array([np.arctan2(normal[1], normal[0]), 0., np.mean(xy @ normal)])
        for _ in range(25):
            a = params[0]+params[1]*dt
            n = np.column_stack([np.cos(a), np.sin(a)])
            tangent = np.column_stack([-np.sin(a), np.cos(a)])
            r = np.sum(n*xy, axis=1)-params[2]
            da = np.sum(tangent*xy, axis=1)
            jac = np.column_stack([da, da*dt, -np.ones(len(q))])
            step = np.linalg.lstsq(jac, -r, rcond=None)[0]
            # Limit iterations to the nearby physical solution of this line fit.
            if abs(step[0]) > .2 or abs(step[1]) > 5:
                step *= min(.2/max(abs(step[0]), 1e-12), 5/max(abs(step[1]), 1e-12))
            params += step
            if np.linalg.norm(step) < 1e-9:
                break
        times.append(lidar['scan_stamp'][scan]+ref)
        angles.append(params[0])
        references.append(ref)
        residuals.append(float(np.sqrt(np.mean(r*r))))
    return dict(t=np.asarray(times), angle=np.unwrap(2*np.asarray(angles))/2,
                scan_fit_rms_m=np.asarray(residuals), t_rel_reference_s=np.asarray(references))


def correlate_offset(series, odom, grid_s, window=None):
    """Pearson correlation of consecutive wall rates and interval odom rates.

    Interpolating yaw at both ends uses the same temporal averaging kernel on
    both sensors; differentiating noisy odometry at a single instant would not.
    The overlap is fixed across the entire lag grid to avoid edge-selection bias.
    """
    grid_s = np.asarray(grid_s)
    ts = np.asarray(series['t'])
    angle = np.unwrap(2*np.asarray(series['angle']))/2
    left, right = ts[:-1], ts[1:]
    dt = right-left
    rate = -np.diff(angle)/dt
    valid = (left-grid_s.max() >= odom['t'][0]) & (right-grid_s.min() <= odom['t'][-1])
    if window is not None:
        # Keep both sensors inside this window at every tested lag.
        valid &= (left-grid_s.max() >= window[0]) & (right-grid_s.min() <= window[1])
    left, right, dt, rate = left[valid], right[valid], dt[valid], rate[valid]
    yaw = np.unwrap(odom['yaw'])
    predicted = np.asarray([(np.interp(right-g, odom['t'], yaw)-np.interp(left-g, odom['t'], yaw))/dt for g in grid_s])
    centered = rate-rate.mean() if len(rate) else rate
    std_odom = np.std(predicted, axis=1) if len(rate) else np.zeros(len(grid_s))
    observable = len(rate) >= 5 and np.std(rate) > .01 and np.max(std_odom) > .01
    corr = np.zeros(len(grid_s))
    if observable:
        p = predicted-predicted.mean(axis=1, keepdims=True)
        corr = (p @ centered)/np.maximum(np.linalg.norm(p, axis=1)*np.linalg.norm(centered), 1e-15)
    rms = np.sqrt(np.mean((predicted-rate)**2, axis=1)) if len(rate) else np.full(len(grid_s), np.nan)
    best = int(np.argmax(corr))
    return dict(tau_s=float(grid_s[best]) if observable else None, observable=bool(observable),
                n_intervals=len(rate), lidar_rate_std_rad_s=float(np.std(rate)) if len(rate) else None,
                odom_rate_std_max_rad_s=float(np.max(std_odom)), grid_ms=grid_s*1000,
                correlation=corr, rmse_rad_s=rms, time_s=(left+right)/2,
                lidar_rate_rad_s=rate, odom_rate_at_best_rad_s=predicted[best],
                best_correlation=float(corr[best]) if observable else None,
                best_rmse_rad_s=float(rms[best]) if observable else None,
                optimum_at_grid_edge=bool(observable and best in (0, len(grid_s)-1)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--log', default='data/my_log')
    parser.add_argument('--out-dir', default='results')
    args = parser.parse_args()
    log = load_log(args.log)
    series = wall_yaw_series(log.lidar)
    grid = np.arange(-.3, .3001, .001)
    full = correlate_offset(series, log.odom, grid)
    windows = {name: correlate_offset(series, log.odom, grid, log.segment(name)) for name in ('S0', 'S1', 'S2', 'S3')}
    # The entry into S3 is a rate transition: retain it in the main estimate.
    s3_start, s3_end = log.segment('S3')
    transition = correlate_offset(series, log.odom, grid, (s3_start-1., s3_end))
    result = dict(method='LiDAR moving wall normals / interval-averaged odometry yaw-rate cross-correlation',
                  log=str(log.path), mshv=log.meta['mshv'], tau_ms=None if full['tau_s'] is None else 1000*full['tau_s'],
                  sign_convention='physical_time = scan_stamp + t_rel - tau',
                  camera_used=False, cp5_result_used=False, scan_series=series,
                  observability_rule='At least 5 intervals and both rate-series standard deviations above 0.01 rad/s; heuristic noise floor, not statistical confidence.',
                  full_log=full, s3_with_entry_transition=transition, windows=windows,
                  limitations=['Constant yaw-rate, including stationary motion, does not identify lag.',
                               'Scan fitting assumes constant angular velocity inside each scan and neglects wall-normal translation; transitions violate this.',
                               'A 1 ms grid is search spacing, not a confidence interval; only a few turning transitions constrain this log.'])
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    write_json(out/'stretch_ST2.json', result)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3, 1, figsize=(10, 10), constrained_layout=True)
    axes[0].plot(full['time_s'], full['lidar_rate_rad_s'], label='LiDAR consecutive wall angles')
    axes[0].plot(full['time_s'], full['odom_rate_at_best_rad_s'], '--', label='Odometry, shifted by estimated tau')
    tau_label = 'unobservable' if result['tau_ms'] is None else f"{result['tau_ms']:.1f} ms"
    axes[0].set(xlabel='LiDAR reference timestamp (s)', ylabel='Yaw rate (rad/s)', title=f'Camera-free estimate: tau = {tau_label}')
    axes[0].legend()
    axes[1].plot(full['grid_ms'], full['correlation'], label='Whole log, including turn entry')
    axes[1].plot(transition['grid_ms'], transition['correlation'], '--', label='S3 plus 1 s before entry')
    axes[1].set(xlabel='Timestamp offset tau (ms)', ylabel='Pearson correlation')
    axes[1].legend()
    for (name, fit), style in zip(windows.items(), ('-', '--', '-.', ':')):
        axes[2].plot(fit['grid_ms'], fit['rmse_rad_s'], style, label=f"{name}: {'varying rate' if fit['observable'] else 'unobservable'}")
    axes[2].set(xlabel='Timestamp offset tau (ms)', ylabel='Yaw-rate mismatch RMS (rad/s)', title='Interior windows: constant rotation alone cannot identify lag')
    axes[2].legend()
    for ax in axes:
        ax.grid(alpha=.25)
    fig.savefig(out/'stretch_ST2_xcorr.png', dpi=160)
    plt.close(fig)
    print(f"ST2 tau = {tau_label}; correlation = {full['best_correlation']}")


if __name__ == '__main__':
    main()
