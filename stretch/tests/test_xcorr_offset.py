"""Synthetic geometry and clock tests; no fixture or camera data."""
import numpy as np
import pytest

from stretch import xcorr_offset as xcorr


def synthetic_wall(delay, constant=False):
    t = np.arange(0, 8.001, .005)
    yaw = .6*t if constant else .8*np.sin(1.7*t) + .3*np.sin(3.1*t)
    stamps = np.arange(.3, 7.7, .1)
    points, ids = [], []
    # Angular motion and translation during each scan must not bias its reference.
    for i, stamp in enumerate(stamps):
        rel = np.linspace(.015, .085, 160)
        physical = stamp + rel
        angle = np.interp(physical, t, yaw)
        world = np.column_stack([np.linspace(-12, 12, len(rel)), np.full(len(rel), 8.)])
        world[:, 1] -= .2*physical
        c, s = np.cos(angle), np.sin(angle)
        xy = np.column_stack([c*world[:, 0]+s*world[:, 1], -s*world[:, 0]+c*world[:, 1]])
        points.append(np.column_stack([xy, np.zeros(len(rel)), rel]))
        ids.extend([i]*len(rel))
    p = np.concatenate(points)
    lidar = dict(points=p, label=np.zeros(len(p), int), scan_id=np.array(ids), scan_stamp=stamps+delay)
    return lidar, dict(t=t, yaw=yaw)


@pytest.mark.parametrize('delay', [.137, -.083])
def test_recovers_signed_clock_offset_from_rotating_wall(delay):
    lidar, odom = synthetic_wall(delay)
    series = xcorr.wall_yaw_series(lidar)
    fit = xcorr.correlate_offset(series, odom, np.arange(-.25, .251, .001))
    assert fit['observable']
    assert abs(fit['tau_s']-delay) < .006


@pytest.mark.parametrize('rate', [0., .6])
def test_constant_angular_rate_has_no_identifiable_lag(rate):
    lidar, odom = synthetic_wall(.137, constant=True)
    odom['yaw'] *= rate/.6
    # Direct line orientation series avoids finite geometry residuals here.
    stamps = lidar['scan_stamp']+.05
    series = dict(t=stamps, angle=-rate*(stamps-.137))
    fit = xcorr.correlate_offset(series, odom, np.arange(-.25, .251, .001))
    assert not fit['observable']
    assert fit['tau_s'] is None
