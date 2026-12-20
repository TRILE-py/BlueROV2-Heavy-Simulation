#!/usr/bin/env python3
"""Generate comparison plots and numerical summaries from dvl_check.py CSVs."""

import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def metrics(error):
    norm = np.linalg.norm(error, axis=1)
    norm = norm[np.isfinite(norm)]
    return (np.sqrt(np.mean(norm ** 2)), np.max(norm)) if norm.size else (np.nan, np.nan)


def read(path):
    table = np.genfromtxt(path, delimiter=',', names=True, dtype=None, encoding='utf-8')
    return {name: np.atleast_1d(table[name]) for name in table.dtype.names}


def unique(table, name):
    _, indexes = np.unique(table[name], return_index=True)
    return {key: values[indexes] for key, values in table.items()}


def write(path, columns):
    with path.open('w', newline='') as output:
        writer = csv.writer(output)
        writer.writerow(columns)
        writer.writerows(zip(*columns.values()))


def main(path):
    truth = unique(read(path / 'gazebo.csv'), 'sim_s')
    dvl = read(path / 'dvl.csv')
    ekf = unique(read(path / 'ekf.csv'), 'boot_s')
    cam = read(path / 'camera.csv')
    ts = truth['sim_s']
    pos = np.column_stack([truth[name] for name in ('east', 'north', 'up')])
    vel = np.gradient(pos, ts, axis=0)
    rot = Rotation.from_quat(np.column_stack([truth[key] for key in ('qx', 'qy', 'qz', 'qw')]))
    orientations = Slerp(ts, rot)

    def interp(target, data):
        return np.column_stack([np.interp(target, ts, column) for column in data.T])

    def ned(vector):
        return vector[:, [1, 0, 2]] * [1, 1, -1]

    # Reference at the DVL phase centre. The two side samples account for
    # lever-arm motion without relying on the Gazebo odometry twist convention.
    t = np.clip(dvl['sim_s'], ts[0] + .025, ts[-1] - .025)
    lever = [0, 0, -.16]
    before = orientations(t - .02).apply(lever)
    after = orientations(t + .02).apply(lever)
    sensor_truth = orientations(t).inv().apply(interp(t, vel) + (after - before) / .04)
    dvl_v = np.column_stack([ dvl[key] for key in ('vx_flu', 'vy_flu', 'vz_flu')])
    dvl_err = dvl_v - sensor_truth
    for name, column in zip(('vx', 'vy', 'vz'), sensor_truth.T):
        dvl['true_' + name + '_flu'] = column

    # Remove the median transport offset between SITL's boot clock and sim time.
    offset = np.median(ekf['receipt_sim_s'] - ekf['boot_s'])
    ekf['sim_s'] = ekf['boot_s'] + offset
    ev = np.column_stack([ ekf[key] for key in ('vn', 've', 'vd')])
    ep = np.column_stack([ ekf[key] for key in ('north', 'east', 'down')])
    tv = ned(interp(ekf['sim_s'], vel))
    tp = ned(interp(ekf['sim_s'], pos))
    baseline = ekf['phase'] == 'stationary'
    if not baseline.any():
        baseline = np.ones(len(ekf['phase']), dtype=bool)
    # Align initial origins using one translation. No heading fit or per-phase alignment.
    p_offset = np.median((ep - tp)[np.flatnonzero(baseline)[:20]], axis=0)
    tp += p_offset
    for name, observed, expected in [('velocity', ev, tv), ('position', ep, tp)]:
        for axis, a, b in zip('ned', observed.T, expected.T):
            ekf[name + '_true_' + axis] = b
            ekf[name + '_error_' + axis] = a - b

    summary = []
    for phase in dict.fromkeys(dvl['phase']):
        d = dvl['phase'] == phase
        e = ekf['phase'] == phase
        c = cam['wall_s'][cam['phase'] == phase]
        sim_elapsed = np.ptp(dvl['sim_s'][d]) if d.sum() > 1 else np.nan
        wall_elapsed = np.ptp(dvl['wall_s'][d]) if d.sum() > 1 else np.nan
        v_rmse, v_max = metrics(dvl_err[d])
        ekf_rmse, ekf_max = metrics((ev - tv)[e])
        p_rmse, p_max = metrics((ep - tp)[e])
        p_error = (ep - tp)[e]
        drift = np.linalg.norm(p_error[-1, :2] - p_error[0, :2]) if len(p_error) > 1 else np.nan
        summary.append(dict(phase=phase, valid_rate=np.isfinite(dvl_v[d]).all(axis=1).mean(),
                            samples=d.sum(), dvl_hz=(d.sum() - 1) / sim_elapsed,
                            latency_median_ms=1000 * np.median(dvl['receipt_sim_s'][d] - dvl['sim_s'][d]),
                            rtf=sim_elapsed / wall_elapsed, camera_ros_fps=(len(c) - 1) / np.ptp(c)
                            if len(c) > 1 else np.nan, dvl_rmse_mps=v_rmse, dvl_max_mps=v_max,
                            ekf_rmse_mps=ekf_rmse, ekf_max_mps=ekf_max, position_rmse_m=p_rmse,
                            position_max_m=p_max, horizontal_drift_m=drift))
    write(path / 'dvl-aligned.csv', dvl)
    write(path / 'ekf-aligned.csv', ekf)
    write(path / 'metrics.csv', {key: [row[key] for row in summary] for key in summary[0]})

    with PdfPages(path / 'dvl-ekf3.pdf') as pdf:
        start = min(dvl['sim_s'].min(), ekf['sim_s'].min())
        for title, data, observed, expected, labels, unit in [
            ('DVL velocity at sensor, FLU', dvl, dvl_v, sensor_truth, ('F', 'L', 'U'), 'm/s'),
            ('EKF3 velocity, NED', ekf, ev, tv, ('N', 'E', 'D'), 'm/s'),
            ('EKF3 position, NED with initial origin aligned', ekf, ep, tp, ('N', 'E', 'D'), 'm'),
        ]:
            fig, plots = plt.subplots(3, sharex=True, figsize=(11.7, 8.3))
            fig.suptitle(title)
            for i, ax in enumerate(plots):
                ax.plot(data['sim_s'] - start, expected[:, i], label='Gazebo reference', color='0.35')
                ax.plot(data['sim_s'] - start, observed[:, i], label='DVL / EKF3', color='#007d9c')
                lost = dvl['sim_s'][dvl['phase'] == 'bottom_lock_lost']
                if len(lost):
                    ax.axvspan(lost.min() - start, lost.max() - start,
                               color='#ea936b', alpha=.25, label='Bottom Lock test')
                ax.set_ylabel(f'{labels[i]} ({unit})')
                ax.grid(alpha=.2)
            plots[0].legend(loc='upper right')
            plots[-1].set_xlabel('Elapsed simulation time (s)')
            fig.tight_layout()
            pdf.savefig(fig)
            plt.close(fig)


if __name__ == '__main__':
    main(Path(sys.argv[1]))
