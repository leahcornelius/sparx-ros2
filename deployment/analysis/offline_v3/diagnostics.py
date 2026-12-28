"""Model sensitivity, timing, repeat-window and loss diagnostics. No ROS graph."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

from fusion import estimate

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gemini_yaw_ekf import run_filter


def gains(sd, scale):
    """Exact scalar covariance updates for 200 Hz rate, 10 Hz yaw, no jitter."""
    v = np.deg2rad(sd)**2
    rate_v = .005**2 * scale
    dt = .005
    q = np.deg2rad(90)**2
    p, c, r = v/2, 0., np.deg2rad(10)**2  # first yaw update at t0
    a = []
    for _ in range(2000):
        for _ in range(20):
            p, c, r = p+2*dt*c+dt*dt*r+q*dt**3/3, c+dt*r+q*dt*dt/2, r+q*dt
            k, g = c/(r+rate_v), r/(r+rate_v)
            p, c, r = p-k*c, c-g*c, r-g*r
        h = p/(p+v)
        p, c, r = p-h*p, c-h*c, r-c*c/(p+v)
        a.append(h)
    return dict(gyro_gain=g, yaw_gain=h, yaw_gain_38s=a[379],
                approx_memory_s=-.1/np.log(1-h), q_rate_over_R=q*dt/rate_v)


def timings(t, y, u, rate):
    """Compare RF2O increments to integrated gyro over shifted scan intervals."""
    integ = np.r_[0., np.cumsum(np.diff(u)*(rate[1:]+rate[:-1])/2)]
    d = np.diff(y)
    sel = (np.abs(np.diff(np.interp(t, u, integ))/np.diff(t)) > np.deg2rad(5))
    sel &= (t[1:] < u[-1]-.15) & (t[:-1] > .15)
    def score(offset):
        err = (np.diff(np.interp(t+offset, u, integ))-d)[sel]
        return float(np.sqrt(np.mean(np.degrees(err)**2)))
    scores = [(score(ms/1000), ms) for ms in range(-150, 151)]
    best, offset = min(scores)
    return {"motion_intervals": int(sel.sum()), "gyro_query_offset_ms": offset,
            "rms_deg_per_interval_zero": score(0), "rms_deg_per_interval_best": best}


def crossing(t, h, start, stop, target, direction):
    a = direction*(np.degrees(h)-target)
    i = np.flatnonzero((t[:-1] >= start) & (t[1:] <= stop) & (a[:-1] < 0) & (a[1:] >= 0))[0]
    return t[i] - a[i]*(t[i+1]-t[i])/(a[i+1]-a[i])


def measured(folder):
    a = np.load(folder/"inputs.npz")
    t, p, u, g, accel = [a[k] for k in ("t","pose","u","gyro","accel")]
    h = {f.stem: np.loadtxt(f, skiprows=1, delimiter=",")[:, 3] for f in folder.glob("*.csv")}
    z = g[:, 2] - g[u <= 5, 2].mean()
    out = dict(timing=timings(t, p[:, 2], u, z))
    if folder.parent.name == "135332":
        windows = [(16,33,-45,-1),(39,53,-45,1),(60,76,45,1),(83,96,45,-1)]
        times = {k: np.array([crossing(t, v, *w) for w in windows]) for k, v in h.items()}
        out["crossings_ms_vs_rf2o"] = {k: ((v-times["rf2o"])*1000).tolist() for k,v in times.items()}
        out["injected_loss"] = loss(t, p, u, g, accel, h)
    return out


def loss(t, pose, u, gyro, accel, h):
    """Delete updates to fusion, keeping recorded RF2O unaffected upstream."""
    results = {}
    for name in ["imu", "rf2o", "both"]:
        ok_i = ((u < 65) | (u >= 70)) if name != "rf2o" else np.ones(len(u), bool)
        ok_r = ((t < 65) | (t >= 70)) if name != "imu" else np.ones(len(t), bool)
        v, s = u[ok_i], t[ok_r]
        g, a, p = gyro[ok_i], accel[ok_i], pose[ok_r]
        try:
            paths, cal = estimate(v, g, a, s, p)
        except ValueError as exc:
            if name != "both" or "Concurrent loss" not in str(exc):
                raise
            results[name] = str(exc)
            continue
        if name == "both":
            raise AssertionError("Should flag unobservable interval")
        z = g[:, 2] - g[v <= 5, 2].mean()
        paths["ekf"] = run_filter(s, p[:, 2], v, z, .005**2)[:, 0]
        results[name] = {}
        for method, y in paths.items():
            err = np.degrees(y-h[method][ok_r])
            inside = (s >= 65) & (s < 71)
            results[name][method] = dict(max_abs_deg_to_71s=float(max(abs(err[inside]))),
                                         n_compared=int(inside.sum()), end_deg=float(err[-1]))
    return results


def synthetic():
    """Generated ground truth and independent noisy samples, not robot data."""
    u = np.arange(0., 80., .005)
    t = np.arange(.05, u[-1], .1)
    out = {}
    for case in ("parked", "turn", "bias_step", "creep", "rf2o_step", "gyro_scale"):
        truth = np.zeros_like(u)
        if case != "parked":
            x = np.clip((u-15)/8, 0, 1)
            truth = np.deg2rad(90) * (x-np.sin(2*np.pi*x)/(2*np.pi))
        if case == "creep":
            truth += np.deg2rad(.03)*np.maximum(0, u-30)
        z = np.gradient(truth, u)*(1.02 if case == "gyro_scale" else 1.)
        bias = .008 + (.0009 if case == "bias_step" else 0.)*(u >= 35)
        target = np.interp(t, u, truth)
        metrics = {}
        for seed in range(10):
            rng = np.random.default_rng(seed)
            gyro = rng.normal(0, .00052, (len(u), 3))
            gyro[:, 2] += bias + z
            accel = [0,0,9.81]+rng.normal(0,.007,gyro.shape)
            yaw = target + np.deg2rad(-.02*t + rng.normal(0,.03,len(t)))
            if case == "rf2o_step":
                yaw += np.deg2rad(5)*(t > 18)
            pose = np.c_[np.zeros((len(t),2)), yaw]
            paths, cal = estimate(u, gyro, accel, t, pose)
            paths["rf2o"] = yaw
            fixed = gyro[:,2]-gyro[u <= 5,2].mean()
            paths["gyro"] = np.interp(t,u,np.r_[0.,np.cumsum(np.diff(u)*fixed[:-1])])
            paths["ekf"] = run_filter(t, yaw, u, fixed, .005**2)[:,0]
            for k, y in paths.items():
                e = np.degrees(y-y[0]-target)
                metrics.setdefault(k, []).append([abs(e[-1]), np.sqrt((e**2).mean()), abs(e[-1]-e[t.searchsorted(30)])])
        out[case] = {k: np.mean(v,axis=0).tolist() for k,v in metrics.items()}
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    results = {"ideal_gains": {f"{sd}deg_{w}x": gains(sd,w)
                               for sd,w in [(2,.25),(2,1),(2,4),(6,1),(20,1)]},
               "recorded": {sid: measured(args.out/sid/"tracks") for sid in ["135332","130525"]},
               "synthetic_columns_deg": ["mean_absolute_end_error", "mean_rmse", "mean_absolute_error_change_after_30s"],
               "synthetic": synthetic()}
    with (args.out/"diagnostics.json").open("x") as f:
        json.dump(results, f, indent=2, allow_nan=False)
        f.write("\n")
