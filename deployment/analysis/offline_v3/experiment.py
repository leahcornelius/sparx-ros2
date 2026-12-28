"""Run offline comparisons on the six SparX recordings. Never launches a mapper."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import sys

import numpy as np
import yaml

from fusion import estimate, track

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from compare_gemini_rf2o import IMU, read_bag, rotate, stamp_ns, Time, replay
from gemini_yaw_ekf import describe, run_filter


def save(path, data):
    with path.open("x") as f:
        json.dump(data, f, indent=2, allow_nan=False, default=lambda v: v.item())
        f.write("\n")


def timing(records):
    stamps = np.array([stamp_ns(m.header) for _, m in records])
    if np.any(np.diff(stamps) <= 0):
        raise ValueError("Non-increasing header stamps")
    lag = [(r - s) * 1e-6 for (r, _), s in zip(records, stamps)]
    return stamps, dict(samples=len(records), first_ns=int(stamps[0]), last_ns=int(stamps[-1]),
                        hz=(len(stamps)-1)*1e9/(stamps[-1]-stamps[0]),
                        max_gap_ms=np.diff(stamps).max()*1e-6,
                        receipt_minus_header_ms_p50_p99=np.percentile(lag, [50, 99]).tolist())


def read_pose(path, scans, origin, end):
    with path.open() as f:
        rows = list(csv.DictReader(f))
    stamps = np.array([int(row["stamp_ns"]) for row in rows])
    if not np.array_equal(stamps, [stamp_ns(m.header) for _, m in scans[1:]]):
        raise ValueError("RF2O timestamps differ from retained scans")
    xyh = np.array([[float(r[k]) for k in ("x", "y", "yaw_rad")] for r in rows])
    xyh[:, 2] = np.unwrap(xyh[:, 2])
    keep = (stamps >= origin) & (stamps <= end)
    if keep.mean() < .95 or not np.isfinite(xyh).all():
        raise ValueError("Bad RF2O or poor coverage")
    return stamps[keep], (stamps[keep]-origin)*1e-9, xyh[keep]


def baseline(t, pose, u, rate):
    first = rate[u <= 5.]
    fixed = rate - first.mean()
    v = max(first.var(ddof=1), .005**2)
    yaw = pose[:, 2]
    ekf = run_filter(t, yaw, u, fixed, v)[:, 0]
    g = np.interp(t, u, np.r_[0., np.cumsum(np.diff(u)*(fixed[1:] + fixed[:-1])/2)])
    return dict(rf2o=yaw, gyro=g-g[0]+yaw[0], ekf=ekf)


def summarize(t, path, sid):
    h = path[:, 2]
    xy = path[:, :2]
    out = dict(net_deg=np.rad2deg(h[-1]-h[0]),
               xy_net_m=np.linalg.norm(xy[-1]-xy[0]),
               xy_path_m=np.linalg.norm(np.diff(xy, axis=0), axis=1).sum())
    if sid == "135332":
        out.update(describe(t, h))
    if sid == "101259":
        post = h[t > 5]
        out.update(post_shift_deg=np.rad2deg(post[-1]-post[0]),
                   post_span_deg=np.rad2deg(np.ptp(post)))
    return out


def run_paths(dest, sid, stamps, t, pose, u, gyro, accel, trusted):
    dest.mkdir()
    np.savez_compressed(dest/"inputs.npz", stamps=stamps, t=t, pose=pose, u=u, gyro=gyro, accel=accel)
    if not trusted:
        from bias import calibrate
        cal = calibrate(u, gyro, accel, t, pose)
        save(dest/"calibration.json", cal["events"])
        return {"status": "calibration diagnostics only; short or gapped"}
    paths, cal = estimate(u, gyro, accel, t, pose)
    paths.update(baseline(t, pose, u, gyro[:, 2]))
    save(dest/"calibration.json", cal["events"])
    np.savez_compressed(dest/"calibration.npz", **{k: v for k, v in cal.items() if k != "events"})
    finite = np.isfinite(cal["bias"])
    result = {"n": len(t), "status": "ok" if finite.any() else "RF2O fallback only",
              "lock_s": u[finite][0] if finite.any() else None,
              "first_bias": cal["bias"][finite][0] if finite.any() else None,
              "last_bias": cal["bias"][-1] if finite.any() else None,
              "n_postlock_fallback": int(np.sum(~cal["valid_interval"] & (t[:-1] >= u[finite][0]))) if finite.any() else None,
              "accepted_rest_s": float(np.diff(u) @ cal["stationary"][:-1]),
              "methods": {}}
    for name, h in paths.items():
        p = track(pose, h)
        with (dest/(name+".csv")).open("x") as f:
            w = csv.writer(f)
            w.writerow(["stamp_ns", "x", "y", "yaw"])
            w.writerows((ns, *row) for ns, row in zip(stamps, p))
        result["methods"][name] = summarize(t, p, sid)
    save(dest/"summary.json", result)
    return result


def analyze(bag, out, rebuild):
    sid = bag.name.split("-")[-1]
    folder = out/sid
    records, tf = read_bag(bag)
    imu, scans = records[IMU], records["/scan"]
    ns, info = timing(imu)
    _, sinfo = timing(scans)
    meta = yaml.safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
    data = dict(bag=bag.name, imu=info, scan=sinfo, duration_s=meta["duration"]["nanoseconds"]*1e-9,
                tf_messages=len(records["/tf_static"]),
                topic_counts={v["topic_metadata"]["name"]: v["message_count"]
                              for v in meta["topics_with_message_count"]},
                hashes={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in bag.glob("*.mcap")})
    if not all(len({m.header.frame_id for _, m in stream}) == 1 for stream in [scans, imu]):
        raise ValueError("Changing frame")
    for name, stream in [("imu", imu), ("scan", scans)]:
        frame = stream[0][1].header.frame_id
        if not tf.can_transform("base_footprint", frame, Time()):
            data["status"] = "excluded, missing base_footprint transform for " + frame
            return data
        mount = tf.lookup_transform("base_footprint", frame, Time()).transform
        p, q = mount.translation, mount.rotation
        data[name].update(frame=frame, base_xyz_quat=[p.x,p.y,p.z,q.x,q.y,q.z,q.w])
        if name == "imu":
            rot = q
    def mounted(field):
        vectors = [getattr(m, field) for _, m in imu]
        return rotate(rot, np.array([(v.x, v.y, v.z) for v in vectors]))
    gyro, accel = mounted("angular_velocity"), mounted("linear_acceleration")
    u = (ns-ns[0])*1e-9
    trusted = u[-1] >= 12 and info["max_gap_ms"] <= 50 and sinfo["max_gap_ms"] <= 300
    for prefix in (["", "held_"] if trusted else [""]):
        keep = scans if not prefix else [s for i, s in enumerate(scans) if i % 5 != 4]
        raw = folder/(prefix+"raw")
        if not raw.exists() and rebuild:
            raw.mkdir(parents=True)
            replay(keep, tf, raw)
        stamps, t, pose = read_pose(raw/"rf2o-odom.csv", keep, ns[0], ns[-1])
        result = run_paths(folder/(prefix+"tracks"), sid, stamps, t, pose, u, gyro, accel, trusted)
        data[prefix+"analysis"] = result
    return data


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bags", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--build-missing", action="store_true", help="run local RF2O helper where no raw dir exists")
    args = p.parse_args()
    if (os.getenv("ROS_DOMAIN_ID") != "71" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or os.getenv("ROS_STATIC_PEERS") or os.getenv("ROS_DISCOVERY_SERVER")
            or os.getenv("RMW_IMPLEMENTATION") != "rmw_cyclonedds_cpp"
            or os.getenv("CYCLONEDDS_URI") != (HERE/"loopback.xml").read_text().strip()):
        p.error("Source offline_env.bash first")
    results = {}
    for bag in sorted(args.bags.glob("*/metadata.yaml")):
        print(bag.parent.name, flush=True)
        results[bag.parent.name] = analyze(bag.parent, args.out, args.build_missing)
    if not results:
        p.error("No bags")
    save(args.out/"inventory.json", results)


if __name__ == "__main__":
    main()
