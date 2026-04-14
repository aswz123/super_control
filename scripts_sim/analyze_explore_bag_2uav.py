#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import csv
import json
import math
import os
import shutil
import tempfile
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Sequence, Tuple


def _to_sec(stamp) -> Optional[float]:
    """Convert ROS time-like stamp to float seconds."""
    if stamp is None:
        return None
    if hasattr(stamp, "to_sec"):
        return float(stamp.to_sec())
    secs = getattr(stamp, "secs", None)
    nsecs = getattr(stamp, "nsecs", None)
    if secs is None or nsecs is None:
        return None
    return float(secs) + float(nsecs) * 1e-9


def _get_header_stamp(msg) -> Optional[float]:
    header = getattr(msg, "header", None)
    if header is None:
        return None
    return _to_sec(getattr(header, "stamp", None))


def _extract_position(msg) -> Optional[Tuple[float, float, float]]:
    """Try to extract (x,y,z) from common message types.

    Supports:
      - nav_msgs/Odometry: msg.pose.pose.position
      - geometry_msgs/PoseStamped: msg.pose.position
    """
    pose = getattr(msg, "pose", None)
    if pose is None:
        return None

    # Odometry: pose.pose.position
    pose_pose = getattr(pose, "pose", None)
    if pose_pose is not None:
        pos = getattr(pose_pose, "position", None)
    else:
        # PoseStamped: pose.position
        pos = getattr(pose, "position", None)

    if pos is None:
        return None

    x = getattr(pos, "x", None)
    y = getattr(pos, "y", None)
    z = getattr(pos, "z", None)
    if x is None or y is None or z is None:
        return None
    return float(x), float(y), float(z)


def _pc2_field_names(pc2_msg) -> List[str]:
    fields = getattr(pc2_msg, "fields", None) or []
    names = []
    for f in fields:
        n = getattr(f, "name", None)
        if n:
            names.append(str(n))
    return names


def _write_pcd_ascii_xyz_i(out_path: str, points: Iterable[Tuple[float, float, float, float]]) -> int:
    pts = list(points)
    n = len(pts)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("# .PCD v0.7 - Point Cloud Data file format\n")
        f.write("VERSION 0.7\n")
        f.write("FIELDS x y z intensity\n")
        f.write("SIZE 4 4 4 4\n")
        f.write("TYPE F F F F\n")
        f.write("COUNT 1 1 1 1\n")
        f.write(f"WIDTH {n}\n")
        f.write("HEIGHT 1\n")
        f.write("VIEWPOINT 0 0 0 1 0 0 0\n")
        f.write(f"POINTS {n}\n")
        f.write("DATA ascii\n")
        for x, y, z, intensity in pts:
            f.write(f"{x:.6f} {y:.6f} {z:.6f} {intensity:.6f}\n")
    return n


def _iter_pc2_xyz_i(pc2_msg, pc2):
    field_names = set(_pc2_field_names(pc2_msg))
    has_i = "intensity" in field_names

    if has_i:
        for x, y, z, intensity in pc2.read_points(
            pc2_msg, field_names=("x", "y", "z", "intensity"), skip_nans=True
        ):
            yield float(x), float(y), float(z), float(intensity)
    else:
        for x, y, z in pc2.read_points(pc2_msg, field_names=("x", "y", "z"), skip_nans=True):
            yield float(x), float(y), float(z), 0.0


def _export_accumulated_pointcloud2_to_pcd(bag, topic: str, out_path: str) -> Optional[Dict]:
    try:
        import sensor_msgs.point_cloud2 as pc2
    except Exception as e:
        raise RuntimeError(
            "Cannot import sensor_msgs.point_cloud2. Please run this under a ROS1 environment (source devel/setup.bash)."
        ) from e

    first_t = None
    last_t = None
    first_stamp = None
    last_stamp = None
    msg_count = 0
    point_count = 0
    has_intensity = False

    os.makedirs(os.path.dirname(out_path), exist_ok=True)

    with tempfile.NamedTemporaryFile("w", delete=False, encoding="utf-8") as tmp:
        tmp_path = tmp.name
        for _, msg, t in bag.read_messages(topics=[topic]):
            msg_count += 1
            if first_t is None:
                first_t = t
            last_t = t

            stamp = _get_header_stamp(msg)
            if stamp is not None:
                if first_stamp is None:
                    first_stamp = stamp
                last_stamp = stamp

            if "intensity" in set(_pc2_field_names(msg)):
                has_intensity = True

            for x, y, z, intensity in _iter_pc2_xyz_i(msg, pc2):
                tmp.write(f"{x:.6f} {y:.6f} {z:.6f} {intensity:.6f}\n")
                point_count += 1

    if msg_count == 0:
        try:
            os.remove(tmp_path)
        except OSError:
            pass
        return None

    with open(out_path, "w", encoding="utf-8") as out_f:
        out_f.write("# .PCD v0.7 - Point Cloud Data file format\n")
        out_f.write("VERSION 0.7\n")
        out_f.write("FIELDS x y z intensity\n")
        out_f.write("SIZE 4 4 4 4\n")
        out_f.write("TYPE F F F F\n")
        out_f.write("COUNT 1 1 1 1\n")
        out_f.write(f"WIDTH {point_count}\n")
        out_f.write("HEIGHT 1\n")
        out_f.write("VIEWPOINT 0 0 0 1 0 0 0\n")
        out_f.write(f"POINTS {point_count}\n")
        out_f.write("DATA ascii\n")
        with open(tmp_path, "r", encoding="utf-8") as tmp_in:
            shutil.copyfileobj(tmp_in, out_f)

    try:
        os.remove(tmp_path)
    except OSError:
        pass

    return {
        "topic": topic,
        "pcd": os.path.basename(out_path),
        "points": point_count,
        "messages": msg_count,
        "stamp_start": first_stamp,
        "stamp_end": last_stamp,
        "bag_time_start": _to_sec(first_t),
        "bag_time_end": _to_sec(last_t),
        "has_intensity": has_intensity,
        "accumulated": True,
    }


def _export_last_from_candidates(bag, topics: Sequence[str], out_path: str) -> Optional[Dict]:
    for topic in topics:
        meta = _export_accumulated_pointcloud2_to_pcd(bag, topic, out_path)
        if meta:
            return meta
    return None


@dataclass
class TrajStats:
    samples: int
    length_m: float
    t0: Optional[float]
    t1: Optional[float]

    @property
    def duration_s(self) -> Optional[float]:
        if self.t0 is None or self.t1 is None:
            return None
        return max(0.0, self.t1 - self.t0)


def _compute_traj_stats(samples: Sequence[Tuple[float, float, float, float]]) -> TrajStats:
    if not samples:
        return TrajStats(samples=0, length_m=0.0, t0=None, t1=None)

    length = 0.0
    prev = None
    for t, x, y, z in samples:
        if prev is not None:
            _, px, py, pz = prev
            dx = x - px
            dy = y - py
            dz = z - pz
            length += math.sqrt(dx * dx + dy * dy + dz * dz)
        prev = (t, x, y, z)

    return TrajStats(samples=len(samples), length_m=length, t0=samples[0][0], t1=samples[-1][0])


def _export_trajectory_csv(out_path: str, samples: Sequence[Tuple[float, float, float, float]]) -> None:
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "z"])
        for t, x, y, z in samples:
            w.writerow([f"{t:.6f}", f"{x:.6f}", f"{y:.6f}", f"{z:.6f}"])


def _collect_pose_samples_from_bag(bag, topic: str) -> List[Tuple[float, float, float, float]]:
    samples: List[Tuple[float, float, float, float]] = []
    for _, msg, t in bag.read_messages(topics=[topic]):
        stamp = _get_header_stamp(msg)
        if stamp is None:
            stamp = _to_sec(t)
        if stamp is None:
            continue
        pos = _extract_position(msg)
        if pos is None:
            continue
        x, y, z = pos
        samples.append((stamp, x, y, z))

    samples.sort(key=lambda s: s[0])
    return samples


def _fmt_duration(seconds: Optional[float]) -> str:
    if seconds is None:
        return "n/a"
    s = int(round(seconds))
    h = s // 3600
    m = (s % 3600) // 60
    sec = s % 60
    return f"{h:02d}:{m:02d}:{sec:02d}"  # HH:MM:SS


def main() -> None:
    parser = argparse.ArgumentParser(description="Export 2-UAV exploration results from a rosbag")
    parser.add_argument("--bag", required=True, help="Path to rosbag (*.bag)")
    parser.add_argument("--out", required=True, help="Output directory")
    parser.add_argument("--uavs", default="uav1,uav2", help="Comma-separated UAV namespaces")
    parser.add_argument(
        "--odom-suffix",
        default="/sunray/gazebo_pose",
        help="Odom topic suffix under each UAV ns (default: /sunray/gazebo_pose)",
    )
    parser.add_argument(
        "--export-rogmap",
        action="store_true",
        help="Also export last ROGMap pointclouds: /rog_map/{unk,occ,inf_unk,inf_occ,frontier}",
    )

    args = parser.parse_args()

    try:
        import rosbag  # type: ignore
    except Exception as e:
        raise RuntimeError(
            "Cannot import rosbag. Please run under ROS1 Python environment (source devel/setup.bash)."
        ) from e

    uavs = [u.strip() for u in args.uavs.split(",") if u.strip()]
    out_dir = os.path.abspath(args.out)
    os.makedirs(out_dir, exist_ok=True)

    summary: Dict = {
        "bag": os.path.abspath(args.bag),
        "out": out_dir,
        "uavs": {},
        "total": {},
        "exports": {"maps": []},
    }

    traj_windows: List[Tuple[float, float]] = []

    with rosbag.Bag(args.bag, "r") as bag:
        # Trajectories
        for uav in uavs:
            odom_topic = f"/{uav}{args.odom_suffix}"
            samples = _collect_pose_samples_from_bag(bag, odom_topic)

            traj_csv = os.path.join(out_dir, f"{uav}_trajectory.csv")
            _export_trajectory_csv(traj_csv, samples)

            st = _compute_traj_stats(samples)
            if st.t0 is not None and st.t1 is not None:
                traj_windows.append((st.t0, st.t1))

            summary["uavs"][uav] = {
                "odom_topic": odom_topic,
                "trajectory_csv": os.path.basename(traj_csv),
                "samples": st.samples,
                "traj_length_m": st.length_m,
                "t_start": st.t0,
                "t_end": st.t1,
                "flight_duration_s": st.duration_s,
            }

        # Maps: always export accumulated global_points (best-effort)
        for uav in uavs:
            gp_topics = [f"/{uav}/global_points"]
            pcd_path = os.path.join(out_dir, f"{uav}_global_points_accumulated.pcd")
            meta = _export_last_from_candidates(bag, gp_topics, pcd_path)
            if meta:
                summary["exports"]["maps"].append(meta)

        # Optional: export ROGMap clouds (best-effort)
        if args.export_rogmap:
            rog_topics = [
                "rog_map/unk",
                "rog_map/occ",
                "rog_map/inf_unk",
                "rog_map/inf_occ",
                "rog_map/frontier",
            ]
            for uav in uavs:
                super_ns = f"/{uav}/{uav}_super_planner"
                for rt in rog_topics:
                    topic_candidates = [f"{super_ns}/{rt}", f"/{uav}/{rt}"]
                    out_name = rt.replace("/", "_")
                    pcd_path = os.path.join(out_dir, f"{uav}_{out_name}_accumulated.pcd")
                    meta = _export_last_from_candidates(bag, topic_candidates, pcd_path)
                    if meta:
                        summary["exports"]["maps"].append(meta)

    # Total exploration time window
    if traj_windows:
        t0 = min(w[0] for w in traj_windows)
        t1 = max(w[1] for w in traj_windows)
        total = max(0.0, t1 - t0)
        summary["total"] = {
            "t_start": t0,
            "t_end": t1,
            "total_exploration_s": total,
        }

    # Human-readable summary
    txt_lines: List[str] = []
    txt_lines.append(f"bag: {summary['bag']}")
    txt_lines.append(f"out: {summary['out']}")
    txt_lines.append("")

    for uav in uavs:
        u = summary["uavs"].get(uav, {})
        txt_lines.append(
            f"{uav}: len={u.get('traj_length_m', 0.0):.1f} m, "
            f"flight={_fmt_duration(u.get('flight_duration_s'))}, samples={u.get('samples', 0)}"
        )

    total_s = summary.get("total", {}).get("total_exploration_s")
    txt_lines.append("")
    txt_lines.append(f"TOTAL exploration: {_fmt_duration(total_s)}")

    summary_txt = os.path.join(out_dir, "summary.txt")
    with open(summary_txt, "w", encoding="utf-8") as f:
        f.write("\n".join(txt_lines) + "\n")

    summary_json = os.path.join(out_dir, "summary.json")
    with open(summary_json, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)

    print("\n".join(txt_lines))
    print(f"\nWrote: {summary_txt}")
    print(f"Wrote: {summary_json}")


if __name__ == "__main__":
    main()
