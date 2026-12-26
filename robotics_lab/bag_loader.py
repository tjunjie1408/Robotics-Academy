"""ROS 2 bag (.db3) and occupancy grid map loaders built on pure-Python rosbags."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt

ACADEMY_ROOT = Path("/home/antigravity/robotics_academy")
DEFAULT_BAG_TAKE1 = ACADEMY_ROOT / "resources/repos/robot_localization/bags/macfirst_floor_take_1"
DEFAULT_BAG_TAKE2 = ACADEMY_ROOT / "resources/repos/robot_localization/bags/macfirst_floor_take_2"
DEFAULT_MAP_YAML = ACADEMY_ROOT / "resources/repos/robot_localization/maps/mac_1st_floor_final.yaml"
DEFAULT_RACETRACK_DIR = ACADEMY_ROOT / "resources/repos/f1tenth_racetracks/Spielberg"


def _make_deserializer():
    """Return a callable deserialize(rawdata, msgtype) compatible across rosbags 0.9–0.11+."""
    try:
        from rosbags.typesys import Stores, get_typestore

        store = get_typestore(Stores.ROS2_FOXY)
        return store.deserialize_cdr
    except Exception:
        from rosbags.serde import deserialize_cdr

        return deserialize_cdr


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return float(np.arctan2(siny_cosp, cosy_cosp))


@dataclass
class CmdOdomData:
    t0_ns: int
    t_cmd: np.ndarray
    v_cmd: np.ndarray
    w_cmd: np.ndarray
    t_odom: np.ndarray
    x_odom: np.ndarray
    y_odom: np.ndarray
    yaw_odom: np.ndarray
    v_odom: np.ndarray
    w_odom: np.ndarray


@dataclass
class LaserScanFrame:
    t_sec: float
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: np.ndarray


@dataclass
class OccupancyMap:
    image_raw: np.ndarray
    occupancy_prob: np.ndarray
    occupied_mask: np.ndarray
    esdf_m: np.ndarray
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    width: int
    height: int

    def world_to_grid(self, x: np.ndarray | float, y: np.ndarray | float) -> tuple[np.ndarray, np.ndarray]:
        """Convert world (x, y) meters to image (col, row) float indices.

        ROS map_server places row 0 at the TOP of the image (highest y), so
        row = (height - 1) - (y - origin_y) / resolution.
        """
        col = (np.asarray(x, dtype=float) - self.origin_x) / self.resolution
        row = (self.height - 1) - (np.asarray(y, dtype=float) - self.origin_y) / self.resolution
        return col, row

    def query_esdf(self, x: np.ndarray | float, y: np.ndarray | float, oob_distance: float = 5.0) -> np.ndarray:
        """Nearest-obstacle Euclidean distance (meters) at world coords (x, y)."""
        col, row = self.world_to_grid(x, y)
        ci = np.rint(col).astype(int)
        ri = np.rint(row).astype(int)
        in_bounds = (ci >= 0) & (ci < self.width) & (ri >= 0) & (ri < self.height)
        out = np.full(np.broadcast_shapes(ci.shape, ri.shape), float(oob_distance), dtype=float)
        if np.any(in_bounds):
            out[in_bounds] = self.esdf_m[ri[in_bounds], ci[in_bounds]]
        return out

    def extent(self) -> list[float]:
        """Matplotlib imshow extent [xmin, xmax, ymin, ymax] matching origin='upper'."""
        return [
            self.origin_x,
            self.origin_x + self.width * self.resolution,
            self.origin_y,
            self.origin_y + self.height * self.resolution,
        ]


def load_cmd_and_odom(bag_dir: Path | str = DEFAULT_BAG_TAKE1) -> CmdOdomData:
    """Parse /cmd_vel and /odom topics from a ROS 2 sqlite3 bag directory."""
    from rosbags.rosbag2 import Reader

    bag_path = Path(bag_dir)
    deserialize = _make_deserializer()

    cmd_rows: list[tuple[int, float, float]] = []
    odom_rows: list[tuple[int, float, float, float, float, float]] = []

    with Reader(bag_path) as reader:
        conns = [c for c in reader.connections if c.topic in ("/cmd_vel", "/odom")]
        for conn, timestamp, rawdata in reader.messages(connections=conns):
            msg = deserialize(rawdata, conn.msgtype)
            if conn.topic == "/cmd_vel":
                cmd_rows.append((timestamp, float(msg.linear.x), float(msg.angular.z)))
            elif conn.topic == "/odom":
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                tw = msg.twist.twist
                yaw = _quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
                odom_rows.append((timestamp, float(p.x), float(p.y), yaw, float(tw.linear.x), float(tw.angular.z)))

    if not cmd_rows or not odom_rows:
        raise RuntimeError(f"Missing /cmd_vel or /odom messages in {bag_path}")

    t0_ns = min(cmd_rows[0][0], odom_rows[0][0])
    cmd_arr = np.asarray(cmd_rows, dtype=float)
    odom_arr = np.asarray(odom_rows, dtype=float)

    return CmdOdomData(
        t0_ns=int(t0_ns),
        t_cmd=(cmd_arr[:, 0] - t0_ns) * 1e-9,
        v_cmd=cmd_arr[:, 1],
        w_cmd=cmd_arr[:, 2],
        t_odom=(odom_arr[:, 0] - t0_ns) * 1e-9,
        x_odom=odom_arr[:, 1],
        y_odom=odom_arr[:, 2],
        yaw_odom=odom_arr[:, 3],
        v_odom=odom_arr[:, 4],
        w_odom=odom_arr[:, 5],
    )


def load_scans(
    bag_dir: Path | str = DEFAULT_BAG_TAKE1,
    max_scans: int | None = None,
    t0_ns: int | None = None,
) -> list[LaserScanFrame]:
    """Parse /scan LaserScan frames from a ROS 2 bag directory."""
    from rosbags.rosbag2 import Reader

    bag_path = Path(bag_dir)
    deserialize = _make_deserializer()
    frames: list[LaserScanFrame] = []

    with Reader(bag_path) as reader:
        conns = [c for c in reader.connections if c.topic == "/scan"]
        for conn, timestamp, rawdata in reader.messages(connections=conns):
            if t0_ns is None:
                t0_ns = timestamp
            msg = deserialize(rawdata, conn.msgtype)
            frames.append(
                LaserScanFrame(
                    t_sec=float((timestamp - t0_ns) * 1e-9),
                    angle_min=float(msg.angle_min),
                    angle_increment=float(msg.angle_increment),
                    range_min=float(msg.range_min),
                    range_max=float(msg.range_max),
                    ranges=np.asarray(msg.ranges, dtype=float),
                )
            )
            if max_scans is not None and len(frames) >= max_scans:
                break
    return frames


def load_occupancy_map(yaml_path: Path | str = DEFAULT_MAP_YAML) -> OccupancyMap:
    """Load ROS map_server .yaml/.pgm and compute a 2D Euclidean Distance Field (meters)."""
    yp = Path(yaml_path)
    meta: dict[str, Any] = yaml.safe_load(yp.read_text(encoding="utf-8"))
    img_path = yp.parent / meta["image"]
    img = np.asarray(Image.open(img_path).convert("L"), dtype=np.uint8)

    resolution = float(meta["resolution"])
    origin_x, origin_y, origin_yaw = map(float, meta["origin"])
    occupied_thresh = float(meta.get("occupied_thresh", 0.65))
    negate = int(meta.get("negate", 0))

    if negate:
        occ_prob = img.astype(float) / 255.0
    else:
        occ_prob = (255.0 - img.astype(float)) / 255.0

    occupied_mask = occ_prob >= occupied_thresh
    # distance_transform_edt computes distance from non-zero to nearest zero
    esdf_px = distance_transform_edt(~occupied_mask)
    esdf_m = esdf_px * resolution
    height, width = img.shape

    return OccupancyMap(
        image_raw=img,
        occupancy_prob=occ_prob,
        occupied_mask=occupied_mask,
        esdf_m=esdf_m,
        resolution=resolution,
        origin_x=origin_x,
        origin_y=origin_y,
        origin_yaw=origin_yaw,
        width=width,
        height=height,
    )


def summarize_bag(bag_dir: Path | str = DEFAULT_BAG_TAKE1) -> dict[str, Any]:
    """Return quick topic counts and duration summary from a ROS 2 bag."""
    from rosbags.rosbag2 import Reader

    bag_path = Path(bag_dir)
    with Reader(bag_path) as reader:
        return {
            "path": str(bag_path),
            "duration_s": float(reader.duration) * 1e-9,
            "message_count": int(reader.message_count),
            "topics": {c.topic: (c.msgtype, c.msgcount) for c in reader.connections},
        }
