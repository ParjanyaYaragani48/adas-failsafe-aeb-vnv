"""ROS-independent Camera + RADAR fusion, PointCloud2 decoding, and TTC math."""

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

# Sensor_msgs/PointField datatype codes -> NumPy scalar format strings
_POINTFIELD_DTYPES = {
    1: "i1",  # INT8
    2: "u1",  # UINT8
    3: "i2",  # INT16
    4: "u2",  # UINT16
    5: "i4",  # INT32
    6: "u4",  # UINT32
    7: "f4",  # FLOAT32
    8: "f8",  # FLOAT64
}


@dataclass
class SensorExtrinsics:
    cam_xyz: Tuple[float, float, float] = (1.6, 0.0, 1.5)
    radar_xyz: Tuple[float, float, float] = (2.3, 0.0, 0.65)
    ego_bumper_offset_m: float = 0.2  # Radar x=2.3 m vs approximate front bumper


@dataclass
class CameraIntrinsics:
    fx: float = 400.0
    fy: float = 400.0
    cx: float = 400.0
    cy: float = 300.0
    width: int = 800
    height: int = 600


@dataclass
class Detection2D:
    x1: float
    y1: float
    x2: float
    y2: float
    score: float
    label: str  # "vehicle", "pedestrian", "cyclist"


@dataclass
class CipvEstimate:
    detected: bool = False
    distance_m: float = 999.0
    rel_velocity_mps: float = 0.0  # v_target - v_ego (negative = closing)
    ttc_s: float = 999.0
    confidence: float = 0.0
    source_mask: int = 0  # bit 0 = camera, bit 1 = radar, bit 2 = lidar
    classification: str = "unknown"
    bbox: Optional[Tuple[int, int, int, int]] = None
    num_radar_points: int = 0


def parse_radar_buffer(
    raw_data: bytes,
    point_step: int,
    fields: List[Tuple[str, int, int, int]],
    is_bigendian: bool = False,
    velocity_positive_closing: bool = True,
) -> np.ndarray:
    """Decode a ROS 2 PointCloud2 buffer into an (N, 4) array: [x, y, z, rel_vel_mps].

    Supports both Cartesian (x, y, z) and polar (depth/range, azimuth, altitude/elevation)
    field layouts. `fields` contains tuples of (name, offset, datatype, count).
    """
    if not raw_data or point_step <= 0:
        return np.empty((0, 4), dtype=np.float32)

    n_points = len(raw_data) // point_step
    if n_points == 0:
        return np.empty((0, 4), dtype=np.float32)

    endian = ">" if is_bigendian else "<"
    names, formats, offsets = [], [], []
    name_map: Dict[str, str] = {}
    for fname, offset, datatype, count in fields:
        if count != 1 or datatype not in _POINTFIELD_DTYPES:
            continue
        names.append(fname)
        formats.append(endian + _POINTFIELD_DTYPES[datatype])
        offsets.append(offset)
        name_map[fname.lower()] = fname

    if not names:
        return np.empty((0, 4), dtype=np.float32)

    dtype = np.dtype(
        {"names": names, "formats": formats, "offsets": offsets, "itemsize": point_step}
    )
    arr = np.frombuffer(raw_data[: n_points * point_step], dtype=dtype)

    if {"x", "y", "z"}.issubset(name_map):
        x = arr[name_map["x"]].astype(np.float32)
        y = arr[name_map["y"]].astype(np.float32)
        z = arr[name_map["z"]].astype(np.float32)
    else:
        r_key = next((name_map[k] for k in ("depth", "range", "r") if k in name_map), None)
        az_key = next((name_map[k] for k in ("azimuth", "azimuthangle", "az") if k in name_map), None)
        el_key = next(
            (name_map[k] for k in ("altitude", "elevation", "elevationangle", "el") if k in name_map),
            None,
        )
        if not (r_key and az_key and el_key):
            return np.empty((0, 4), dtype=np.float32)
        r = arr[r_key].astype(np.float32)
        az = arr[az_key].astype(np.float32)
        el = arr[el_key].astype(np.float32)
        x = r * np.cos(el) * np.cos(az)
        y = -r * np.cos(el) * np.sin(az)
        z = r * np.sin(el)

    v_key = next(
        (name_map[k] for k in ("velocity", "radial_velocity", "v_radial", "vel") if k in name_map),
        None,
    )
    raw_v = arr[v_key].astype(np.float32) if v_key else np.zeros_like(x)
    # CARLA reports velocity towards the sensor as positive; invert to (v_target - v_ego)
    rel_v = -raw_v if velocity_positive_closing else raw_v

    pts = np.column_stack((x, y, z, rel_v))
    finite_mask = np.isfinite(pts).all(axis=1)
    return pts[finite_mask]


def project_radar_to_image(
    radar_pts: np.ndarray,
    intrinsics: CameraIntrinsics,
    extrinsics: SensorExtrinsics,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project REP-103 radar points (x fwd, y left, z up) into camera pixel coordinates.

    Returns (u, v, valid_mask) aligned with radar_pts.
    """
    if radar_pts.shape[0] == 0:
        empty = np.empty((0,), dtype=np.float32)
        return empty, empty, np.empty((0,), dtype=bool)

    dx_sensor = extrinsics.radar_xyz[0] - extrinsics.cam_xyz[0]
    dy_sensor = extrinsics.radar_xyz[1] - extrinsics.cam_xyz[1]
    dz_sensor = extrinsics.radar_xyz[2] - extrinsics.cam_xyz[2]

    # REP-103 (x fwd, y left, z up) -> Camera optical (Z fwd, X right, Y down)
    z_cam = radar_pts[:, 0] + dx_sensor
    x_cam = -(radar_pts[:, 1] + dy_sensor)
    y_cam = -(radar_pts[:, 2] + dz_sensor)

    in_front = z_cam > 0.5
    safe_z = np.where(in_front, z_cam, 1.0)
    u = intrinsics.fx * (x_cam / safe_z) + intrinsics.cx
    v = intrinsics.fy * (y_cam / safe_z) + intrinsics.cy

    valid = (
        in_front
        & (u >= 0.0)
        & (u < float(intrinsics.width))
        & (v >= 0.0)
        & (v < float(intrinsics.height))
    )
    return u, v, valid


def compute_ttc(distance_m: float, rel_velocity_mps: float, closing_eps: float = 0.2) -> float:
    """Compute linear Time-to-Collision [s]; returns 999.0 when not closing."""
    if distance_m <= 0.0:
        return 0.0
    if rel_velocity_mps < -closing_eps:
        return float(distance_m / (-rel_velocity_mps))
    return 999.0


def fuse_cipv(
    detections: List[Detection2D],
    radar_pts: np.ndarray,
    intrinsics: CameraIntrinsics,
    extrinsics: SensorExtrinsics,
    lane_half_width_m: float = 1.9,
    min_height_ego_m: float = 0.35,
    max_range_m: float = 80.0,
    box_pad_px: float = 6.0,
    cluster_depth_m: float = 2.5,
    allow_camera_only: bool = False,
) -> CipvEstimate:
    """Associate projected RADAR returns with in-lane 2D detections to pick the CIPV."""
    # Filter RADAR to forward corridor above asphalt clutter
    if radar_pts.shape[0] > 0:
        z_ego = radar_pts[:, 2] + extrinsics.radar_xyz[2]
        corridor_mask = (
            (radar_pts[:, 0] > 0.5)
            & (radar_pts[:, 0] <= max_range_m)
            & (np.abs(radar_pts[:, 1]) <= lane_half_width_m)
            & (z_ego >= min_height_ego_m)
            & (z_ego <= 2.8)
        )
        corridor_pts = radar_pts[corridor_mask]
    else:
        corridor_pts = np.empty((0, 4), dtype=np.float32)

    u, v, vis_mask = project_radar_to_image(corridor_pts, intrinsics, extrinsics)
    best: Optional[CipvEstimate] = None

    # 1. Camera + RADAR fused candidates
    for det in detections:
        in_box = (
            vis_mask
            & (u >= det.x1 - box_pad_px)
            & (u <= det.x2 + box_pad_px)
            & (v >= det.y1 - box_pad_px)
            & (v <= det.y2 + box_pad_px)
        )
        pts_in_box = corridor_pts[in_box]
        if pts_in_box.shape[0] == 0:
            continue

        # Reject background returns peeking through box corners by clustering near d_min
        d_min = float(np.min(pts_in_box[:, 0]))
        near_pts = pts_in_box[pts_in_box[:, 0] <= d_min + cluster_depth_m]
        dist_m = max(0.0, float(np.median(near_pts[:, 0])) - extrinsics.ego_bumper_offset_m)
        rel_vel = float(np.median(near_pts[:, 3]))
        ttc = compute_ttc(dist_m, rel_vel)

        cand = CipvEstimate(
            detected=True,
            distance_m=dist_m,
            rel_velocity_mps=rel_vel,
            ttc_s=ttc,
            confidence=float(np.clip(det.score, 0.0, 1.0)),
            source_mask=3,  # camera (bit 0) + radar (bit 1)
            classification=det.label,
            bbox=(int(det.x1), int(det.y1), int(det.x2), int(det.y2)),
            num_radar_points=int(near_pts.shape[0]),
        )
        if best is None or cand.distance_m < best.distance_m:
            best = cand

    if best is not None:
        return best

    # 2. RADAR-only fallback for in-lane targets if camera missed a frame (e.g. occlusion/glare)
    if corridor_pts.shape[0] >= 2:
        d_min = float(np.min(corridor_pts[:, 0]))
        near_pts = corridor_pts[corridor_pts[:, 0] <= d_min + cluster_depth_m]
        if near_pts.shape[0] >= 2:
            dist_m = max(0.0, float(np.median(near_pts[:, 0])) - extrinsics.ego_bumper_offset_m)
            rel_vel = float(np.median(near_pts[:, 3]))
            return CipvEstimate(
                detected=True,
                distance_m=dist_m,
                rel_velocity_mps=rel_vel,
                ttc_s=compute_ttc(dist_m, rel_vel),
                confidence=0.45,
                source_mask=2,  # radar only
                classification="unknown",
                bbox=None,
                num_radar_points=int(near_pts.shape[0]),
            )

    # 3. Camera-only pinhole ground-plane fallback when RADAR is unavailable
    if allow_camera_only and detections:
        cam_to_bumper = (
            extrinsics.radar_xyz[0] + extrinsics.ego_bumper_offset_m - extrinsics.cam_xyz[0]
        )
        cam_h = max(0.5, extrinsics.cam_xyz[2])
        cam_best: Optional[CipvEstimate] = None
        for det in detections:
            dy = det.y2 - intrinsics.cy
            if dy <= 4.0:
                continue
            z_cam = (intrinsics.fy * cam_h) / dy
            if z_cam <= 0.5 or z_cam > max_range_m:
                continue
            u_c = 0.5 * (det.x1 + det.x2)
            y_lat = ((u_c - intrinsics.cx) * z_cam) / intrinsics.fx
            if abs(y_lat) > lane_half_width_m:
                continue
            dist_m = max(0.0, float(z_cam - cam_to_bumper))
            cand = CipvEstimate(
                detected=True,
                distance_m=dist_m,
                rel_velocity_mps=0.0,
                ttc_s=999.0,
                confidence=float(np.clip(det.score, 0.0, 1.0)),
                source_mask=1,  # camera only
                classification=det.label,
                bbox=(int(det.x1), int(det.y1), int(det.x2), int(det.y2)),
                num_radar_points=0,
            )
            if cam_best is None or cand.distance_m < cam_best.distance_m:
                cam_best = cand
        if cam_best is not None:
            return cam_best

    return CipvEstimate()


class CipvSmoother:
    """EMA smoother with short coasting hold to prevent single-frame AEB flicker."""

    def __init__(self, alpha: float = 0.4, hold_s: float = 0.25):
        self.alpha = alpha
        self.hold_s = hold_s
        self._last: Optional[CipvEstimate] = None
        self._last_time_s: float = -1.0

    def update(self, raw: CipvEstimate, now_s: float) -> CipvEstimate:
        if raw.detected:
            if (
                self._last is not None
                and self._last.detected
                and (now_s - self._last_time_s) <= 0.5
                and abs(raw.distance_m - self._last.distance_m) < 8.0
            ):
                dt = now_s - self._last_time_s
                dist = self.alpha * raw.distance_m + (1.0 - self.alpha) * self._last.distance_m
                if raw.source_mask == 1 and dt > 0.01:
                    fd_vel = float(np.clip((raw.distance_m - self._last.distance_m) / dt, -40.0, 40.0))
                    rvel = 0.35 * fd_vel + 0.65 * self._last.rel_velocity_mps
                else:
                    rvel = (
                        self.alpha * raw.rel_velocity_mps
                        + (1.0 - self.alpha) * self._last.rel_velocity_mps
                    )
                smoothed = CipvEstimate(
                    detected=True,
                    distance_m=dist,
                    rel_velocity_mps=rvel,
                    ttc_s=compute_ttc(dist, rvel),
                    confidence=raw.confidence,
                    source_mask=raw.source_mask,
                    classification=raw.classification,
                    bbox=raw.bbox,
                    num_radar_points=raw.num_radar_points,
                )
            else:
                smoothed = raw
            self._last = smoothed
            self._last_time_s = now_s
            return smoothed

        if self._last is not None and (now_s - self._last_time_s) <= self.hold_s:
            return self._last

        self._last = None
        return CipvEstimate()
