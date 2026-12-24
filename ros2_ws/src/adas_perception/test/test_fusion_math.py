import struct

import numpy as np
import pytest

from adas_perception.fusion_core import (
    CameraIntrinsics,
    Detection2D,
    SensorExtrinsics,
    compute_ttc,
    fuse_cipv,
    parse_radar_buffer,
    project_radar_to_image,
)


def test_parse_cartesian_radar_inverts_closing_velocity():
    # x=20.0, y=0.0, z=0.0, velocity=+10.0 (approaching sensor in CARLA)
    raw = struct.pack("<ffff", 20.0, 0.0, 0.0, 10.0)
    fields = [("x", 0, 7, 1), ("y", 4, 7, 1), ("z", 8, 7, 1), ("velocity", 12, 7, 1)]
    pts = parse_radar_buffer(raw, 16, fields, velocity_positive_closing=True)
    assert pts.shape == (1, 4)
    assert pts[0, 0] == pytest.approx(20.0)
    assert pts[0, 3] == pytest.approx(-10.0)


def test_parse_polar_radar_layout():
    raw = struct.pack("<ffff", 25.0, 0.0, 0.0, 5.0)
    fields = [("depth", 0, 7, 1), ("azimuth", 4, 7, 1), ("altitude", 8, 7, 1), ("velocity", 12, 7, 1)]
    pts = parse_radar_buffer(raw, 16, fields, velocity_positive_closing=True)
    assert pts.shape == (1, 4)
    assert pts[0, 0] == pytest.approx(25.0, abs=1e-4)
    assert pts[0, 1] == pytest.approx(0.0, abs=1e-4)
    assert pts[0, 3] == pytest.approx(-5.0, abs=1e-4)


def test_projection_matches_extrinsics_and_selects_near_cluster():
    ext = SensorExtrinsics(cam_xyz=(1.6, 0.0, 1.5), radar_xyz=(2.3, 0.0, 0.65), ego_bumper_offset_m=0.2)
    intr = CameraIntrinsics(fx=400.0, fy=400.0, cx=400.0, cy=300.0, width=800, height=600)

    # Two returns on target bumper (~20m) + one background clutter return (45m)
    radar = np.array(
        [
            [20.0, 0.0, 0.1, -10.0],
            [20.4, 0.2, 0.1, -9.8],
            [45.0, 0.0, 0.2, -10.0],
        ],
        dtype=np.float32,
    )
    u, v, valid = project_radar_to_image(radar, intr, ext)
    assert valid.all()
    assert u[0] == pytest.approx(400.0)
    assert v[0] > 300.0  # Radar sits below camera optical axis

    det = Detection2D(x1=350.0, y1=260.0, x2=450.0, y2=360.0, score=0.92, label="vehicle")
    est = fuse_cipv([det], radar, intr, ext)
    assert est.detected
    assert est.source_mask == 3
    assert est.distance_m == pytest.approx(20.0, abs=0.25)
    assert est.ttc_s == pytest.approx(20.0 / 9.9, abs=0.05)


def test_compute_ttc_non_closing_returns_inf_sentinel():
    assert compute_ttc(15.0, 0.0) == 999.0
    assert compute_ttc(15.0, 2.5) == 999.0
    assert compute_ttc(12.0, -6.0) == pytest.approx(2.0)
