#!/usr/bin/env python3
"""Spawn the ADAS hero vehicle with CARLA 1.0 native ROS 2 Ackermann control & sensors."""

import argparse
import json
import math
import signal
import sys
import time
from pathlib import Path

import carla
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy


def pick_vehicle_blueprint(bp_lib, preferred_names):
    for name in preferred_names:
        matches = bp_lib.filter(name)
        if matches:
            return matches[0]
    fallback = bp_lib.filter("vehicle.*")
    if not fallback:
        raise RuntimeError("No vehicle blueprints available in CARLA library.")
    return fallback[0]


def euler_to_quaternion(roll_rad, pitch_rad, yaw_rad):
    cr, sr = math.cos(roll_rad * 0.5), math.sin(roll_rad * 0.5)
    cp, sp = math.cos(pitch_rad * 0.5), math.sin(pitch_rad * 0.5)
    cy, sy = math.cos(yaw_rad * 0.5), math.sin(yaw_rad * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,  # x
        cr * sp * cy + sr * cp * sy,  # y
        cr * cp * sy - sr * sp * cy,  # z
        cr * cp * cy + sr * sp * sy,  # w
    )


def build_odometry_msg(vehicle, elapsed_s, ros_name):
    tf = vehicle.get_transform()
    vel = vehicle.get_velocity()
    ang = vehicle.get_angular_velocity()

    fwd = tf.get_forward_vector()
    right = tf.get_right_vector()
    up = tf.get_up_vector()

    msg = Odometry()
    sec = int(elapsed_s)
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = int((elapsed_s - sec) * 1e9)
    msg.header.frame_id = "odom"
    msg.child_frame_id = ros_name

    # CARLA (left-handed: +x fwd, +y right, +z up) -> ROS REP-103 (+x fwd, +y left, +z up)
    msg.pose.pose.position.x = float(tf.location.x)
    msg.pose.pose.position.y = float(-tf.location.y)
    msg.pose.pose.position.z = float(tf.location.z)

    qx, qy, qz, qw = euler_to_quaternion(
        math.radians(tf.rotation.roll),
        -math.radians(tf.rotation.pitch),
        -math.radians(tf.rotation.yaw),
    )
    msg.pose.pose.orientation.x = qx
    msg.pose.pose.orientation.y = qy
    msg.pose.pose.orientation.z = qz
    msg.pose.pose.orientation.w = qw

    # Vehicle-frame linear velocity [m/s] & angular velocity [rad/s]
    msg.twist.twist.linear.x = float(vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z)
    msg.twist.twist.linear.y = float(-(vel.x * right.x + vel.y * right.y + vel.z * right.z))
    msg.twist.twist.linear.z = float(vel.x * up.x + vel.y * up.y + vel.z * up.z)

    msg.twist.twist.angular.x = math.radians(ang.x)
    msg.twist.twist.angular.y = -math.radians(ang.y)
    msg.twist.twist.angular.z = -math.radians(ang.z)
    return msg


def update_follow_spectator(world, vehicle):
    tf = vehicle.get_transform()
    yaw_rad = math.radians(tf.rotation.yaw)
    cam_loc = carla.Location(
        x=tf.location.x - 8.5 * math.cos(yaw_rad),
        y=tf.location.y - 8.5 * math.sin(yaw_rad),
        z=tf.location.z + 3.5,
    )
    cam_rot = carla.Rotation(pitch=-15.0, yaw=tf.rotation.yaw, roll=0.0)
    world.get_spectator().set_transform(carla.Transform(cam_loc, cam_rot))


def main():
    parser = argparse.ArgumentParser(description="Spawn ADAS hero rig in synchronous CARLA 1.0.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--config", default="config/ego_sensors.json")
    parser.add_argument("--spawn-index", type=int, default=0)
    parser.add_argument("--follow-cam", action="store_true", help="Track ego with spectator camera")
    parser.add_argument(
        "--no-publish-odom",
        action="store_true",
        help="Disable fallback /carla/<ros_name>/odometry publisher",
    )
    args = parser.parse_args()

    cfg = json.loads(Path(args.config).read_text())
    dt = float(cfg.get("fixed_delta_seconds", 0.05))
    ros_name = cfg["vehicle"]["ros_name"]

    rclpy.init()
    ros_node = rclpy.create_node("ego_odom_publisher")
    odom_pub = None
    if not args.no_publish_odom:
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        odom_pub = ros_node.create_publisher(Odometry, f"/carla/{ros_name}/odometry", qos)

    client = carla.Client(args.host, args.port)
    client.set_timeout(15.0)
    world = client.get_world()
    original_settings = world.get_settings()

    actors = []
    running = True

    def handle_sig(_sig, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    try:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = dt
        world.apply_settings(settings)

        bp_lib = world.get_blueprint_library()
        veh_cfg = cfg["vehicle"]
        ego_bp = pick_vehicle_blueprint(bp_lib, veh_cfg["blueprints"])
        ego_bp.set_attribute("role_name", veh_cfg["role_name"])
        ego_bp.set_attribute("ros_name", ros_name)
        if ego_bp.has_attribute("ros2_ackermann_control"):
            ego_bp.set_attribute("ros2_ackermann_control", "true")
        else:
            print("[WARN] ros2_ackermann_control attribute not found on vehicle blueprint.")

        spawn_points = world.get_map().get_spawn_points()
        if not spawn_points:
            raise RuntimeError("No spawn points found on current CARLA map.")
        spawn_tf = spawn_points[args.spawn_index % len(spawn_points)]

        ego = world.spawn_actor(ego_bp, spawn_tf)
        ego.set_autopilot(False)
        actors.append(ego)
        print(f"[INFO] Spawned hero vehicle: {ego.type_id} (id={ego.id}) at spawn #{args.spawn_index}")

        for s_cfg in cfg["sensors"]:
            s_bp = bp_lib.find(s_cfg["type"])
            s_bp.set_attribute("ros_name", s_cfg["ros_name"])
            for k, v in s_cfg.get("attributes", {}).items():
                if s_bp.has_attribute(k):
                    s_bp.set_attribute(k, str(v))
            t = s_cfg["transform"]
            rel_tf = carla.Transform(
                carla.Location(x=t["x"], y=t["y"], z=t["z"]),
                carla.Rotation(pitch=t["pitch"], yaw=t["yaw"], roll=t["roll"]),
            )
            sensor = world.spawn_actor(s_bp, rel_tf, attach_to=ego)
            sensor.enable_for_ros()
            actors.append(sensor)
            print(f"[INFO] Attached ROS 2 sensor: {s_cfg['ros_name']} ({s_cfg['type']})")

        if odom_pub is not None:
            print(f"[INFO] Publishing REP-103 odometry on /carla/{ros_name}/odometry")
        print(f"[INFO] Running synchronous loop at {1.0 / dt:.1f} Hz (Ctrl+C to stop)...")

        while running:
            t0 = time.monotonic()
            world.tick()
            if odom_pub is not None:
                elapsed_s = world.get_snapshot().timestamp.elapsed_seconds
                odom_pub.publish(build_odometry_msg(ego, elapsed_s, ros_name))
            if args.follow_cam:
                update_follow_spectator(world, ego)
            elapsed = time.monotonic() - t0
            if elapsed < dt:
                time.sleep(dt - elapsed)
    finally:
        print("\n[INFO] Cleaning up CARLA actors and restoring world settings...")
        for actor in reversed(actors):
            if actor.is_alive:
                actor.destroy()
        world.apply_settings(original_settings)
        ros_node.destroy_node()
        rclpy.shutdown()
        print("[INFO] Clean exit.")


if __name__ == "__main__":
    sys.exit(main())
