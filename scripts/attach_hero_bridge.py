#!/usr/bin/env python3
"""Attach ROS 2 sensors, odometry, collision & GT clearance telemetry to ScenarioRunner's hero."""

import argparse
import json
import math
from pathlib import Path
import signal
import sys
import time

import carla
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32


def euler_to_quaternion(roll_rad, pitch_rad, yaw_rad):
    cr, sr = math.cos(roll_rad * 0.5), math.sin(roll_rad * 0.5)
    cp, sp = math.cos(pitch_rad * 0.5), math.sin(pitch_rad * 0.5)
    cy, sy = math.cos(yaw_rad * 0.5), math.sin(yaw_rad * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def build_odometry_msg(vehicle, elapsed_s, ros_name):
    tf = vehicle.get_transform()
    vel = vehicle.get_velocity()
    ang = vehicle.get_angular_velocity()
    fwd, right, up = tf.get_forward_vector(), tf.get_right_vector(), tf.get_up_vector()

    msg = Odometry()
    sec = int(elapsed_s)
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = int((elapsed_s - sec) * 1e9)
    msg.header.frame_id = "odom"
    msg.child_frame_id = ros_name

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

    msg.twist.twist.linear.x = float(vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z)
    msg.twist.twist.linear.y = float(-(vel.x * right.x + vel.y * right.y + vel.z * right.z))
    msg.twist.twist.linear.z = float(vel.x * up.x + vel.y * up.y + vel.z * up.z)

    msg.twist.twist.angular.x = math.radians(ang.x)
    msg.twist.twist.angular.y = -math.radians(ang.y)
    msg.twist.twist.angular.z = -math.radians(ang.z)
    return msg


def compute_gt_clearance_m(world, ego) -> float:
    """Bumper-to-bumper longitudinal clearance to nearest non-hero vehicle/walker (V&V only)."""
    ego_loc = ego.get_location()
    ego_half_len = ego.bounding_box.extent.x
    best = 999.0
    for actor in world.get_actors():
        if actor.id == ego.id:
            continue
        tid = actor.type_id
        if not (tid.startswith("vehicle.") or tid.startswith("walker.")):
            continue
        other_half = actor.bounding_box.extent.x if hasattr(actor, "bounding_box") else 0.4
        dist = ego_loc.distance(actor.get_location()) - ego_half_len - other_half
        if dist < best:
            best = max(0.0, dist)
    return float(best)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--config", default="config/ego_sensors.json")
    parser.add_argument("--wait-hero-timeout", type=float, default=30.0)
    parser.add_argument("--weather", default="", help="Optional carla.WeatherParameters preset name")
    parser.add_argument("--force-ackermann-bridge", action="store_true")
    args = parser.parse_args()

    cfg = json.loads(Path(args.config).read_text())
    ros_name = cfg["vehicle"]["ros_name"]

    rclpy.init()
    node = rclpy.create_node("vnv_hero_bridge")
    reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    odom_pub = node.create_publisher(Odometry, f"/carla/{ros_name}/odometry", reliable)
    col_pub = node.create_publisher(Float32, "/adas/vnv/collision_impulse", reliable)
    gt_pub = node.create_publisher(Float32, "/adas/vnv/ground_truth_clearance", reliable)

    client = carla.Client(args.host, args.port)
    client.set_timeout(15.0)
    world = client.get_world()

    running = True
    attached_sensors = []
    col_sensor = None

    def _stop(_sig, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    try:
        # 1. Wait for ScenarioRunner to spawn the hero actor
        ego = None
        deadline = time.monotonic() + args.wait_hero_timeout
        print("[INFO] Waiting for ScenarioRunner to spawn role_name='hero'...")
        while running and time.monotonic() < deadline:
            try:
                world.wait_for_tick(2.0)
            except RuntimeError:
                time.sleep(0.2)
                continue
            heroes = [
                a for a in world.get_actors().filter("vehicle.*")
                if a.attributes.get("role_name") == "hero"
            ]
            if heroes:
                ego = heroes[0]
                break

        if ego is None:
            print("[ERROR] Timed out waiting for hero actor.", file=sys.stderr)
            return 1

        print(f"[INFO] Attached to hero id={ego.id} ({ego.type_id})")

        # 2. Apply weather override if requested (for SOTIF adverse-weather tests)
        if args.weather:
            preset = getattr(carla.WeatherParameters, args.weather, None)
            if preset is not None:
                world.set_weather(preset)
                print(f"[INFO] Applied weather preset: {args.weather}")
            else:
                print(f"[WARN] Unknown weather preset '{args.weather}'; skipping.")

        # 3. Attach ROS 2 sensors from config/ego_sensors.json
        bp_lib = world.get_blueprint_library()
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
            attached_sensors.append(sensor)
        print(f"[INFO] Attached {len(attached_sensors)} native ROS 2 sensors to hero.")

        # 4. Attach ground-truth collision sensor for V&V scoring
        col_bp = bp_lib.find("sensor.other.collision")
        col_sensor = world.spawn_actor(col_bp, carla.Transform(), attach_to=ego)

        def _on_collision(event):
            imp = event.normal_impulse
            mag = math.sqrt(imp.x**2 + imp.y**2 + imp.z**2)
            other = event.other_actor.type_id if event.other_actor else "unknown"
            print(f"[COLLISION] t={event.timestamp:.2f}s | hit={other} | impulse={mag:.1f}")
            m = Float32()
            m.data = float(mag)
            col_pub.publish(m)

        col_sensor.listen(_on_collision)
        attached_sensors.append(col_sensor)

        # 5. Fallback Ackermann bridge if ScenarioRunner didn't enable native ros2_ackermann_control
        native_ack = ego.attributes.get("ros2_ackermann_control", "").lower() == "true"
        if args.force_ackermann_bridge or not native_ack:
            print("[INFO] Native ros2_ackermann_control not active on hero; enabling Python Ackermann bridge.")

            def _on_ack(msg: AckermannDriveStamped):
                if not ego.is_alive:
                    return
                ctrl = carla.VehicleAckermannControl(
                    steer=float(msg.drive.steering_angle),
                    steer_speed=float(msg.drive.steering_angle_velocity),
                    speed=float(msg.drive.speed),
                    acceleration=float(msg.drive.acceleration),
                    jerk=float(msg.drive.jerk),
                )
                ego.apply_ackermann_control(ctrl)

            node.create_subscription(
                AckermannDriveStamped, f"/carla/{ros_name}/ackermann_control_cmd", _on_ack, reliable
            )
        else:
            print("[INFO] Native ros2_ackermann_control active on hero.")
            try:
                ego.apply_ackermann_controller_settings(
                    carla.AckermannControllerSettings(
                        speed_kp=0.50, speed_ki=0.05, speed_kd=0.05,
                        accel_kp=0.05, accel_ki=0.02, accel_kd=0.0,
                    )
                )
            except Exception as exc:
                print(f"[WARN] Could not apply AckermannControllerSettings: {exc}")

        # 6. Tick-synced telemetry loop (exits automatically if ScenarioRunner destroys hero)
        while running and ego.is_alive:
            try:
                snap = world.wait_for_tick(5.0)
            except RuntimeError:
                break
            if not ego.is_alive:
                break
            odom_pub.publish(build_odometry_msg(ego, snap.timestamp.elapsed_seconds, ros_name))
            gt_msg = Float32()
            gt_msg.data = compute_gt_clearance_m(world, ego)
            gt_pub.publish(gt_msg)
            rclpy.spin_once(node, timeout_sec=0.0)
        return 0
    finally:
        if col_sensor is not None and col_sensor.is_alive:
            col_sensor.stop()
        for sensor in reversed(attached_sensors):
            if sensor.is_alive:
                sensor.destroy()
        node.destroy_node()
        rclpy.shutdown()
        print("[INFO] Detached V&V bridge sensors cleanly.")


if __name__ == "__main__":
    sys.exit(main())
