#!/usr/bin/env python3
"""Spawn a lead target vehicle ahead of the ego spawn index for live AEB/ACC testing."""

import argparse
import signal
import sys
import time

import carla


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--spawn-index", type=int, default=135)
    parser.add_argument("--distance", type=float, default=45.0, help="Meters ahead of ego spawn")
    parser.add_argument("--blueprint", default="vehicle.audi.tt")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(15.0)
    world = client.get_world()
    cmap = world.get_map()
    bp_lib = world.get_blueprint_library()

    spawns = cmap.get_spawn_points()
    ego_tf = spawns[args.spawn_index % len(spawns)]
    wp = cmap.get_waypoint(ego_tf.location, project_to_road=True)
    nxt = wp.next(args.distance)
    if not nxt:
        raise RuntimeError(f"Could not find road waypoint {args.distance} m ahead of spawn #{args.spawn_index}.")
    lead_tf = nxt[0].transform
    lead_tf.location.z += 0.3

    matches = bp_lib.filter(args.blueprint)
    lead_bp = matches[0] if matches else bp_lib.filter("vehicle.*")[0]
    lead_bp.set_attribute("role_name", "lead_target")

    lead = world.spawn_actor(lead_bp, lead_tf)
    lead.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=True))
    print(f"[INFO] Spawned target {lead.type_id} (id={lead.id}) {args.distance:.1f} m ahead of spawn #{args.spawn_index}")

    running = True

    def _stop(_sig, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    try:
        while running:
            time.sleep(0.2)
    finally:
        if lead.is_alive:
            lead.destroy()
        print("[INFO] Removed target vehicle.")


if __name__ == "__main__":
    sys.exit(main())
