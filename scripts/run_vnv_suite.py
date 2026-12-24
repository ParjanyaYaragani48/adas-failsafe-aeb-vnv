#!/usr/bin/env python3
"""Headless Euro NCAP + Fault-Injection V&V batch runner recording MCAP bags."""

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml

BASE_RECORD_TOPICS = [
    "/clock",
    "/carla/hero/odometry",
    "/adas/cipv_target",
    "/adas/safety_state",
    "/adas/control_diagnostics",
    "/adas/injected_fault",
    "/adas/vnv/collision_impulse",
    "/adas/vnv/ground_truth_clearance",
]


def terminate_group(proc: subprocess.Popen | None, name: str, grace_s: float = 5.0):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=grace_s)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=3.0)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def run_case(case: dict, defaults: dict, suite_dir: Path, record_images: bool) -> dict:
    repo_root = Path(__file__).resolve().parent.parent
    sr_script = repo_root / "scripts/run_scenario_runner.py"
    xosc_abs = (repo_root / case["xosc"]).resolve()
    if not xosc_abs.exists():
        raise FileNotFoundError(f"Missing OpenSCENARIO file: {xosc_abs}")

    case_dir = suite_dir / case["id"]
    case_dir.mkdir(parents=True, exist_ok=True)
    bag_dir = case_dir / "bag"
    log_dir = case_dir / "logs"
    log_dir.mkdir(exist_ok=True)

    cruise = float(case.get("cruise_speed_mps", defaults["cruise_speed_mps"]))
    fps = int(case.get("frame_rate", defaults["frame_rate"]))
    duration_s = float(case.get("duration_s", 25.0))
    weather = str(case.get("weather", "ClearNoon"))
    fault_mode = str(case.get("fault_mode", "none"))
    fault_delay = float(case.get("fault_inject_after_s", 0.0))

    print(f"\n{'=' * 72}")
    print(f"[RUN] {case['id']} | {case['protocol']}")
    print(f"      xosc={case['xosc']} | weather={weather} | fault={fault_mode}@{fault_delay}s")
    print(f"{'=' * 72}")

    procs: list[tuple[str, subprocess.Popen]] = []
    open_logs = []

    def spawn(name: str, cmd: list[str]) -> subprocess.Popen:
        lf = open(log_dir / f"{name}.log", "w")
        open_logs.append(lf)
        p = subprocess.Popen(
            cmd,
            cwd=str(repo_root),
            stdout=lf,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        procs.append((name, p))
        return p

    started_wall = time.time()
    fault_injected_wall = None
    sr_rc = None

    try:
        # 1. Start MCAP recorder
        topics = list(BASE_RECORD_TOPICS)
        if record_images:
            topics.append("/adas/perception_debug/image")
        spawn("rosbag", ["ros2", "bag", "record", "-s", "mcap", "-o", str(bag_dir), *topics])
        time.sleep(1.0)

        # 2. Start 4-node M3 ADAS stack
        spawn(
            "m3_stack",
            [
                "ros2", "launch", "adas_safety_monitor", "m3_stack.launch.py",
                f"cruise_speed_mps:={cruise}",
                "fault_mode:=none",
            ],
        )
        time.sleep(2.5)

        # 3. Start Hero Rig Attacher & V&V Bridge
        bridge_cmd = [
            sys.executable, str(repo_root / "scripts/attach_hero_bridge.py"),
            "--weather", weather,
            "--wait-hero-timeout", "35",
        ]
        spawn("hero_bridge", bridge_cmd)
        time.sleep(0.5)

        # 4. Start ScenarioRunner with absolute .xosc path in sync mode
        sr_proc = spawn(
            "scenario_runner",
            [
                sys.executable, str(sr_script),
                "--openscenario", str(xosc_abs),
                "--sync",
                "--frameRate", str(fps),
            ],
        )

        # 5. Monitor scenario up to duration_s + inject timed fault if configured
        fault_sent = (fault_mode == "none")
        t0 = time.monotonic()
        while (time.monotonic() - t0) < duration_s:
            if sr_proc.poll() is not None:
                sr_rc = sr_proc.returncode
                break
            if not fault_sent and (time.monotonic() - t0) >= (fault_delay + 2.0):
                print(f"[FAULT] Injecting fault_mode='{fault_mode}'...")
                subprocess.run(
                    ["ros2", "param", "set", "/adas_fault_injector_node", "fault_mode", fault_mode],
                    check=False,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                fault_injected_wall = time.time()
                fault_sent = True
            time.sleep(0.25)

        if sr_rc is None:
            sr_rc = sr_proc.poll()
            print(f"[INFO] Reached duration cap ({duration_s:.0f}s); stopping scenario cleanly.")
    finally:
        # Stop rosbag first so post-scenario teardown never pollutes MCAP telemetry
        proc_map = dict(procs)
        for name in ("rosbag", "m3_stack", "hero_bridge", "scenario_runner"):
            if name in proc_map:
                terminate_group(proc_map[name], name)
        for lf in open_logs:
            lf.close()
        time.sleep(1.5)  # Give CARLA 1.0 a beat to clean up actors between runs

    mcap_files = sorted(str(p.relative_to(suite_dir)) for p in bag_dir.glob("*.mcap"))
    meta = {
        **case,
        "cruise_speed_mps": cruise,
        "started_wall_s": started_wall,
        "elapsed_wall_s": round(time.time() - started_wall, 2),
        "fault_injected_wall_s": fault_injected_wall,
        "scenario_runner_rc": sr_rc,
        "mcap_files": mcap_files,
        "status": "RECORDED" if mcap_files else "FAILED_NO_MCAP",
    }
    (case_dir / "run_meta.json").write_text(json.dumps(meta, indent=2))
    print(f"[DONE] {case['id']} -> {meta['status']} | mcap={mcap_files} | sr_rc={sr_rc}")
    return meta


def main():
    parser = argparse.ArgumentParser(description="Run headless Euro NCAP + Fault V&V batch suite.")
    parser.add_argument("--matrix", default="config/vnv_matrix.yaml")
    parser.add_argument("--cases", nargs="*", default=[], help="Optional subset of case IDs to run")
    parser.add_argument("--record-images", action="store_true", help="Include /adas/perception_debug/image")
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parent.parent
    cfg = yaml.safe_load((repo_root / args.matrix).read_text())
    defaults = cfg["defaults"]
    cases = cfg["cases"]
    if args.cases:
        wanted = set(args.cases)
        cases = [c for c in cases if c["id"] in wanted]
        if not cases:
            print(f"[ERROR] No matching case IDs in {args.matrix}: {args.cases}", file=sys.stderr)
            return 1

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    suite_dir = repo_root / "reports/generated" / f"vnv_{stamp}"
    suite_dir.mkdir(parents=True, exist_ok=True)

    results = []
    for case in cases:
        results.append(run_case(case, defaults, suite_dir, args.record_images))

    summary_path = suite_dir / "suite_summary.json"
    summary_path.write_text(json.dumps({"suite_dir": str(suite_dir), "runs": results}, indent=2))
    print(f"\n[SUMMARY] Recorded {len(results)} run(s) -> {summary_path}")
    for r in results:
        print(f"  - {r['id']:28s} | {r['status']:14s} | {r['elapsed_wall_s']:5.1f}s | {r['mcap_files']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
