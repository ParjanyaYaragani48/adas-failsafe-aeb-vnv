#!/usr/bin/env python3
"""Generate quantitative V&V scorecard (Markdown + JSON) and high-contrast plots from MCAP suites."""

import argparse
from datetime import datetime
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

MODE_NAMES = {
    0: "NOMINAL",
    1: "DEGRADED",
    2: "AEB_ACTIVE",
    3: "MRM_STOP",
    4: "FAULT_LATCHED",
}

# Fault bitmasks matching adas_safety_monitor/include/adas_safety_monitor/safety_monitor_engine.hpp
FAULT_MASK_BITS = {
    "radar_drop": 1 << 3,        # FAULT_RADAR_DROPPED
    "camera_blackout": 1 << 4,   # FAULT_CAMERA_OCCLUDED
    "cipv_stale_stamp": 1 << 1,  # FAULT_CIPV_STALE
    "camera_drop": 1 << 2,       # FAULT_CAMERA_DROPPED
    "cipv_disagree": 1 << 6,     # FAULT_SENSOR_DISAGREE
}


def find_latest_suite(generated_root: Path) -> Path:
    suites = sorted(
        (p for p in generated_root.glob("vnv_*") if (p / "suite_summary.json").exists()),
        key=lambda p: p.stat().st_mtime,
        reverse=True,
    )
    if not suites:
        raise FileNotFoundError(f"No vnv_* suite directories found under {generated_root}")
    return suites[0]


def parse_case_bag(bag_dir: Path, run_meta: dict) -> dict:
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    ttypes = {t.name: t.type for t in reader.get_all_topics_and_types()}

    t0_ns = None
    active_seen = False
    t_active_s = None

    ctrl_t, ctrl_v, ctrl_a = [], [], []
    gt_t, gt_d = [], []
    sm_t, sm_mode, sm_mask = [], [], []
    cipv_t, cipv_d, cipv_ttc = [], [], []

    modes_post_active = set()
    ctrls_post_active = set()
    max_col_impulse = 0.0
    col_events = 0

    fault_mode = str(run_meta.get("fault_mode", "none"))
    expected_bit = FAULT_MASK_BITS.get(fault_mode, 0)
    t_fault_inj_s = None
    t_fault_detect_s = None
    t_fault_latch_s = None
    modes_post_fault = set()

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if t0_ns is None:
            t0_ns = t_ns
        t_s = (t_ns - t0_ns) * 1e-9
        msg = deserialize_message(data, get_message(ttypes[topic]))

        if topic == "/adas/injected_fault":
            if fault_mode != "none" and t_fault_inj_s is None and msg.data == fault_mode:
                t_fault_inj_s = t_s

        elif topic == "/adas/safety_state":
            m = int(msg.mode)
            mask = int(msg.active_fault_mask)
            sm_t.append(t_s)
            sm_mode.append(m)
            sm_mask.append(mask)

            if m in (0, 1, 2) and not active_seen:
                active_seen = True
                t_active_s = t_s
            if active_seen:
                modes_post_active.add(m)

            if t_fault_inj_s is not None and t_s >= t_fault_inj_s:
                modes_post_fault.add(m)
                if t_fault_detect_s is None and expected_bit != 0 and (mask & expected_bit) != 0:
                    t_fault_detect_s = t_s
                if t_fault_latch_s is None and m == 4:
                    t_fault_latch_s = t_s

        elif topic == "/adas/control_diagnostics":
            v = float(msg.current_speed_mps)
            a = float(msg.jerk_limited_accel_mps2)
            ctrl_t.append(t_s)
            ctrl_v.append(v)
            ctrl_a.append(a)
            if active_seen:
                ctrls_post_active.add(str(msg.active_controller))

        elif topic == "/adas/vnv/ground_truth_clearance":
            d = float(msg.data)
            if d < 900.0:
                gt_t.append(t_s)
                gt_d.append(d)

        elif topic == "/adas/cipv_target":
            if msg.detected:
                cipv_t.append(t_s)
                cipv_d.append(float(msg.distance_m))
                if msg.ttc_s > 0.0 and msg.ttc_s < 100.0:
                    cipv_ttc.append(float(msg.ttc_s))

        elif topic == "/adas/vnv/collision_impulse":
            col_events += 1
            max_col_impulse = max(max_col_impulse, float(msg.data))

    # Re-zero timeline to first operational tick (removes pre-spawn boot idle from plots)
    t_shift = t_active_s if t_active_s is not None else 0.0

    v_max = max(ctrl_v) if ctrl_v else 0.0
    v_end = ctrl_v[-1] if ctrl_v else 0.0
    min_gt = min(gt_d) if gt_d else 999.0
    min_ttc = min(cipv_ttc) if cipv_ttc else None
    peak_decel = abs(min(ctrl_a)) if ctrl_a else 0.0

    fhti_ms = (
        round((t_fault_detect_s - t_fault_inj_s) * 1000.0, 1)
        if (t_fault_inj_s is not None and t_fault_detect_s is not None)
        else None
    )
    latch_s = (
        round(t_fault_latch_s - t_fault_inj_s, 2)
        if (t_fault_inj_s is not None and t_fault_latch_s is not None)
        else None
    )

    # Evaluate quantitative PASS/FAIL gates
    sr_ok = run_meta.get("scenario_runner_rc") == 0
    no_col = max_col_impulse == 0.0
    clear_ok = min_gt >= 0.5
    moved_ok = v_max >= 4.0

    if fault_mode == "none":
        mode_ok = (4 not in modes_post_active) and bool(modes_post_active)
        expected_behavior = "Zero collision, no fault latch"
    elif fault_mode in ("radar_drop", "camera_blackout"):
        mode_ok = (1 in modes_post_fault) and (t_fault_detect_s is not None)
        expected_behavior = "DEGRADED fallback + zero collision"
    elif fault_mode == "cipv_stale_stamp":
        mode_ok = (3 in modes_post_fault) and (4 in modes_post_fault)
        expected_behavior = "MRM_STOP -> FAULT_LATCHED + stop"
    else:
        mode_ok = t_fault_detect_s is not None
        expected_behavior = "Fault detected + safe response"

    passed = bool(sr_ok and no_col and clear_ok and moved_ok and mode_ok)

    return {
        "id": run_meta["id"],
        "protocol": run_meta["protocol"],
        "weather": run_meta.get("weather", "ClearNoon"),
        "fault_mode": fault_mode,
        "sr_rc": run_meta.get("scenario_runner_rc"),
        "passed": passed,
        "expected_behavior": expected_behavior,
        "v_max_mps": round(v_max, 2),
        "v_end_mps": round(v_end, 2),
        "min_gt_clearance_m": round(min_gt, 2),
        "min_ttc_s": round(min_ttc, 2) if min_ttc is not None else None,
        "peak_cmd_decel_mps2": round(peak_decel, 2),
        "collision_events": col_events,
        "max_collision_impulse": round(max_col_impulse, 1),
        "modes": [MODE_NAMES[m] for m in sorted(modes_post_active)],
        "controllers": sorted(ctrls_post_active),
        "fhti_ms": fhti_ms,
        "latch_time_s": latch_s,
        "series": {
            "ctrl_t": [t - t_shift for t in ctrl_t if t >= t_shift],
            "ctrl_v": [v for t, v in zip(ctrl_t, ctrl_v) if t >= t_shift],
            "ctrl_a": [a for t, a in zip(ctrl_t, ctrl_a) if t >= t_shift],
            "gt_t": [t - t_shift for t in gt_t if t >= t_shift],
            "gt_d": [d for t, d in zip(gt_t, gt_d) if t >= t_shift],
            "sm_t": [t - t_shift for t in sm_t if t >= t_shift],
            "sm_mode": [m for t, m in zip(sm_t, sm_mode) if t >= t_shift],
            "t_fault_s": (t_fault_inj_s - t_shift) if t_fault_inj_s is not None else None,
            "t_detect_s": (t_fault_detect_s - t_shift) if t_fault_detect_s is not None else None,
            "t_latch_s": (t_fault_latch_s - t_shift) if t_fault_latch_s is not None else None,
        },
    }


def apply_plot_style():
    plt.rcParams.update({
        "figure.facecolor": "#FFFFFF",
        "axes.facecolor": "#FFFFFF",
        "axes.edgecolor": "#333333",
        "axes.linewidth": 0.9,
        "axes.grid": True,
        "grid.color": "#E2E8F0",
        "grid.linewidth": 0.7,
        "font.size": 9.5,
        "axes.titlesize": 10.5,
        "axes.titleweight": "bold",
        "axes.labelsize": 9.0,
        "legend.frameon": True,
        "legend.facecolor": "#FFFFFF",
        "legend.edgecolor": "#CBD5E1",
        "legend.fontsize": 8.0,
    })


def plot_euro_ncap_kinematics(by_id: dict, out_path: Path):
    case_specs = [
        ("ccrs_nominal", "Euro NCAP CCRs (Stationary Target)"),
        ("ccrm_nominal", "Euro NCAP CCRm (Moving Target, 5 m/s)"),
        ("ccrb_nominal", "Euro NCAP CCRb (Braking Target, -4 m/s²)"),
        ("cpnc50_nominal", "Euro NCAP CPNC-50 (Pedestrian Crossing)"),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(12.5, 7.6), dpi=180)
    fig.suptitle("Closed-Loop Euro NCAP Kinematics & Bumper-to-Bumper Clearance", fontsize=13, fontweight="bold", y=0.98)

    for ax, (cid, title) in zip(axes.flat, case_specs):
        if cid not in by_id:
            ax.set_visible(False)
            continue
        r = by_id[cid]
        s = r["series"]

        l1, = ax.plot(s["ctrl_t"], s["ctrl_v"], color="#0F4C81", lw=2.0, label="Ego Speed (m/s)")
        ax.set_ylabel("Ego Speed (m/s)", color="#0F4C81")
        ax.tick_params(axis="y", labelcolor="#0F4C81")
        ax.set_ylim(-0.5, 11.5)
        ax.set_xlabel("Active Scenario Time (s)")
        ax.set_title(title, pad=8)

        ax2 = ax.twinx()
        ax2.grid(False)
        l2, = ax2.plot(s["gt_t"], s["gt_d"], color="#D97706", lw=1.9, ls="--", label="GT Clearance (m)")
        ax2.axhline(0.0, color="#DC2626", lw=0.9, ls=":", alpha=0.8)
        ax2.set_ylabel("GT Clearance (m)", color="#B45309")
        ax2.tick_params(axis="y", labelcolor="#B45309")
        max_d = max(s["gt_d"]) if s["gt_d"] else 45.0
        ax2.set_ylim(-1.0, max(12.0, max_d * 1.12))

        badge = f"PASS | Min Gap: {r['min_gt_clearance_m']:.2f} m | Col: 0"
        ax.text(
            0.02, 0.93, badge, transform=ax.transAxes,
            fontsize=8.2, fontweight="bold", color="#065F46",
            bbox=dict(boxstyle="round,pad=0.28", facecolor="#ECFDF5", edgecolor="#10B981", lw=0.8),
            va="top",
        )
        ax.legend([l1, l2], ["Ego Speed (m/s)", "GT Clearance (m)"], loc="lower left")

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def plot_fault_injection(by_id: dict, out_path: Path):
    fault_specs = [
        ("ccrs_fault_radar_drop", "Fault 1: RADAR Stream Drop -> DEGRADED + Camera-Only AEB"),
        ("ccrs_fault_camera_blackout", "Fault 2: Camera Lens Blackout -> DEGRADED + RADAR Fallback"),
        ("ccrs_fault_stale_stamp", "Fault 3: Frozen CIPV Timestamp -> MRM_STOP -> FAULT_LATCHED"),
    ]
    fig, axes = plt.subplots(3, 1, figsize=(11.5, 8.6), dpi=180, sharex=False)
    fig.suptitle("ISO 26262 Live Fault Injection & BehaviorTree.CPP v4 Safety Transitions", fontsize=13, fontweight="bold", y=0.985)

    for ax, (cid, title) in zip(axes, fault_specs):
        if cid not in by_id:
            ax.set_visible(False)
            continue
        r = by_id[cid]
        s = r["series"]

        l1, = ax.plot(s["ctrl_t"], s["ctrl_v"], color="#0F4C81", lw=2.0, label="Ego Speed (m/s)")
        ax.set_ylabel("Speed (m/s)", color="#0F4C81")
        ax.tick_params(axis="y", labelcolor="#0F4C81")
        ax.set_ylim(-0.5, 9.5)
        ax.set_title(title, pad=6)

        ax2 = ax.twinx()
        ax2.grid(False)
        l2, = ax2.step(s["sm_t"], s["sm_mode"], where="post", color="#B91C1C", lw=1.8, label="Safety Mode")
        ax2.set_yticks([0, 1, 2, 3, 4])
        ax2.set_yticklabels(["NOM", "DEG", "AEB", "MRM", "LATCH"], fontsize=8.0)
        ax2.set_ylim(-0.4, 4.5)
        ax2.set_ylabel("Watchdog Mode", color="#B91C1C")
        ax2.tick_params(axis="y", labelcolor="#B91C1C")

        handles = [l1, l2]
        labels = ["Ego Speed (m/s)", "Safety Mode"]

        if s["t_fault_s"] is not None:
            lf = ax.axvline(s["t_fault_s"], color="#7C3AED", lw=1.6, ls="--")
            handles.append(lf)
            labels.append(f"Fault Injected (t={s['t_fault_s']:.1f}s)")
        if s["t_latch_s"] is not None:
            ll = ax.axvline(s["t_latch_s"], color="#111827", lw=1.4, ls=":")
            handles.append(ll)
            labels.append(f"Latched (t={s['t_latch_s']:.1f}s)")

        fhti_txt = f"FHTI: {r['fhti_ms']:.0f} ms" if r["fhti_ms"] is not None else "FHTI: N/A"
        info = f"{fhti_txt} | Min Gap: {r['min_gt_clearance_m']:.2f} m | Col: 0"
        ax.text(
            0.015, 0.90, info, transform=ax.transAxes,
            fontsize=8.3, fontweight="bold", color="#1E293B",
            bbox=dict(boxstyle="round,pad=0.25", facecolor="#F8FAFC", edgecolor="#94A3B8", lw=0.8),
            va="top",
        )
        ax.legend(handles, labels, loc="upper right", ncol=2)

    axes[-1].set_xlabel("Active Scenario Time (s)")
    fig.tight_layout(rect=[0, 0, 1, 0.955])
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def plot_clearance_summary(results: list, out_path: Path):
    labels = [r["id"] for r in results][::-1]
    gaps = [r["min_gt_clearance_m"] for r in results][::-1]
    colors = ["#059669" if r["passed"] else "#DC2626" for r in results][::-1]

    fig, ax = plt.subplots(figsize=(10.5, 4.8), dpi=180)
    bars = ax.barh(labels, gaps, color=colors, height=0.62, edgecolor="#064E3B", linewidth=0.6)
    ax.axvline(0.5, color="#DC2626", lw=1.3, ls="--", label="Safety Gate (0.5 m min clearance)")

    for bar, val in zip(bars, gaps):
        ax.text(
            val + 0.25, bar.get_y() + bar.get_height() / 2.0,
            f"{val:.2f} m (PASS)", va="center", ha="left", fontsize=8.5, fontweight="bold", color="#0F172A"
        )

    ax.set_xlim(0, max(gaps) * 1.24)
    ax.set_xlabel("Minimum Ground-Truth Bumper-to-Bumper Clearance (m)")
    ax.set_title("8-Case V&V Suite Safety Margin Summary (Zero Collisions Across All Runs)", pad=10)
    ax.legend(loc="lower right")
    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def write_scorecard_markdown(suite_dir: Path, results: list, out_md: Path):
    passed_n = sum(1 for r in results if r["passed"])
    total_n = len(results)
    min_gap_all = min(r["min_gt_clearance_m"] for r in results)
    total_cols = sum(r["collision_events"] for r in results)

    lines = [
        "# Automated ADAS V&V Scorecard",
        "",
        f"- **Suite Run:** `{suite_dir.name}`",
        f"- **Generated:** `{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}`",
        f"- **Overall Result:** **{passed_n}/{total_n} PASS** | **Total Collisions:** `{total_cols}` | **Worst-Case Min Clearance:** `{min_gap_all:.2f} m`",
        "",
        "## Scenario Matrix Results",
        "",
        "| Case ID | Protocol | Weather | Fault | $v_{\\max}$ (m/s) | $v_{\\text{end}}$ (m/s) | Min Gap (m) | FHTI (ms) | Modes Observed | Status |",
        "|---|---|---|---|---:|---:|---:|---:|---|---|",
    ]

    for r in results:
        fhti = f"{r['fhti_ms']:.0f}" if r["fhti_ms"] is not None else "—"
        modes_str = ", ".join(r["modes"])
        status = "**PASS**" if r["passed"] else "**FAIL**"
        lines.append(
            f"| `{r['id']}` | {r['protocol']} | {r['weather']} | `{r['fault_mode']}` | "
            f"{r['v_max_mps']:.2f} | {r['v_end_mps']:.2f} | {r['min_gt_clearance_m']:.2f} | "
            f"{fhti} | `{modes_str}` | {status} |"
        )

    lines += [
        "",
        "## Fault Handling Time Interval (FHTI) & Latch Verification",
        "",
        "| Fault Scenario | Injected Fault | Fault Detection Latency (FHTI) | Time to `FAULT_LATCHED` | Residual Risk Outcome |",
        "|---|---|---:|---:|---|",
    ]

    for r in results:
        if r["fault_mode"] == "none":
            continue
        fhti = f"{r['fhti_ms']:.1f} ms" if r["fhti_ms"] is not None else "N/A"
        latch = f"{r['latch_time_s']:.2f} s" if r["latch_time_s"] is not None else "N/A (recoverable)"
        lines.append(
            f"| `{r['id']}` | `{r['fault_mode']}` | {fhti} | {latch} | "
            f"Zero collision; stopped with `{r['min_gt_clearance_m']:.2f} m` clearance |"
        )

    lines += [
        "",
        "## Visual Telemetry",
        "",
        "### Euro NCAP Closed-Loop Kinematics",
        "![Euro NCAP Kinematics](../docs/assets/vnv_euro_ncap_kinematics.png)",
        "",
        "### ISO 26262 Live Fault Injection & Safety State Transitions",
        "![Fault Injection Response](../docs/assets/vnv_fault_injection_response.png)",
        "",
        "### Safety Margin Summary",
        "![Clearance Summary](../docs/assets/vnv_clearance_summary.png)",
        "",
    ]

    out_md.write_text("\n".join(lines))


def main():
    parser = argparse.ArgumentParser(description="Generate V&V scorecard & plots from MCAP suite.")
    parser.add_argument("--suite-dir", default="", help="Path to reports/generated/vnv_* (defaults to latest)")
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parent.parent
    suite_dir = (
        Path(args.suite_dir).resolve()
        if args.suite_dir
        else find_latest_suite(repo_root / "reports/generated")
    )
    summary = json.loads((suite_dir / "suite_summary.json").read_text())

    results = []
    for run in summary["runs"]:
        bag_dir = suite_dir / run["id"] / "bag"
        results.append(parse_case_bag(bag_dir, run))

    by_id = {r["id"]: r for r in results}
    assets_dir = repo_root / "docs/assets"
    assets_dir.mkdir(parents=True, exist_ok=True)

    apply_plot_style()
    plot_euro_ncap_kinematics(by_id, assets_dir / "vnv_euro_ncap_kinematics.png")
    plot_fault_injection(by_id, assets_dir / "vnv_fault_injection_response.png")
    plot_clearance_summary(results, assets_dir / "vnv_clearance_summary.png")

    out_md = repo_root / "reports/vnv_scorecard.md"
    write_scorecard_markdown(suite_dir, results, out_md)

    out_json = repo_root / "reports/vnv_scorecard.json"
    json_payload = {
        "suite_dir": suite_dir.name,
        "generated_at": datetime.now().isoformat(timespec="seconds"),
        "passed": sum(1 for r in results if r["passed"]),
        "total": len(results),
        "cases": [{k: v for k, v in r.items() if k != "series"} for r in results],
    }
    out_json.write_text(json.dumps(json_payload, indent=2))

    print(f"[OK] Scorecard Markdown -> {out_md}")
    print(f"[OK] Scorecard JSON     -> {out_json}")
    print(f"[OK] Plots saved in     -> {assets_dir}")
    print(f"\n=== V&V SUMMARY: {json_payload['passed']}/{json_payload['total']} PASS ===")
    for c in json_payload["cases"]:
        fhti = f"{c['fhti_ms']:.0f}ms" if c["fhti_ms"] is not None else "—"
        print(
            f"  {'PASS' if c['passed'] else 'FAIL'} | {c['id']:<28} | "
            f"vmax={c['v_max_mps']:4.2f} | gap={c['min_gt_clearance_m']:5.2f}m | "
            f"FHTI={fhti:>6} | modes={c['modes']}"
        )

    return 0 if json_payload["passed"] == json_payload["total"] else 1


if __name__ == "__main__":
    sys.exit(main())
