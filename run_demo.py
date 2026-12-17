#!/usr/bin/env python3
"""
RouteX Unified Presentation & Demo Launcher (Bridge Only)
=========================================================
Runs every module of the RouteX system from one place without modifying any
team member's source code.

Usage (interactive menu):
    python run_demo.py

Usage (direct CLI commands):
    python run_demo.py a                                  # Model A: verify matrices + open Dokki map in SUMO-GUI
    python run_demo.py a --no-gui                         # Model A: read-only matrix verification only (no GUI)
    python run_demo.py s0 --route 1 --scenarios S4 --gui  # Scenario 0: baseline reference run (visual SUMO-GUI)
    python run_demo.py b                                  # Model B: live estimation (Real vs Estimated + Error %)
    python run_demo.py b --mask-pct 20 --seed 42 --rows 12
    python run_demo.py c --route 1 --scenarios S4 --gui   # Model C only (visual SUMO-GUI)
    python run_demo.py d --route 1 --scenarios S4 --gui   # Model D only: baseline + signal priority (visual SUMO-GUI)
    python run_demo.py cd --route 1 --scenarios S4 --gui  # Integrated Model C + D (visual SUMO-GUI)
    python run_demo.py cd --route 2 --scenarios S5 --v5 --gui  # RouteX v5 variant (visual SUMO-GUI)

Notes:
- Omit --gui to run fast headless SUMO (exact benchmark mode).
- Add --delay 40 with --gui to slow SUMO-GUI for easier viewing during presentations.
"""
from __future__ import annotations

import argparse
import contextlib
import csv
import hashlib
import io
import os
import shutil
import subprocess
import sys
import time
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent
DOKKI_SUMO = ROOT / "dokki_sumo"
SCENARIO0_SRC = DOKKI_SUMO / "experiments" / "scenario_0" / "src"
MODEL_A_MATRICES = ROOT / "model_A" / "matrices"
MODEL_B_SRC = ROOT / "model_B" / "src"
MODEL_B_INPUTS = ROOT / "model_B" / "inputs"
MODEL_B_RESULTS = ROOT / "model_B" / "results"
MODEL_C_SRC = ROOT / "model_C" / "src"
MODEL_C_CFG = ROOT / "model_C" / "config"
MODEL_D_DIR = ROOT / "model_D"
MODEL_D_SRC = MODEL_D_DIR / "src"
MODEL_D_CFG = MODEL_D_DIR / "config"
MODEL_CD_DIR = ROOT / "model_C_and_D_integration"
DEMO_VISUALS = ROOT / "dokki_sumo" / "simulation" / "backgroundvisual"
VIEW_SETTINGS = DEMO_VISUALS / "routex_gui.viewsettings.xml"
FALLBACK_VIEW_SETTINGS = DOKKI_SUMO / "simulation" / "routex.viewsettings.xml"
HOSPITALS_ADD = DOKKI_SUMO / "simulation" / "hospitals.add.xml"
TLS_ICONS_DIR = DOKKI_SUMO / "simulation" / "icons"
TLS_ICON_GREEN = str(TLS_ICONS_DIR / "traffic_green.png")
TLS_ICON_YELLOW = str(TLS_ICONS_DIR / "traffic_yellow.png")
TLS_ICON_RED = str(TLS_ICONS_DIR / "traffic_red.png")

# Realistic multi-color palette for ordinary cars in SUMO-GUI (purely visual)
CAR_PALETTE = (
    (45, 90, 155, 255),    # navy blue
    (215, 220, 226, 255),  # silver
    (72, 78, 86, 255),     # charcoal
    (175, 42, 48, 255),    # burgundy
    (46, 125, 92, 255),    # forest green
    (210, 185, 145, 255),  # champagne / sand
    (66, 133, 180, 255),   # steel blue
    (242, 244, 247, 255),  # pearl white
    (186, 104, 48, 255),   # copper / bronze
    (112, 128, 144, 255),  # slate
    (212, 165, 55, 255),   # taxi gold
)


def _car_color(veh_id: str) -> tuple[int, int, int, int]:
    digest = int(hashlib.md5(veh_id.encode("utf-8")).hexdigest()[:8], 16)
    return CAR_PALETTE[digest % len(CAR_PALETTE)]


# Official Seed 1 Scenario 0 reference travel times (Paper Table 9)
PAPER_SCENARIO0_TT = {
    ("1", "S1"): 325, ("1", "S2"): 962, ("1", "S3"): 1582,
    ("1", "S4"): 1283, ("1", "S5"): 508, ("1", "S6"): 542,
    ("2", "S1"): 288, ("2", "S2"): 287, ("2", "S3"): 284,
    ("2", "S4"): 552, ("2", "S5"): 398, ("2", "S6"): 421,
}


class _QuietFilter(io.TextIOBase):
    """Suppress verbose SUMO/TraCI progress chatter while keeping critical errors."""

    def __init__(self, real_stream):
        self._real = real_stream

    def write(self, s):
        return len(s)

    def flush(self):
        pass


@contextlib.contextmanager
def quiet_simulation_logs():
    """Silence noisy intermediate simulation logs so only the clean results table prints."""
    old_out, old_err = sys.stdout, sys.stderr
    sys.stdout = _QuietFilter(old_out)
    sys.stderr = _QuietFilter(old_err)
    try:
        yield
    finally:
        sys.stdout, sys.stderr = old_out, old_err


def _f(val, default=0.0):
    try:
        return float(val)
    except (TypeError, ValueError):
        return default


def _i(val, default=0):
    try:
        return int(round(float(val)))
    except (TypeError, ValueError):
        return default


def print_simulation_report(arm_label: str, route: str, output_dir: Path, requested_scenarios: str = "") -> None:
    """Print a clean, publication-grade terminal summary matching Chapter 4 of the paper."""
    summary_csv = output_dir / "all_scenarios_summary.csv"
    rows = []
    if summary_csv.exists():
        with summary_csv.open(encoding="utf-8-sig") as f:
            rows = list(csv.DictReader(f))
    elif output_dir.exists():
        # Fallback if a multi-scenario batch was closed early: load any finished scenario_summary.csv
        for sub_csv in sorted(output_dir.glob("S*/scenario_summary.csv")):
            with sub_csv.open(encoding="utf-8-sig") as f:
                rows.extend(list(csv.DictReader(f)))
    if not rows:
        print(f"No completed scenario results found in {output_dir}")
        return

    # Keep only explicitly requested scenarios (e.g. hide Route 1's mandatory S2 setup when user asked for S4)
    if requested_scenarios:
        req_set = {s.strip().upper() for s in requested_scenarios.split(",") if s.strip()}
        filtered = [r for r in rows if r.get("scenario_id", "").upper() in req_set]
        if filtered:
            rows = filtered

    order = {"S1": 1, "S2": 2, "S3": 3, "S4": 4, "S5": 5, "S6": 6}
    rows.sort(key=lambda r: order.get(r.get("scenario_id", ""), 99))

    has_d = any(r.get("model_d_controller_on") not in (None, "", "0") for r in rows) or (
        "Model D" in arm_label or "C + D" in arm_label
    )
    has_c = ("Model C" in arm_label or "C + D" in arm_label)
    has_cd = ("C + D" in arm_label)

    route_name = "Route 1 (181 -> hospital_168)" if route == "1" else "Route 2 (4 -> hospital_95)"
    print("\n" + "=" * 96)
    print(f"  RouteX Results — {arm_label} | {route_name}")
    print("=" * 96)

    # 1) Main Trip & Performance Table
    hdr = (
        f"{'Scn':<4} {'Condition':<20} {'Travel(s)':>9} {'Base S0':>8} {'Saved':>7} {'Red.%':>7} "
        f"{'Wait(s)':>8} {'Dist(m)':>8} {'Arr(s)':>7}"
    )
    if has_c:
        hdr += f" {'Reroutes':>8}"
    if has_d:
        hdr += f" {'RedWait':>8} {'Act/Mod':>8}"
    if has_cd:
        hdr += f" {'Guard':>6}"
    print(hdr)
    print("-" * len(hdr))

    tot_tt = 0.0
    tot_base = 0.0
    for r in rows:
        sid = r.get("scenario_id", "")
        cond = r.get("scenario", r.get("scenario_name", ""))
        tt = _f(r.get("ambulance_travel_time_s"))
        base_tt = PAPER_SCENARIO0_TT.get((route, sid), 0)
        saved = (base_tt - tt) if base_tt > 0 else 0.0
        pct = (saved / base_tt * 100.0) if base_tt > 0 else 0.0
        wait = _f(r.get("ambulance_waiting_time_s"))
        dist = _f(r.get("ambulance_distance_m"))
        arr_t = _f(r.get("ambulance_arrival_s"))
        tot_tt += tt
        tot_base += base_tt

        line = (
            f"{sid:<4} {cond:<20} {tt:>9.1f} {base_tt:>8.0f} {saved:>+7.1f} {pct:>6.1f}% "
            f"{wait:>8.1f} {dist:>8.1f} {arr_t:>7.1f}"
        )
        if has_c:
            reroutes = _i(r.get("route_update_count"))
            line += f" {reroutes:>8d}"
        if has_d:
            sig_wait = _f(r.get("model_d_ambulance_signal_wait_s"))
            acts = _i(r.get("model_d_priority_activations"))
            mods = _i(r.get("model_d_priority_actions"))
            line += f" {sig_wait:>8.1f} {f'{acts}/{mods}':>8}"
        if has_cd:
            guards = _i(r.get("c_d_guard_holds"))
            line += f" {guards:>6d}"
        print(line)

    if len(rows) > 1 and tot_base > 0:
        tot_saved = tot_base - tot_tt
        tot_pct = tot_saved / tot_base * 100.0
        print("-" * len(hdr))
        print(
            f"{'TOT':<4} {'All run cases':<20} {tot_tt:>9.1f} {tot_base:>8.0f} "
            f"{tot_saved:>+7.1f} {tot_pct:>6.1f}%"
        )

    # 2) Ordinary Traffic & Safety Table
    print("\n  Ordinary Traffic & Safety:")
    print(f"  {'Scn':<4} {'Completed':<10} {'Amb Collisions':>14} {'Traffic Arrived':>17} {'Traffic Mean Wait(s)':>22} {'Traffic TimeLoss(s)':>20}")
    print("  " + "-" * 92)
    for r in rows:
        sid = r.get("scenario_id", "")
        comp = str(r.get("ambulance_completed", ""))
        coll = _i(r.get("ambulance_collision_count"))
        t_arr = _i(r.get("traffic_completed", r.get("traffic_arrived_by_ambulance_stop")))
        t_unf = _i(r.get("traffic_unfinished", r.get("traffic_not_arrived_by_ambulance_stop")))
        t_dem = t_arr + t_unf
        t_wait = _f(r.get("traffic_average_waiting_s"))
        t_loss = _f(r.get("traffic_average_time_loss_s"))
        arr_str = f"{t_arr}/{t_dem}" if t_dem > 0 else str(t_arr)
        print(f"  {sid:<4} {comp:<10} {coll:>14d} {arr_str:>17} {t_wait:>22.2f} {t_loss:>20.2f}")

    # 3) Rerouting Events (Model C / C + D)
    if has_c:
        reroute_rows = []
        for r in rows:
            sid, cond = r.get("scenario_id", ""), r.get("scenario", r.get("scenario_name", ""))
            ev_file = output_dir / f"{sid}_{cond}" / "model_c_reroute_events.csv"
            if ev_file.exists():
                with ev_file.open(encoding="utf-8-sig") as f:
                    for ev in csv.DictReader(f):
                        if ev.get("simulation_time_s") not in ("", None):
                            reroute_rows.append(ev)
        if reroute_rows:
            print("\n  Model C Rerouting Events:")
            print(f"  {'Scn':<4} {'Time(s)':>8} {'Edge':<15} {'Reason':<20} {'Old->New Est(s)':>18} {'Result':<10}")
            print("  " + "-" * 80)
            for ev in reroute_rows:
                old_e = ev.get("current_route_estimate_s", "") or "blocked"
                new_e = ev.get("predicted_time_s", "")
                est_str = f"{old_e} -> {new_e}"
                print(
                    f"  {ev.get('scenario_id',''):<4} {_f(ev.get('simulation_time_s')):>8.0f} "
                    f"{ev.get('current_edge',''):<15} {ev.get('trigger_reason',''):<20} "
                    f"{est_str:>18} {ev.get('result',''):<10}"
                )

    # 4) Signalized Intersections & ETA Accuracy (Model D / C + D)
    if has_d:
        inter_rows = []
        eta_by_passage = defaultdict(list)
        for r in rows:
            sid, cond = r.get("scenario_id", ""), r.get("scenario", r.get("scenario_name", ""))
            sdir = output_dir / f"{sid}_{cond}"
            ifile = sdir / "model_d_intersection_analysis.csv"
            if ifile.exists():
                with ifile.open(encoding="utf-8-sig") as f:
                    inter_rows.extend(list(csv.DictReader(f)))
            efile = sdir / "model_d_eta_records.csv"
            if efile.exists():
                with efile.open(encoding="utf-8-sig") as f:
                    for er in csv.DictReader(f):
                        if er.get("actual_arrival_time_s") not in ("", None):
                            key = (er["scenario_id"], er["traffic_light_id"], er["approach_edge"])
                            eta_by_passage[key].append((float(er["simulation_time_s"]), abs(float(er["eta_error_s"]))))

        if inter_rows:
            print("\n  Signalized Intersection Details & ETA Accuracy (Model D):")
            print(
                f"  {'Scn':<4} {'TLS':<5} {'Approach Edge':<15} {'Act':>4} {'Cut/Ext':>8} "
                f"{'RedWait':>8} {'Stop(s)':>8} {'Arr(s)':>7} {'1st ETA Err':>12} {'Final Err':>10}"
            )
            print("  " + "-" * 90)
            first_errs, final_errs = [], []
            for ir in inter_rows:
                key = (ir.get("scenario_id", ""), ir.get("traffic_light_id", ""), ir.get("approach_edge", ""))
                pts = sorted(eta_by_passage.get(key, []))
                f_err = f"{pts[0][1]:.2f}s" if pts else "-"
                l_err = f"{pts[-1][1]:.2f}s" if pts else "-"
                if pts:
                    first_errs.append(pts[0][1])
                    final_errs.append(pts[-1][1])
                cut = _i(ir.get("early_green_truncations"))
                ext = _i(ir.get("green_extensions"))
                arr = ir.get("actual_arrival_time_s", "") or "-"
                print(
                    f"  {key[0]:<4} {key[1]:<5} {key[2]:<15} {_i(ir.get('priority_activations')):>4d} "
                    f"{f'{cut}/{ext}':>8} {_f(ir.get('ambulance_signal_wait_s')):>8.1f} "
                    f"{_f(ir.get('ambulance_stopped_on_approach_s')):>8.1f} {arr:>7} {f_err:>12} {l_err:>10}"
                )
            if first_errs:
                print(
                    f"  ETA Summary ({len(first_errs)} verified passages): "
                    f"First ETA MAE = {sum(first_errs)/len(first_errs):.2f} s | "
                    f"Final ETA MAE = {sum(final_errs)/len(final_errs):.2f} s | "
                    f"Largest Final Error = {max(final_errs):.2f} s"
                )

    print("=" * 96 + "\n")


def find_sumo_binary(gui: bool) -> str:
    """Locate sumo or sumo-gui from SUMO_HOME, PATH, or default Windows install."""
    exe_name = ("sumo-gui.exe" if gui else "sumo.exe") if os.name == "nt" else ("sumo-gui" if gui else "sumo")
    home = os.environ.get("SUMO_HOME")
    if home:
        candidate = Path(home) / "bin" / exe_name
        if candidate.exists():
            return str(candidate)
    found = shutil.which("sumo-gui" if gui else "sumo")
    if found:
        return found
    for fallback in (
        Path(r"C:\Program Files (x86)\SUMO\bin") / exe_name,
        Path(r"C:\Program Files\SUMO\bin") / exe_name,
        Path(r"C:\Program Files (x86)\Eclipse\Sumo\bin") / exe_name,
        Path(r"C:\Program Files\Eclipse\Sumo\bin") / exe_name,
    ):
        if fallback.exists():
            return str(fallback)
    raise FileNotFoundError(
        f"Could not locate {exe_name}. Install SUMO 1.28.0 or set SUMO_HOME."
    )


def install_gui_traci_hook(
    delay_ms: int = 80,
    warmup_delay_ms: int = 30,
    follow_ambulance: bool = True,
    zoom: float = 1100.0,
    ambulance_id: str = "ambulance_1",
    headless_s2_setup: bool = False,
) -> None:
    """Wrap traci.start & traci.simulationStep in memory for SUMO-GUI presentation mode.

    - Loads the georeferenced Dokki OpenStreetMap background, real-world 2D vehicle
      shapes, hospital icons, and multi-colored ordinary cars (zero physics impact).
    - Warm-up (before ambulance spawns): runs at `warmup_delay_ms` (default 30 ms) so
      you can smoothly explore the Dokki map manually before deployment.
    - On ambulance deployment: automatically locks SUMO-GUI onto `ambulance_1`
      (`trackVehicle` + `setZoom`), pulses its visual highlight, and paces steps at
      `delay_ms` (default 80 ms).
    - Leaves all team-member source files completely untouched.
    """
    import traci  # noqa: PLC0415

    if getattr(traci.start, "_routex_gui_wrapped", False):
        return

    orig_start = traci.start
    orig_step = traci.simulationStep
    state = {
        "is_gui": False,
        "tracked": False,
        "active": False,
        "colored": set(),
        "pulse": 0,
        "tls_pois": None,
        "tls_last_img": {},
    }
    active_vs = VIEW_SETTINGS if VIEW_SETTINGS.exists() else FALLBACK_VIEW_SETTINGS
    headless_sumo = find_sumo_binary(gui=False) if headless_s2_setup else ""

    def _build_tls_poi_map():
        """Match every visual_tls_<tls>_<edge> POI to its live SUMO link indices."""
        poi_map = []
        try:
            poi_ids = traci.poi.getIDList()
            tls_ids = set(traci.trafficlight.getIDList())
        except Exception:
            return poi_map
        links_cache = {}
        for pid in poi_ids:
            if not pid.startswith("visual_tls_"):
                continue
            parts = pid.split("_", 3)
            if len(parts) < 4:
                continue
            tls_id, edge_part = parts[2], parts[3]
            if tls_id not in tls_ids:
                continue
            # Strip optional trailing lane suffix (e.g. _0) if present
            edge_id = edge_part.rsplit("_", 1)[0] if edge_part.endswith("_0") else edge_part
            if tls_id not in links_cache:
                links_cache[tls_id] = traci.trafficlight.getControlledLinks(tls_id)
            indices = []
            for idx, group in enumerate(links_cache[tls_id]):
                for link in group:
                    in_edge = link[0].rsplit("_", 1)[0]
                    if in_edge == edge_id:
                        indices.append(idx)
                        break
            if indices:
                poi_map.append((pid, tls_id, tuple(indices)))
        return poi_map

    def _update_tls_icons():
        if state["tls_pois"] is None:
            state["tls_pois"] = _build_tls_poi_map()
        if not state["tls_pois"]:
            return
        tls_states = {}
        last_img = state["tls_last_img"]
        for pid, tls_id, indices in state["tls_pois"]:
            if tls_id not in tls_states:
                try:
                    tls_states[tls_id] = traci.trafficlight.getRedYellowGreenState(tls_id)
                except Exception:
                    tls_states[tls_id] = ""
            st = tls_states[tls_id]
            chars = [st[i] for i in indices if i < len(st)]
            if not chars:
                continue
            if any(c in ("G", "g") for c in chars):
                img = TLS_ICON_GREEN
            elif any(c in ("Y", "y") for c in chars):
                img = TLS_ICON_YELLOW
            else:
                img = TLS_ICON_RED
            if last_img.get(pid) != img:
                try:
                    traci.poi.setImageFile(pid, img)
                    last_img[pid] = img
                except Exception:
                    pass

    def _wrapped_start(cmd, *args, **kwargs):
        cmd = list(cmd)
        # On Route 1, run the mandatory S2 setup silently headless when the user asked for another scenario
        if headless_s2_setup and headless_sumo and any("S2_moderate" in str(tok) for tok in cmd):
            cmd[0] = headless_sumo
        is_gui = bool(cmd and "sumo-gui" in Path(cmd[0]).name.lower())
        state["is_gui"] = is_gui
        state["tracked"] = False
        state["active"] = False
        state["colored"] = set()
        state["pulse"] = 0
        state["tls_pois"] = None
        state["tls_last_img"] = {}
        if is_gui:
            if "--start" not in cmd:
                cmd.append("--start")
            if "--quit-on-end" not in cmd:
                cmd.append("--quit-on-end")
            if "--delay" not in cmd:
                cmd.extend(["--delay", "0"])  # pacing handled dynamically in _wrapped_step
            if active_vs.exists() and "--gui-settings-file" not in cmd:
                cmd.extend(["--gui-settings-file", str(active_vs)])
            # Include visual-only Dokki hospital icons if not already in -a
            if HOSPITALS_ADD.exists():
                for idx, tok in enumerate(cmd):
                    if tok in ("-a", "--additional-files") and idx + 1 < len(cmd):
                        if "hospitals.add.xml" not in cmd[idx + 1]:
                            cmd[idx + 1] = f"{cmd[idx + 1]},{HOSPITALS_ADD}"
                        break
        return orig_start(cmd, *args, **kwargs)

    def _wrapped_step(*args, **kwargs):
        res = orig_step(*args, **kwargs)
        if not state["is_gui"]:
            return res
        try:
            vehs = traci.vehicle.getIDList()
        except Exception:
            vehs = ()

        # Sync dynamic roadside traffic-light icons with real SUMO signal states
        _update_tls_icons()

        # Assign realistic multi-color palette to ordinary cars (purely visual)
        colored = state["colored"]
        for vid in vehs:
            if vid != ambulance_id and vid not in colored:
                try:
                    traci.vehicle.setColor(vid, _car_color(vid))
                except Exception:
                    pass
                colored.add(vid)

        in_sim = ambulance_id in vehs
        if in_sim:
            # Subtle white / emergency-red visual pulse so ambulance stands out clearly
            state["pulse"] += 1
            try:
                amb_col = (255, 255, 255, 255) if (state["pulse"] % 2 == 0) else (255, 90, 90, 255)
                traci.vehicle.setColor(ambulance_id, amb_col)
            except Exception:
                pass

        if in_sim and not state["tracked"]:
            state["tracked"] = True
            state["active"] = True
            if follow_ambulance:
                try:
                    views = traci.gui.getIDList()
                    view_id = views[0] if views else traci.gui.DEFAULT_VIEW
                    traci.gui.trackVehicle(view_id, ambulance_id)
                    if zoom > 0:
                        traci.gui.setZoom(view_id, float(zoom))
                except Exception:
                    pass
        elif not in_sim and state["tracked"]:
            state["active"] = False

        step_delay = delay_ms if state["active"] else warmup_delay_ms
        if step_delay > 0:
            time.sleep(step_delay / 1000.0)
        return res

    _wrapped_start._routex_gui_wrapped = True
    traci.start = _wrapped_start
    traci.simulationStep = _wrapped_step


# =============================================================================
# Model A — Dokki Road Network Map & Matrix Verification (Read-Only)
# =============================================================================
def verify_model_a_matrices() -> dict:
    """Validate Model A index CSVs and committed matrices strictly read-only."""
    import math  # noqa: PLC0415
    import networkx as nx  # noqa: PLC0415
    import numpy as np  # noqa: PLC0415
    import scipy.sparse as sparse  # noqa: PLC0415

    def _read_csv(name: str) -> list[dict[str, str]]:
        with (MODEL_A_MATRICES / name).open("r", newline="", encoding="utf-8-sig") as fh:
            return list(csv.DictReader(fh))

    node_rows = _read_csv("Node_Index.csv")
    edge_rows = _read_csv("Edge_Index.csv")
    n, m = len(node_rows), len(edge_rows)
    assert n > 0 and m > 0, "Empty network"

    node_ids = [int(r["node_id"]) for r in node_rows]
    assert len(set(node_ids)) == n, "Duplicate node ID"
    assert [int(r["node_index_0based"]) for r in node_rows] == list(range(n)), "Node ordering broken"
    node_to_index = {node_id: i for i, node_id in enumerate(node_ids)}

    keys = [(int(r["u_node_id"]), int(r["v_node_id"]), int(r["key"])) for r in edge_rows]
    assert len(set(keys)) == m, "Duplicate (u,v,key) edge"
    assert [int(r["edge_index_0based"]) for r in edge_rows] == list(range(m)), "Edge ordering broken"

    src, dst, frows = [], [], []
    G = nx.MultiDiGraph()
    G.add_nodes_from(range(n))
    for j, (r, (u, v, _key)) in enumerate(zip(edge_rows, keys)):
        assert u in node_to_index and v in node_to_index, f"Edge {j} has unknown endpoint"
        assert u != v, f"Edge {j} is a self-loop"
        ui, vi = node_to_index[u], node_to_index[v]
        assert int(r["source_node_index_0based"]) == ui
        assert int(r["target_node_index_0based"]) == vi
        src.append(ui)
        dst.append(vi)

        length = float(r["length_m"])
        speed = float(r["reference_speed_kph"])
        assert math.isfinite(length) and length > 0, f"Invalid length in edge {j}"
        assert math.isfinite(speed) and speed > 0, f"Invalid speed in edge {j}"
        exact_t = 3.6 * length / speed
        assert abs(exact_t - float(r["free_flow_s_precise"])) < 1e-9
        assert abs(exact_t - float(r["workbook_free_flow_s_rounded"])) <= 0.00500001

        raw_lane = r["lanes_numeric"].strip()
        lane = float(raw_lane) if raw_lane else float("nan")
        if raw_lane:
            assert math.isfinite(lane) and lane >= 1 and lane.is_integer()
        frows.append((length, lane, speed, exact_t))
        G.add_edge(ui, vi, key=j, weight=exact_t)

    src_arr, dst_arr = np.asarray(src), np.asarray(dst)
    F = np.asarray(frows, dtype=np.float64)
    assert np.all(np.isfinite(F)), "Road feature matrix contains unresolved or invalid entries"
    assert np.all(F[:, 1] >= 1), "Invalid lane count"

    # Binary directed adjacency (n x n) and signed incidence (n x m: -1 tail, +1 head)
    A = sparse.coo_matrix((np.ones(m, dtype=np.int8), (src_arr, dst_arr)), shape=(n, n)).tocsr()
    A.data[:] = 1
    A.eliminate_zeros()

    edge_indices = np.arange(m)
    B = sparse.coo_matrix(
        (
            np.concatenate((-np.ones(m, dtype=np.int8), np.ones(m, dtype=np.int8))),
            (np.concatenate((src_arr, dst_arr)), np.concatenate((edge_indices, edge_indices))),
        ),
        shape=(n, m),
    ).tocsr()

    assert A.shape == (n, n) and B.shape == (n, m) and F.shape == (m, 4)
    assert A.nnz == len(set(zip(src, dst)))
    assert set(np.unique(A.data)) == {1}
    assert B.nnz == 2 * m, "Each edge must have exactly two incidence entries"
    assert np.all(B.getnnz(axis=0) == 2)
    assert np.all(np.asarray(B.sum(axis=0)) == 0)

    # Graph vs. matrix consistency & Dijkstra flow-conservation check (B x = b)
    assert G.number_of_nodes() == n and G.number_of_edges() == m
    weak = nx.number_weakly_connected_components(G)
    strong = nx.number_strongly_connected_components(G)
    rank = int(np.linalg.matrix_rank(B.toarray().astype(np.float64)))
    assert rank == n - weak, "Incidence matrix rank disagrees with weak connectivity"

    source = node_to_index[node_ids[0]]
    distances, paths = nx.single_source_dijkstra(G, source=source, weight="weight")
    target = max(distances, key=lambda i: distances[i])
    path = paths[target]
    x = np.zeros(m, dtype=np.int8)
    for ui, vi in zip(path[:-1], path[1:]):
        best_edge = min(G[ui][vi], key=lambda k: G[ui][vi][k]["weight"])
        x[best_edge] = 1
    b = np.zeros(n, dtype=np.int64)
    b[source] = -1
    b[target] = +1
    assert np.array_equal(B @ x, b), "Route fails node-flow conservation"
    assert np.isclose(float(F[:, 3] @ x), distances[target], rtol=0, atol=1e-9)

    # Read-only consistency check against committed matrix files on disk (never writes)
    a_disk = sparse.load_npz(MODEL_A_MATRICES / "A_adjacency_sparse.npz")
    b_disk = sparse.load_npz(MODEL_A_MATRICES / "B_incidence_sparse.npz")
    f_disk = np.load(MODEL_A_MATRICES / "F_features_numeric.npy")
    assert (A != a_disk).nnz == 0, "Committed A_adjacency_sparse.npz differs from CSV rebuild"
    assert (B != b_disk).nnz == 0, "Committed B_incidence_sparse.npz differs from CSV rebuild"
    assert np.allclose(F, f_disk, equal_nan=True), "Committed F_features_numeric.npy differs from CSV rebuild"

    summary = {
        "nodes": n,
        "directed_edges": m,
        "A_shape": A.shape,
        "A_nnz": int(A.nnz),
        "B_shape": B.shape,
        "B_nnz": int(B.nnz),
        "F_shape": F.shape,
        "weak_components": weak,
        "strong_components": strong,
        "incidence_rank": rank,
        "route_origin": node_ids[source],
        "route_dest": node_ids[target],
        "route_edges": int(x.sum()),
        "route_free_flow_s": float(F[:, 3] @ x),
    }

    print("\n" + "=" * 78)
    print("  Model A — Dokki Road-Network Matrices Verification (Read-Only)")
    print("=" * 78)
    print(f"  Network Graph       : {n} nodes | {m} directed edges")
    print(f"  Adjacency Matrix A  : shape {A.shape[0]}x{A.shape[1]} | nnz = {A.nnz} (binary CSR, matches disk)")
    print(f"  Incidence Matrix B  : shape {B.shape[0]}x{B.shape[1]} | nnz = {B.nnz} (rank = {rank}, matches disk)")
    print(f"  Feature Matrix F    : shape {F.shape[0]}x{F.shape[1]} (length, lanes, speed, free_flow_s; matches disk)")
    print(f"  Connectivity        : {weak} weak component(s) | {strong} strong component(s)")
    print(
        f"  Flow Test (B x = b) : PASS (node {summary['route_origin']} -> {summary['route_dest']}, "
        f"{summary['route_edges']} edges, {summary['route_free_flow_s']:.2f} s free-flow)"
    )
    print("  Disk Artifacts      : Verified read-only (0 files modified or created)")
    print("=" * 78)
    return summary


def build_model_a_sumo_cmd() -> list[str]:
    """Build the SUMO-GUI command for Model A using the latest RouteX visuals."""
    sumo_bin = find_sumo_binary(gui=True)
    sim_dir = DOKKI_SUMO / "simulation"
    cfg = sim_dir / "dokki_visual.sumocfg"
    active_vs = VIEW_SETTINGS if VIEW_SETTINGS.exists() else FALLBACK_VIEW_SETTINGS
    add_files = [
        str(p) for p in (sim_dir / "traffic_lights.add.xml", HOSPITALS_ADD) if p.exists()
    ]
    cmd = [
        sumo_bin,
        "-c", str(cfg),
        "--start",
        "--quit-on-end",
        "--delay", "0",
    ]
    if active_vs.exists():
        cmd.extend(["--gui-settings-file", str(active_vs)])
    if add_files:
        cmd.extend(["--additional-files", ",".join(add_files)])
    return cmd


def run_model_a(verify_only: bool = False, delay_ms: int = 30) -> None:
    verify_model_a_matrices()
    if verify_only:
        return

    import traci  # noqa: PLC0415

    cmd = build_model_a_sumo_cmd()
    install_gui_traci_hook(
        delay_ms=delay_ms,
        warmup_delay_ms=delay_ms,
        follow_ambulance=False,
    )
    print("\n=== Model A: Launching Dokki Visual Map in SUMO-GUI (Latest RouteX Visuals) ===", flush=True)
    try:
        traci.start(cmd)
        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()
    except (KeyboardInterrupt, traci.exceptions.FatalTraCIError):
        pass
    finally:
        with contextlib.suppress(Exception):
            traci.close()


def _needs_headless_s2(route: str, scenarios: str) -> bool:
    """True when Route 1 was asked for specific scenario(s) that do not include S2."""
    if route != "1" or not scenarios.strip():
        return False
    req = {s.strip().upper() for s in scenarios.split(",") if s.strip()}
    return bool(req) and "S2" not in req


# =============================================================================
# Scenario 0 — Baseline Reference Run (Preset Route, Normal Signals)
# =============================================================================
def run_scenario_0(route: str, scenarios: str, seed: int, gui: bool, delay_ms: int, output_tag: str, follow: bool = True, zoom: float = 1100.0) -> None:
    sumo_bin = find_sumo_binary(gui)
    if gui:
        install_gui_traci_hook(
            delay_ms=delay_ms, follow_ambulance=follow, zoom=zoom,
            headless_s2_setup=_needs_headless_s2(route, scenarios),
        )

    sys.path.insert(0, str(SCENARIO0_SRC))
    mod_name = "run_scenarios" if route == "1" else "run_scenarios_pair2"
    mod = __import__(mod_name)
    mod.SUMO = sumo_bin

    tag = output_tag or f"demo_scenario_0_route_{route}"
    argv = [
        str(SCENARIO0_SRC / f"{mod_name}.py"),
        "--seed", str(seed),
        "--output-tag", tag,
    ]
    if route == "1":
        argv += ["--origin", "181", "--destination", "hospital_168"]
    else:
        argv += ["--origin", "4", "--destination", "hospital_95", "--overwrite"]
    if scenarios:
        argv += ["--scenarios", scenarios]
    sys.argv = argv
    print(f"\nRunning Scenario 0 (Baseline) | Route {route} | Scenarios: {scenarios or 'S1-S6'} | Seed: {seed} ...", flush=True)
    out_dir = DOKKI_SUMO / "experiments" / "scenario_0" / "outputs" / tag
    try:
        with quiet_simulation_logs():
            mod.main()
    except Exception as exc:
        print(f"\nSimulation stopped early ({type(exc).__name__}: {exc})")
    finally:
        print_simulation_report("Scenario 0 (Baseline)", route, out_dir, scenarios)


# =============================================================================
# Model B — Live Edge Travel-Time Estimation (Real vs. Estimated + Error %)
# =============================================================================
def run_model_b(mask_pct: int = 20, seed: int = 42, sample_rows: int = 12, edge_id: str = "") -> None:
    import numpy as np  # noqa: PLC0415
    import pandas as pd  # noqa: PLC0415

    sys.path.insert(0, str(MODEL_B_SRC))
    from model_b_estimator import ModelB, build_similarity, metrics  # noqa: PLC0415

    bins_path = MODEL_B_INPUTS / "Model_B_edge_bins.csv.xls"
    mapping_path = MODEL_B_INPUTS / "edge_mapping.csv"
    df = pd.read_csv(bins_path, encoding="utf-8-sig")

    time_sets = sorted(df["time_set_id"].unique())
    bin_labels = (
        df.drop_duplicates("time_set_id")
        .set_index("time_set_id")["cairo_time_bin"]
        .to_dict()
    )
    unique = (
        df.sort_values(["edge_index", "time_set_id"])
        .drop_duplicates("edge_index")
        .sort_values("edge_index")
        .reset_index(drop=True)
    )
    n_edges = len(unique)
    n_bins = len(time_sets)
    t0 = unique["model_a_reference_time_s"].to_numpy(dtype=float)
    edge_ids = unique["edge_id"].astype(str).tolist()
    edges = unique[["edge_index", "u", "v", "key"]].copy()

    y = np.full((n_edges, n_bins), np.nan, dtype=float)
    w_obs = np.zeros((n_edges, n_bins), dtype=float)
    t_map = {ts: idx for idx, ts in enumerate(time_sets)}
    for r in df.itertuples():
        if int(r.observation_mask) == 1 and pd.notna(r.matched_estimate_s):
            ei = int(r.edge_index)
            ti = t_map[r.time_set_id]
            y[ei, ti] = float(r.matched_estimate_s)
            w_obs[ei, ti] = 1.0

    sim = build_similarity(edges, edge_mapping_path=str(mapping_path))
    obs_roads = np.flatnonzero(w_obs.sum(axis=1) > 0)

    rng = np.random.default_rng(seed)
    n_mask = max(1, int(round(len(obs_roads) * (mask_pct / 100.0))))
    masked_roads = np.sort(rng.choice(obs_roads, size=n_mask, replace=False))
    if edge_id:
        if edge_id not in edge_ids:
            raise ValueError(f"Edge ID {edge_id!r} not found in Model A edges.")
        target_idx = edge_ids.index(edge_id)
        if w_obs[target_idx].sum() == 0:
            raise ValueError(f"Edge ID {edge_id!r} has no real TomTom observation to compare against.")
        if target_idx not in masked_roads:
            masked_roads = np.sort(np.append(masked_roads, target_idx))

    w_train = w_obs.copy()
    w_train[masked_roads, :] = 0.0
    eval_mask = np.zeros_like(w_obs, dtype=bool)
    eval_mask[masked_roads, :] = w_obs[masked_roads, :] > 0

    # Fit Model B live using the unmodified ModelB class (whole-road masking)
    model = ModelB(sim, n_edges=n_edges, n_bins=n_bins).fit(
        y, w_train, t0, alpha=1.0, beta=1.0, gamma=1.0
    )
    truth = y[eval_mask]
    pred = model.estimate_[eval_mask]
    m = metrics(truth, pred)

    print("\n" + "=" * 78)
    print("Model B — Live Travel-Time Estimation Demo (Real TomTom Data, Whole-Road Masking)")
    print("=" * 78)
    print(f"Network: {n_edges} directed edges x {n_bins} daily time bins ({int(w_obs.sum())} observed cells)")
    print(f"Masked for live test: {len(masked_roads)} roads ({mask_pct}%), {m['n']} held-out edge-bin cells (seed={seed})")
    print(f"Overall Held-Out Metrics ->  MAE: {m['MAE']:.2f} s  |  RMSE: {m['RMSE']:.2f} s  |  MAPE: {m['MAPE']:.2f}%")

    rows = []
    for ei in masked_roads:
        for ti in range(n_bins):
            if eval_mask[ei, ti]:
                real_v = y[ei, ti]
                est_v = model.estimate_[ei, ti]
                abs_err = abs(est_v - real_v)
                pct_err = (abs_err / real_v) * 100.0
                rows.append((edge_ids[ei], bin_labels[time_sets[ti]], real_v, est_v, abs_err, pct_err))

    if edge_id:
        display_rows = [r for r in rows if r[0] == edge_id]
    else:
        display_rows = rows[:sample_rows]

    print(f"\nSample Held-Out Roads (Real vs. Model B Estimated):")
    print(f"{'Edge ID':<10} {'Time Bin':<13} {'Real (s)':>10} {'Estimated (s)':>14} {'Abs Err (s)':>12} {'Error (%)':>10}")
    print("-" * 74)
    for eid, bname, rv, ev, ae, pe in display_rows:
        print(f"{eid:<10} {bname:<13} {rv:>10.2f} {ev:>14.2f} {ae:>12.2f} {pe:>9.2f}%")

    # Also show published SUMO held-out summary from archived results
    sumo_summary = MODEL_B_RESULTS / "global_coefficients_600s" / "Model_B_Global_Coefficient_Test_Summary.csv"
    if sumo_summary.exists():
        sdf = pd.read_csv(sumo_summary, encoding="utf-8-sig")
        print("\n" + "=" * 78)
        print("Model B — Archived SUMO Held-Out Validation Summary (S1-S3, Whole-Road Masking)")
        print("=" * 78)
        print(f"{'Scenario':<10} {'Condition':<10} {'Masked %':>9} {'MAE (s)':>10} {'RMSE (s)':>10} {'MAPE (%)':>10}")
        print("-" * 64)
        for r in sdf.itertuples():
            print(
                f"{r.scenario_id:<10} {r.traffic_condition:<10} "
                f"{r.missing_roads_percent_target:>8}% {r.mean_test_MAE_s:>10.2f} "
                f"{r.mean_test_RMSE_s:>10.2f} {r.mean_test_MAPE_percent:>9.2f}%"
            )


# =============================================================================
# Model C — Routing & Rerouting Only (v1plus_fair)
# =============================================================================
def run_model_c(route: str, scenarios: str, seed: int, gui: bool, delay_ms: int, output_tag: str, follow: bool = True, zoom: float = 1100.0) -> None:
    sumo_bin = find_sumo_binary(gui)
    if gui:
        install_gui_traci_hook(
            delay_ms=delay_ms, follow_ambulance=follow, zoom=zoom,
            headless_s2_setup=_needs_headless_s2(route, scenarios),
        )

    sys.path.insert(0, str(MODEL_C_SRC))
    sys.path.insert(0, str(SCENARIO0_SRC))

    tag = output_tag or f"demo_model_c_route_{route}"
    argv = [
        str(MODEL_C_SRC / "run_model_c_v1plus_fair.py"),
        "--route", route,
        "--seed", str(seed),
        "--sumo", sumo_bin,
        "--output-tag", tag,
    ]
    if scenarios:
        argv += ["--scenarios", scenarios]
    if route == "2":
        argv.append("--overwrite")
    sys.argv = argv

    import run_model_c_v1plus_fair as mc_launcher  # noqa: PLC0415

    mc_launcher.m.BASE_FILE = SCENARIO0_SRC / ("run_scenarios.py" if route == "1" else "run_scenarios_pair2.py")
    mc_launcher.m.CONFIG_FILE = MODEL_C_CFG / ("model_c_config_route1.json" if route == "1" else "model_c_config.json")
    print(f"\nRunning Model C (Dynamic Routing) | Route {route} | Scenarios: {scenarios or 'S1-S6'} | Seed: {seed} ...", flush=True)
    out_dir = DOKKI_SUMO / "experiments" / "scenario_0" / "outputs" / tag
    try:
        with quiet_simulation_logs():
            mc_launcher.m.main()
    except Exception as exc:
        print(f"\nSimulation stopped early ({type(exc).__name__}: {exc})")
    finally:
        print_simulation_report("Model C (Dynamic Routing)", route, out_dir, scenarios)


# =============================================================================
# Model D — Baseline Routing + ETA Signal Priority (skip_stopped)
# =============================================================================
def run_model_d(route: str, scenarios: str, seed: int, gui: bool, delay_ms: int, output_tag: str, controller_off: bool, follow: bool = True, zoom: float = 1100.0) -> None:
    sumo_bin = find_sumo_binary(gui)
    if gui:
        install_gui_traci_hook(
            delay_ms=delay_ms, follow_ambulance=follow, zoom=zoom,
            headless_s2_setup=_needs_headless_s2(route, scenarios),
        )

    sys.path.insert(0, str(SCENARIO0_SRC))
    sys.path.insert(0, str(MODEL_D_SRC))

    mod_name = "run_model_d_route1" if route == "1" else "run_model_d_route2"
    mod = __import__(mod_name)
    mod.base.SUMO = sumo_bin
    if route == "2" and hasattr(mod, "BASELINE_ROUTE2"):
        mod.BASELINE_ROUTE2 = DOKKI_SUMO / "experiments" / "scenario_0" / "outputs" / "final" / "route_2"

    tag = output_tag or f"demo_model_d_route_{route}"
    argv = [
        str(MODEL_D_SRC / f"{mod_name}.py"),
        "--seed", str(seed),
        "--output-tag", tag,
        "--config", str(MODEL_D_CFG / "model_d_config_skip_stopped.json"),
    ]
    if scenarios:
        argv += ["--scenarios", scenarios]
    if controller_off:
        argv.append("--controller-off")
    sys.argv = argv
    label = "Model D (Controller OFF)" if controller_off else "Model D (Signal Priority)"
    print(f"\nRunning {label} | Route {route} | Scenarios: {scenarios or 'S1-S6'} | Seed: {seed} ...", flush=True)
    out_dir = MODEL_D_DIR / "outputs" / tag
    try:
        with quiet_simulation_logs():
            mod.main()
    except Exception as exc:
        print(f"\nSimulation stopped early ({type(exc).__name__}: {exc})")
    finally:
        print_simulation_report(label, route, out_dir, scenarios)


# =============================================================================
# Model C + D Integration — Full RouteX System (Table 9 or RouteX v5)
# =============================================================================
def run_model_cd(route: str, scenarios: str, seed: int, gui: bool, delay_ms: int, output_tag: str, use_v5: bool, follow: bool = True, zoom: float = 1100.0) -> None:
    sumo_bin = find_sumo_binary(gui)
    if gui:
        install_gui_traci_hook(
            delay_ms=delay_ms, follow_ambulance=follow, zoom=zoom,
            headless_s2_setup=_needs_headless_s2(route, scenarios),
        )

    cd_src = MODEL_CD_DIR / "c_plus_d"
    v5_src = MODEL_CD_DIR / "routex_v5"
    for p in (v5_src, cd_src, MODEL_C_SRC, MODEL_D_SRC, SCENARIO0_SRC):
        sys.path.insert(0, str(p))

    tag = output_tag or f"demo_{'v5' if use_v5 else 'model_cd'}_route_{route}"
    argv = [
        str((v5_src / "cd_v5.py") if use_v5 else (cd_src / "run_model_c_d.py")),
        "--route", route,
        "--seed", str(seed),
        "--sumo", sumo_bin,
        "--model-d-config", str(MODEL_D_CFG / "model_d_config_skip_stopped.json"),
        "--output-tag", tag,
    ]
    if scenarios:
        argv += ["--scenarios", scenarios]
    if route == "2":
        argv.append("--overwrite")
    sys.argv = argv

    if use_v5:
        import cd_v5 as launcher  # noqa: PLC0415
        runner_mod = launcher.cd.c.m
    else:
        import run_model_c_d as launcher  # noqa: PLC0415
        runner_mod = launcher.c.m

    runner_mod.BASE_FILE = SCENARIO0_SRC / ("run_scenarios.py" if route == "1" else "run_scenarios_pair2.py")
    runner_mod.CONFIG_FILE = MODEL_C_CFG / ("model_c_config_route1.json" if route == "1" else "model_c_config.json")
    label = "RouteX v5 (C + D)" if use_v5 else "Model C + D (Integrated RouteX)"
    print(f"\nRunning {label} | Route {route} | Scenarios: {scenarios or 'S1-S6'} | Seed: {seed} ...", flush=True)
    out_dir = DOKKI_SUMO / "experiments" / "scenario_0" / "outputs" / tag
    try:
        with quiet_simulation_logs():
            runner_mod.main()
    except Exception as exc:
        print(f"\nSimulation stopped early ({type(exc).__name__}: {exc})")
    finally:
        print_simulation_report(label, route, out_dir, scenarios)


# =============================================================================
# Interactive Menu & CLI
# =============================================================================
def normalize_scenarios(raw: str, default: str = "") -> str:
    """Normalize scenario selection (case-insensitive; supports commas/spaces and 'all')."""
    text = raw.strip()
    if not text:
        return default
    if text.lower() == "all":
        return ""
    tokens = [tok.upper() for tok in text.replace(",", " ").split() if tok]
    return ",".join(tokens)


def interactive_menu() -> None:
    print("\n" + "=" * 60)
    print("  RouteX Presentation Launcher (Dokki, Greater Cairo)")
    print("=" * 60)
    print("  1) Model A    — Verify matrices & show Dokki map (SUMO-GUI)")
    print("  2) Scenario 0 — Baseline reference ambulance run (SUMO-GUI)")
    print("  3) Model B    — Live travel-time estimation (Real vs Est & Error %)")
    print("  4) Model C    — Dynamic routing only (SUMO-GUI)")
    print("  5) Model D    — Baseline route + signal priority (SUMO-GUI)")
    print("  6) Model C+D  — Full integrated RouteX system (SUMO-GUI)")
    print("  0) Exit")
    choice = input("\nSelect demo [1-6]: ").strip()
    if choice == "0" or not choice:
        return
    if choice == "1":
        run_model_a(verify_only=False)
    elif choice == "3":
        pct = input("Whole-road masking % [default 20]: ").strip() or "20"
        run_model_b(mask_pct=int(pct))
    elif choice in ("2", "4", "5", "6"):
        route = input("Route (1 or 2) [default 1]: ").strip() or "1"
        raw_scen = input("Scenario (s1, s2, s3, s4, s5, s6, or all) [default s4]: ").strip()
        scen = normalize_scenarios(raw_scen, default="S4")
        gui_ans = (input("Open visual SUMO-GUI? (y/n) [default y]: ").strip() or "y").lower()
        gui = gui_ans.startswith("y")
        delay = 80 if gui else 0
        if choice == "2":
            run_scenario_0(route, scen, seed=1, gui=gui, delay_ms=delay, output_tag="")
        elif choice == "4":
            run_model_c(route, scen, seed=1, gui=gui, delay_ms=delay, output_tag="")
        elif choice == "5":
            run_model_d(route, scen, seed=1, gui=gui, delay_ms=delay, output_tag="", controller_off=False)
        else:
            run_model_cd(route, scen, seed=1, gui=gui, delay_ms=delay, output_tag="", use_v5=False)
    else:
        print("Invalid selection.")


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="RouteX Unified Presentation & Demo Launcher")
    sub = ap.add_subparsers(dest="mode")

    pa = sub.add_parser("a", help="Model A: verify matrices and open Dokki SUMO-GUI map")
    pa.add_argument("--gui", action="store_true", help="Launch Dokki map in SUMO-GUI with latest visuals (default)")
    pa.add_argument("--no-gui", action="store_true", help="Read-only matrix verification only without opening SUMO-GUI")
    pa.add_argument("--verify-only", action="store_true", help="Alias for --no-gui: verify matrices without opening SUMO-GUI")
    pa.add_argument("--delay", type=int, default=30, help="SUMO-GUI step delay in ms for Model A visual map (default: 30)")

    pb = sub.add_parser("b", help="Model B: live estimation (Real vs Estimated + Error %%)")
    pb.add_argument("--mask-pct", type=int, default=20, help="Percentage of observed roads to mask (default: 20)")
    pb.add_argument("--seed", type=int, default=42, help="Random seed for road masking (default: 42)")
    pb.add_argument("--rows", type=int, default=12, help="Number of sample road-bin rows to display (default: 12)")
    pb.add_argument("--edge-id", default="", help="Optional specific edge_id (e.g. e0000) to inspect")

    for name, desc in (
        ("s0", "Scenario 0: baseline reference run (preset route, normal signals)"),
        ("c", "Model C: dynamic routing & rerouting only"),
        ("d", "Model D: baseline routing + signal priority"),
        ("cd", "Model C + D: full integrated RouteX system"),
    ):
        p = sub.add_parser(name, help=desc)
        p.add_argument("--route", choices=["1", "2"], default="1", help="Route 1 or Route 2 (default: 1)")
        p.add_argument("--scenarios", default="", help="Comma list e.g. S4 or S1,S4 (default: all six)")
        p.add_argument("--seed", type=int, default=1, help="SUMO random seed (default: 1)")
        p.add_argument("--gui", action="store_true", help="Run visually in SUMO-GUI")
        p.add_argument("--delay", type=int, default=80, help="SUMO-GUI step delay in ms after ambulance deploys (default: 80; warm-up is 30)")
        p.add_argument("--zoom", type=float, default=1100.0, help="SUMO-GUI zoom %% when auto-tracking ambulance (default: 1100)")
        p.add_argument("--no-follow", action="store_true", help="Disable automatic camera tracking on ambulance deployment")
        p.add_argument("--output-tag", default="", help="Optional output folder tag")
        if name == "d":
            p.add_argument("--controller-off", action="store_true", help="Disable signal priority (baseline check)")
        if name == "cd":
            p.add_argument("--v5", action="store_true", help="Run RouteX v5 variant instead of Table 9 C+D")
    return ap


def main() -> None:
    if len(sys.argv) == 1:
        interactive_menu()
        return
    args = build_parser().parse_args()
    if args.mode == "a":
        run_model_a(verify_only=(args.verify_only or args.no_gui), delay_ms=args.delay)
    elif args.mode == "s0":
        run_scenario_0(args.route, normalize_scenarios(args.scenarios), args.seed, args.gui, args.delay, args.output_tag, not args.no_follow, args.zoom)
    elif args.mode == "b":
        run_model_b(mask_pct=args.mask_pct, seed=args.seed, sample_rows=args.rows, edge_id=args.edge_id)
    elif args.mode == "c":
        run_model_c(args.route, normalize_scenarios(args.scenarios), args.seed, args.gui, args.delay, args.output_tag, not args.no_follow, args.zoom)
    elif args.mode == "d":
        run_model_d(args.route, normalize_scenarios(args.scenarios), args.seed, args.gui, args.delay, args.output_tag, args.controller_off, not args.no_follow, args.zoom)
    elif args.mode == "cd":
        run_model_cd(args.route, normalize_scenarios(args.scenarios), args.seed, args.gui, args.delay, args.output_tag, args.v5, not args.no_follow, args.zoom)


if __name__ == "__main__":
    main()
