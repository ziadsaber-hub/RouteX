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
    python run_demo.py a --verify-only                    # Model A: matrix verification only (no GUI)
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
import hashlib
import os
import shutil
import subprocess
import sys
import time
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
DEMO_VISUALS = ROOT / "demo_visuals"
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
                    t_now = float(traci.simulation.getTime())
                    print(
                        f"[GUI] {ambulance_id} deployed at t={t_now:.0f}s — "
                        f"tracking enabled (zoom={zoom:.0f}%, delay={delay_ms}ms)"
                    )
                except Exception as exc:
                    print(f"[GUI] Auto-track skipped ({exc})")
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
# Model A — Dokki Road Network Map & Matrix Verification
# =============================================================================
def run_model_a(verify_only: bool = False) -> None:
    print("\n=== Model A: Road-Network Matrices Verification ===")
    subprocess.run(
        [sys.executable, str(MODEL_A_MATRICES / "build_and_verify_matrices.py")],
        check=True,
    )
    if verify_only:
        return
    print("\n=== Model A: Launching Dokki Visual Map in SUMO-GUI ===")
    subprocess.run(
        [sys.executable, str(DOKKI_SUMO / "simulation" / "run_visual_stop.py")],
        check=True,
    )


# =============================================================================
# Scenario 0 — Baseline Reference Run (Preset Route, Normal Signals)
# =============================================================================
def run_scenario_0(route: str, scenarios: str, seed: int, gui: bool, delay_ms: int, output_tag: str, follow: bool = True, zoom: float = 1100.0) -> None:
    sumo_bin = find_sumo_binary(gui)
    if gui:
        install_gui_traci_hook(delay_ms=delay_ms, follow_ambulance=follow, zoom=zoom)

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
    mod.main()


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
        install_gui_traci_hook(delay_ms=delay_ms, follow_ambulance=follow, zoom=zoom)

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
    mc_launcher.m.main()


# =============================================================================
# Model D — Baseline Routing + ETA Signal Priority (skip_stopped)
# =============================================================================
def run_model_d(route: str, scenarios: str, seed: int, gui: bool, delay_ms: int, output_tag: str, controller_off: bool, follow: bool = True, zoom: float = 1100.0) -> None:
    sumo_bin = find_sumo_binary(gui)
    if gui:
        install_gui_traci_hook(delay_ms=delay_ms, follow_ambulance=follow, zoom=zoom)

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
    mod.main()


# =============================================================================
# Model C + D Integration — Full RouteX System (Table 9 or RouteX v5)
# =============================================================================
def run_model_cd(route: str, scenarios: str, seed: int, gui: bool, delay_ms: int, output_tag: str, use_v5: bool, follow: bool = True, zoom: float = 1100.0) -> None:
    sumo_bin = find_sumo_binary(gui)
    if gui:
        install_gui_traci_hook(delay_ms=delay_ms, follow_ambulance=follow, zoom=zoom)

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
    runner_mod.main()


# =============================================================================
# Interactive Menu & CLI
# =============================================================================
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
        scen = input("Scenario (e.g. S1, S2, S3, S4, S5, S6; blank = all) [default S4]: ").strip()
        if not scen:
            scen = "S4"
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
    pa.add_argument("--verify-only", action="store_true", help="Only verify matrices without opening SUMO-GUI")

    pb = sub.add_parser("b", help="Model B: live estimation (Real vs Estimated + Error %)")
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
        run_model_a(verify_only=args.verify_only)
    elif args.mode == "s0":
        run_scenario_0(args.route, args.scenarios, args.seed, args.gui, args.delay, args.output_tag, not args.no_follow, args.zoom)
    elif args.mode == "b":
        run_model_b(mask_pct=args.mask_pct, seed=args.seed, sample_rows=args.rows, edge_id=args.edge_id)
    elif args.mode == "c":
        run_model_c(args.route, args.scenarios, args.seed, args.gui, args.delay, args.output_tag, not args.no_follow, args.zoom)
    elif args.mode == "d":
        run_model_d(args.route, args.scenarios, args.seed, args.gui, args.delay, args.output_tag, args.controller_off, not args.no_follow, args.zoom)
    elif args.mode == "cd":
        run_model_cd(args.route, args.scenarios, args.seed, args.gui, args.delay, args.output_tag, args.v5, not args.no_follow, args.zoom)


if __name__ == "__main__":
    main()
