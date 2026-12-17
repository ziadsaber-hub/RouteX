# Model C (v1plus fair) + Model D (signal priority), both routes  --  SIGNAL-AWARE variant.
# Same as run_model_c_d.py, plus one change: while Model D is on, Model C's edge cost on a
# signal-controlled approach is its free-flow time (the red-light delay is left out, because
# Model D clears the light for the ambulance). No tuned constants. run_model_c_d.py is unchanged.
# Guard (this file only): when the road right after the next signal is closed, jammed or full,
# (1) Model C is told it is closed, so C's own closure rule reroutes around it, and
# (2) Model D gives no green into it. --no-guard turns this off.
# Run from the src folder:
#   python run_model_c_d.py --route 1 --seed 1
#   python run_model_c_d.py --route 2 --seed 1 --overwrite
#   python run_model_c_d.py --route 1 --seed 1 --model-d-off    (must give the v1plus fair numbers)
# Model C is NOT changed: run_model_c_v1plus_fair.py is imported as it is. Model D's controller is
# called once per simulation step, right after Model C's reroute check (as INTEGRATION_FOR_MODEL_C.md says).
import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
MODEL_D_DIR = HERE.parents[1] / "model_d"
sys.path.insert(0, str(MODEL_D_DIR / "src"))
from model_d_controller import ModelDController, load_config, write_csv_rows  # noqa: E402

ap = argparse.ArgumentParser(add_help=False)
ap.add_argument("--route", choices=["1", "2"], required=True)
ap.add_argument("--model-d-off", action="store_true")
ap.add_argument("--no-guard", action="store_true", help="give priority even into a blocked road")
ap.add_argument("--model-d-config", default=str(MODEL_D_DIR / "config" / "model_d_config_skip_stopped.json"))
known, rest = ap.parse_known_args()
if "--output-tag" not in rest:
    rest += ["--output-tag", f"model_c_d_sig_route_{known.route}" + ("_d_off" if known.model_d_off else "")]
sys.argv = [sys.argv[0], "--route", known.route] + rest      # what run_model_c_v1plus_fair expects

import run_model_c_v1plus_fair as c                          # noqa: E402  Model C, unchanged

MC = c.MC
D_CFG = load_config(known.model_d_config)
D_ON = not known.model_d_off
GUARD = {"on": not known.no_guard, "veh_space_m": 7.5, "full_fraction": 0.6, "hold_s": 60.0}
_c_begin, _c_step, _c_finish = MC.begin, MC.step, MC.finish


def begin(self, scenario):
    _c_begin(self, scenario)
    self.model_d = None
    self.guard_on, self.guard_log, self.guard_until = False, [], {}
    if scenario is not None:
        self.model_d = ModelDController(lambda: self.ns["traci"], D_CFG, self.ns["AMBULANCE_ID"],
                                        scenario["id"], enabled=D_ON)


def _blocked(self, edge, closed):
    # the road right after the signal: closed, a real jam (Model C's own test), or full of halted cars
    if edge in closed:
        return True
    if c._jammed(self, edge):
        return True
    T = self.T
    try:
        halting = int(T.edge.getLastStepHaltingNumber(edge))
        lanes = max(1, int(T.edge.getLaneNumber(edge)))
        length = float(T.lane.getLength(edge + "_0"))
        return halting >= 3 and halting * GUARD["veh_space_m"] >= GUARD["full_fraction"] * length * lanes
    except Exception:
        return False


def _next_blocked(self, d, closed):
    # (signal key, road after it) when the road right after the next signal on the route is blocked
    if d._edge_map is None:
        return None
    T = self.T
    if self.amb not in T.vehicle.getIDList():
        return None
    route = list(T.vehicle.getRoute(self.amb))
    i = int(T.vehicle.getRouteIndex(self.amb))
    for p in range(i, min(len(route) - 1, i + 5)):
        if route[p] in d._edge_map:
            nxt = route[p + 1]
            key = (d._edge_map[route[p]][0], route[p])
            t = float(T.simulation.getTime())
            if _blocked(self, nxt, closed):
                self.guard_until[nxt] = t + GUARD["hold_s"]      # sticky: a queue count flickers second to second
            return (key, nxt) if self.guard_until.get(nxt, -1.0) >= t else None
    return None


def step(self, timestamp, **kw):
    t = float(timestamp)
    d = getattr(self, "model_d", None)
    hit = None
    if d is not None and d.enabled and GUARD["on"]:
        hit = _next_blocked(self, d, set(kw.get("closed_edges") or ()))
        if hit is not None:
            # D -> C warning: the road after the next light is blocked. Model C gets it as a closed
            # road, so its own closure rule reroutes around it (Model C's code is not changed).
            kw["closed_edges"] = list(kw.get("closed_edges") or ()) + [hit[1]]
            if not self.guard_on:
                self.guard_log.append({"scenario_id": d.scenario_id, "simulation_time_s": t,
                                       "traffic_light_id": hit[0][0], "approach_edge": hit[0][1],
                                       "blocked_edge": hit[1]})
    self.guard_on = hit is not None
    _c_step(self, timestamp=timestamp, **kw)                  # Model C first (may reroute)
    if d is None:
        return
    if hit is not None:
        st = d.keys.get(hit[0])
        if st is not None and st["status"] != "done":       # no green into the blocked road
            d._finish(hit[0], t, passed=False, reason="held_road_after_signal_blocked")
            d.keys.pop(hit[0])
        if hit[0][1] in list(self.T.vehicle.getRoute(self.amb)):
            return                                          # still heading there: D waits this second
    d.step(t)                                               # Model D on the current route


def finish(self, scenario, summary):
    d = self.model_d
    if d is not None:
        out = self.ns["OUTPUT"] / f"{scenario['id']}_{scenario['name']}"
        write_csv_rows(out / "model_d_eta_records.csv", d.eta_rows)
        write_csv_rows(out / "model_d_signal_events.csv", d.clean_events())
        write_csv_rows(out / "model_d_intersection_analysis.csv", d.intersection_rows())
        write_csv_rows(out / "model_c_d_guard_holds.csv", self.guard_log)
        extra = {"model_d_controller_on": int(D_ON), **d.summary(), "c_d_guard_holds": len(self.guard_log)}
        summary.update(extra)
        if d.errors:
            print("WARNING: Model D controller stopped early:", d.errors[0])
        print(f"[Model D] {scenario['id']}: activations={extra['model_d_priority_activations']} "
              f"actions={extra['model_d_priority_actions']} signal_wait={extra['model_d_ambulance_signal_wait_s']}s")
    _c_finish(self, scenario, summary)
    if d is not None and self.results:
        self.results[-1].update(extra)
        c.m.write_rows(self.ns["OUTPUT"] / "model_c_main_results.csv", self.results)



_c_costs = MC.costs


def _signal_edges(self):
    if getattr(MC, "_sig_edges", None) is None:
        T, edges = self.T, set()
        for tls in T.trafficlight.getIDList():
            for group in T.trafficlight.getControlledLinks(tls):
                for link in group:
                    e = link[0].rsplit("_", 1)[0]
                    if not e.startswith(":"):
                        edges.add(e)
        MC._sig_edges = edges
    return MC._sig_edges


def costs(self, closed):
    out = _c_costs(self, closed)
    if not D_ON:
        return out
    T, floor = self.T, self.cfg["min_edge_travel_time_s"]
    for e in _signal_edges(self):
        if e in out:
            d = self.edge_data[e]
            try:
                limit = float(T.lane.getMaxSpeed(e + "_0"))
            except Exception:
                limit = float(d["speed"])
            out[e] = max(d["length"] / max(limit, 0.1), floor)   # free flow: D gives the green
    return out


MC.costs = costs
MC.begin, MC.step, MC.finish = begin, step, finish

if __name__ == "__main__":
    c.m.main()
