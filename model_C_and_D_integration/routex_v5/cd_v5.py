# C+D v4 = C+D v3 (stall pause) + one fix found in the real-traffic test (Giza, 30 Nov):
# C+D priced every signal approach at free-flow time ("Model D clears the light"). But D clears the
# LIGHT, not the cars already queued in front of the ambulance. So C+D sometimes chose a road with a
# standing queue at the light and lost 90-117 s there (trips p02, p06, p08, p14), while plain Model C
# avoided it. Fix: on a signal approach, cost = free-flow time + time to discharge the vehicles that
# are standing on it (2.0 s per vehicle per lane, the usual saturation headway), never more than the
# observed cost.
# Fix 2 (trip p10): Model C only changed route when it saw a jam or a closure ahead, so it kept the
# default (shortest) route even when live traffic showed a clearly faster one (Google won by 3.5 min).
# Now, like a navigation app, it looks for a faster route once a minute and takes it only if it is
# at least 10 % faster (the margin also stops small zig-zag changes, trip p17).
# Fix 3 (wrong-lane lock, 7/120 Dokki runs): near the end of a road a new route must start with a road
# the ambulance's CURRENT lane leads to; and if the ambulance stands still 60 s away from a light, it
# looks for a way around the road it is stuck at.
# v5 (30 Nov, real-traffic test): the stuck rule fired in ordinary queues that were about to move and sent
# the ambulance on longer detours (trips p02, p04, p14). It now fires only for a real lock: standing 60 s
# AND the lane it is in does not lead to the next road of its route. Model C, Model D's controller and the v3 rule are unchanged. Same arguments as v3.
import sys
from pathlib import Path

sys.path.insert(0, str(Path.cwd()))
sys.path.insert(1, str(Path(__file__).resolve().parent))
import cd_v3_b as v3                                              # noqa: E402  (applies v3 + C+D sig)

cd = v3.cd
MC = cd.MC
HEADWAY_S = 2.0
_sig_costs = MC.costs


def costs(self, closed):
    out = _sig_costs(self, closed)
    if not cd.D_ON:
        return out
    obs = cd._c_costs(self, closed)
    T = self.T
    for e in cd._signal_edges(self):
        if e not in out or e not in obs or obs[e] <= out[e]:
            continue
        try:
            halting = float(T.edge.getLastStepHaltingNumber(e))
            lanes = max(int(T.edge.getLaneNumber(e)), 1)
        except Exception:
            continue
        if halting > 0:
            out[e] = min(obs[e], out[e] + HEADWAY_S * halting / lanes)
    return out


MC.costs = costs

REPLAN_S = 60.0        # like a navigation app: look for a clearly faster route once a minute
MARGIN = 0.10          # ... and take it only if it is at least 10 % faster (no zig-zagging, trip p17)
STUCK_S = 60.0         # standing still this long away from a light = stuck behind something
NEAR_END_M = 50.0      # closer than this to the end of the road: only roads the current LANE leads to
_step = MC.step


def _lane_ok_next(self, T, road):
    """Roads the ambulance can really reach next. Near the end of a road it cannot change lanes any
    more, so only the roads its current lane leads to count (the wrong-lane lock of the 10-seed study)."""
    try:
        lane = T.vehicle.getLaneID(self.amb)
        left = float(T.lane.getLength(lane)) - float(T.vehicle.getLanePosition(self.amb))
        if left > NEAR_END_M:
            return None
        return {ln[0].rsplit("_", 1)[0] for ln in T.lane.getLinks(lane)}
    except Exception:
        return None


def _replan(self, T, road, route, margin, reason, closed):
    old_rule = getattr(self, "lane_rule", None)
    allowed = _lane_ok_next(self, T, road)
    if allowed:
        self.lane_rule = (road, allowed)
    try:
        c = self.costs(closed)
        if reason == "stuck" and len(route) > 1:
            c = dict(c); c.pop(route[1], None)            # find a way around the road it is stuck at
        best = self.search(road, route[-1], c, closed)
    finally:
        self.lane_rule = old_rule
    if not best or best[0] != road or best == route:
        return False
    if allowed and len(best) > 1 and best[1] not in allowed:
        return False
    if any(e in closed for e in best):
        return False
    full = self.costs(closed)
    cur = sum(full.get(e, 1e6) for e in route[1:]); new = sum(full.get(e, 1e6) for e in best[1:])
    if reason == "stuck" or new < cur * (1 - margin):
        T.vehicle.setRoute(self.amb, best)
        self._replans = getattr(self, "_replans", 0) + 1
        if reason == "stuck":
            self._escapes = getattr(self, "_escapes", 0) + 1
        return True
    return False


def step(self, timestamp, **kw):
    t = float(timestamp)
    closed = set(kw.get("closed_edges") or ())
    try:
        T = self.T
        if self.amb in T.vehicle.getIDList():
            road = T.vehicle.getRoadID(self.amb)
            sp = float(T.vehicle.getSpeed(self.amb))
            self._stand = getattr(self, "_stand", 0.0) + 1.0 if sp < 0.1 else 0.0
            if road and not road.startswith(":"):
                route = list(T.vehicle.getRoute(self.amb))[T.vehicle.getRouteIndex(self.amb):]
                d = getattr(self, "model_d", None)
                on_approach = d is not None and getattr(d, "_edge_map", None) is not None and road in d._edge_map
                try:
                    nxt = {ln[0].rsplit("_", 1)[0] for ln in T.lane.getLinks(T.vehicle.getLaneID(self.amb))}
                except Exception:
                    nxt = set()
                locked = len(route) > 1 and bool(nxt) and route[1] not in nxt
                if locked and self._stand >= STUCK_S and not on_approach:
                    if _replan(self, T, road, route, 0.0, "stuck", closed):
                        self._stand = 0.0
                elif len(route) > 2 and t - getattr(self, "_last_plan", -1e9) >= REPLAN_S:
                    self._last_plan = t
                    _replan(self, T, road, route, MARGIN, "periodic", closed)
    except Exception as e:
        self._replan_error = str(e)[:120]
    return _step(self, timestamp=timestamp, **kw)


_fin = MC.finish


def finish(self, scenario, summary):
    summary["c_d_v4_replans"] = getattr(self, "_replans", 0)
    summary["c_d_v4_stuck_escapes"] = getattr(self, "_escapes", 0)
    summary["c_d_v4_error"] = getattr(self, "_replan_error", "")
    for a in ("_replans", "_escapes", "_last_plan", "_stand", "_replan_error"):
        if hasattr(self, a): delattr(self, a)
    _fin(self, scenario, summary)


MC.step, MC.finish = step, finish

if __name__ == "__main__":
    cd.c.m.main()
