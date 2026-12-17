# C+D v3 = run_model_c_d_sig.py (unchanged, imported) + one safety rule found in the 10-seed study:
# if the ambulance has stood still for STALL_S seconds somewhere that is NOT the approach of a
# traffic light (e.g. a priority junction or a jam), Model D releases every light it is holding and
# waits until the ambulance moves again. Without it, D kept forcing far-away lights for an
# ambulance that could not move, which starved the cross streets and locked the area (seeds 6, 7).
# Model C and Model D's controller are not changed. Same arguments as run_model_c_d_sig.py.
import sys
from pathlib import Path

# run it from the team's scenario_0/src folder (this file can live elsewhere): the team files are imported from there
sys.path.insert(0, str(Path.cwd()))
sys.path.insert(1, str(Path(__file__).resolve().parent))
import run_model_c_d_sig as cd                                   # noqa: E402  parses args, patches Model C

MC = cd.MC
STALL_S = 20.0
_begin, _step, _finish = MC.begin, MC.step, MC.finish


def begin(self, scenario):
    _begin(self, scenario)
    self._still, self._paused, self._pauses = 0.0, False, 0


def step(self, timestamp, **kw):
    t = float(timestamp)
    d, T = getattr(self, "model_d", None), self.T
    if d is None or not d.enabled or self.amb not in T.vehicle.getIDList():
        return _step(self, timestamp=timestamp, **kw)
    speed, road = float(T.vehicle.getSpeed(self.amb)), T.vehicle.getRoadID(self.amb)
    if speed < 0.1:
        self._still += 1.0
    elif speed > 1.0:
        self._still = 0.0
    on_approach = d._edge_map is not None and road in d._edge_map
    if self._still >= STALL_S and not on_approach:
        for key in list(d.keys):
            if d.keys[key]["status"] != "done":
                d._finish(key, t, passed=False, reason="ambulance_stalled_elsewhere")
            d.keys.pop(key, None)
        if not self._paused:
            self._pauses += 1
        self._paused = True
        return cd._c_step(self, timestamp=timestamp, **kw)     # Model C keeps working, D waits
    self._paused = False
    return _step(self, timestamp=timestamp, **kw)


def finish(self, scenario, summary):
    summary["c_d_stall_pauses"] = getattr(self, "_pauses", 0)
    _finish(self, scenario, summary)


MC.begin, MC.step, MC.finish = begin, step, finish

if __name__ == "__main__":
    cd.c.m.main()
