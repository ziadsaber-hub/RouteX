"""Robustness test: Model C sees the traffic the way a real data feed would show it.
  - every road speed it uses is DATA_DELAY_S old (default 120 s, like live-map feeds), and
  - each road's travel time carries DATA_NOISE relative error (default 20 %, log-normal, changes every minute).
Closures are still known at once (they are reported), and the fail-fast rule is off for every system
(same as nostall.py). Team files are not changed.
Usage (from scenario_0/src):  python robust.py <run_model_c_v1plus_fair.py | .../cd_v3_b.py> [args...]"""
import hashlib, importlib, math, os, pathlib, random, sys
OLD = "POST_REROUTE_STALL_TIMEOUT_S = 300.0"
NEW = "POST_REROUTE_STALL_TIMEOUT_S = 7200.0  # research: fail-fast rule off for every system"
_rt = pathlib.Path.read_text
pathlib.Path.read_text = lambda self, *a, **k: (_rt(self, *a, **k).replace(OLD, NEW, 1)
                                                if self.name.startswith("run_scenarios") else _rt(self, *a, **k))
DELAY = float(os.environ.get("DATA_DELAY_S", 120))
SIGMA = float(os.environ.get("DATA_NOISE", 0.2))
target = sys.argv[1]
sys.argv = [target] + sys.argv[2:]
sys.path.insert(0, os.getcwd())
sys.path.insert(1, os.path.dirname(os.path.abspath(target)))
importlib.import_module(os.path.basename(target)[:-3])          # sets up Model C (+ D) exactly as usual
c = sys.modules["run_model_c_v1plus_fair"]
MC = c.MC
_costs = MC.costs


def _noise(edge, minute):
    seed = int(hashlib.md5(f"{edge}|{minute}".encode()).hexdigest()[:12], 16)
    return math.exp(random.Random(seed).gauss(0.0, SIGMA))


def costs(self, closed):
    cur = _costs(self, closed)
    t = float(self.T.simulation.getTime())
    hist = self.__dict__.setdefault("_data_hist", [])
    if not hist or hist[-1][0] != t:
        hist.append((t, cur))
    while len(hist) > 1 and hist[1][0] <= t - DELAY:
        hist.pop(0)
    old = hist[0][1]                       # the newest snapshot that is at least DELAY old (or the first one)
    minute = int(t // 60)
    return {e: old.get(e, v) * _noise(e, minute) for e, v in cur.items()}


MC.costs = costs
c.m.main()
