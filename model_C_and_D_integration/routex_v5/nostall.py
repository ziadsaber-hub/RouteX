"""Research wrapper: runs a team script with the Dokki fail-fast rule switched off for EVERY system
(POST_REROUTE_STALL_TIMEOUT_S 300 -> 7200 s = only the 2-hour simulation limit). The rule ended only
runs of ambulances that had rerouted, so it penalised the rerouting systems. Team files are not changed:
the constant is replaced in memory when the team runner reads its own source.
Usage (from scenario_0/src):  python nostall.py <script.py> [args...]"""
import os, sys, runpy, pathlib
OLD = "POST_REROUTE_STALL_TIMEOUT_S = 300.0"
NEW = "POST_REROUTE_STALL_TIMEOUT_S = 7200.0  # research: fail-fast rule off for every system"
_rt = pathlib.Path.read_text
def _read(self, *a, **k):
    s = _rt(self, *a, **k)
    return s.replace(OLD, NEW, 1) if self.name.startswith("run_scenarios") else s
pathlib.Path.read_text = _read
script = sys.argv[1]
sys.argv = [script] + sys.argv[2:]
sys.path.insert(0, os.getcwd())
if os.path.basename(script).startswith("run_scenarios"):
    import sumo
    src = open(script, encoding="utf-8").read()
    assert OLD in src, "constant not found"
    src = src.replace(OLD, NEW, 1).replace('SUMO = r"C:\\Program Files (x86)\\SUMO\\bin\\sumo.exe"',
                                           'SUMO = %r' % os.path.join(sumo.SUMO_HOME, "bin", "sumo"), 1)
    exec(compile(src, os.path.abspath(script), "exec"), {"__name__": "__main__", "__file__": os.path.abspath(script)})
else:
    runpy.run_path(script, run_name="__main__")
