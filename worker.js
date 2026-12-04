/* Браузердегі Python: Pyodide (CPython + numpy, WebAssembly).
   sim/ папкасындағы Python кодын өзгеріссіз іске қосады, бетті қатырмау үшін бөлек ағында (Web Worker). */
importScripts('https://cdn.jsdelivr.net/pyodide/v0.26.4/full/pyodide.js');

const FILES = ['__init__.py', 'config.py', 'world.py', 'robot.py', 'sensors.py', 'localization.py', 'mapping.py', 'planner.py', 'runner.py', 'real.py'];
let py = null;

async function init() {
  postMessage({ type: 'status', text: 'Python жүктелуде (бірінші рет 10–20 с)...' });
  py = await loadPyodide({ indexURL: 'https://cdn.jsdelivr.net/pyodide/v0.26.4/full/' });
  postMessage({ type: 'status', text: 'numpy жүктелуде...' });
  await py.loadPackage('numpy');
  py.FS.mkdirTree('/home/pyodide/sim');
  for (const f of FILES) {
    const r = await fetch('sim/' + f, { cache: 'no-cache' });
    if (!r.ok) throw new Error('sim/' + f + ' табылмады (' + r.status + ')');
    py.FS.writeFile('/home/pyodide/sim/' + f, await r.text());
  }
  py.runPython(`
import sys, json
sys.path.insert(0, "/home/pyodide")
from sim.runner import run_simulation, run_batch
from sim.real import Brain, MockRobot
import js

_brain = Brain()
_mock = None

def _real(args_json):
    """Нақты робот: телеметрия -> Python миы -> моторларға команда."""
    global _mock
    a = json.loads(args_json)
    op = a.get("op")
    if op == "tick":
        _brain.virtual = False
        out = _brain.step(a["tels"])
    elif op == "mock":
        if _mock is None:
            _mock = MockRobot()
        _brain.virtual = True
        pts, errs, runs = [], [], None
        for _ in range(max(1, min(8, int(a.get("n", 1))))):   # виртуал уақытты тездету
            out = _brain.step([_mock.step(_brain.cmd_packet(False))])
            tr = _mock.truth()
            _brain.set_truth(tr["x"], tr["y"], tr["th"])
            pts += out["pts"]
            errs += out["errs"]
            runs = out.get("runs", runs)
        out["pts"] = pts
        out["errs"] = errs + _brain.new_err
        _brain.new_err = []
        if runs is not None:
            out["runs"] = runs
        out["truth"] = _mock.truth()
    elif op == "mock_new":
        _mock = MockRobot(int(a.get("seed", 7)))
        _brain.virtual = True
        _brain.command({"op": "reset"})
        out = _brain.snapshot()
        out["world"] = _mock.world.describe()
    elif op == "mock_off":
        _mock = None
        _brain.command({"op": "halt"})
        out = _brain.snapshot()
    elif op == "csv":
        return json.dumps({"csv": _brain.csv()})
    elif op == "runs_csv":
        return json.dumps({"csv": _brain.runs_csv()})
    else:
        out = _brain.command(a)
    return json.dumps(out)

def _run(args_json):
    a = json.loads(args_json)
    return json.dumps(run_simulation(**a))

def _batch(args_json, job):
    a = json.loads(args_json)
    def progress(done, total, scen, s):
        js.postMessage(json.dumps({"type": "progress", "job": job, "done": done, "total": total, "cur": f"{scen}: {s}"}))
    return json.dumps(run_batch(progress=progress, **a))
`);
  postMessage({ type: 'ready' });
}
const ready = init().catch(e => { postMessage({ type: 'fatal', error: String(e) }); throw e; });

onmessage = async e => {
  const { id, type, args } = e.data;
  try {
    await ready;
    const fn = py.globals.get(type === 'batch' ? '_batch' : type === 'real' ? '_real' : '_run');
    const out = type === 'batch' ? fn(JSON.stringify(args), id) : fn(JSON.stringify(args));
    fn.destroy();
    postMessage({ id, ok: true, json: out });
  } catch (err) {
    postMessage({ id, ok: false, error: String(err.message || err).split('\n').slice(-3).join(' ') });
  }
};
