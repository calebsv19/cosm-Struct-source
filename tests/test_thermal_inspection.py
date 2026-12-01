"""CP3.1–3 offline adapter and actual CLI/agent/MCP ingress proof; no native solver.
Uses retained immutable qualified studies; only task-owned copies are modified.
"""
import argparse, hashlib, json, shutil, subprocess, sys, tempfile
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from ss4.contracts import Refusal, encode, decode, digest
from ss4.storage import Workspace
from ss4.dispatch import Workbench
from ss4.transport import catalog
from ss9.history import read
from ss9.inspection import inspect, bundle

p = argparse.ArgumentParser(); p.add_argument('--studies', type=Path, required=True); p.add_argument('--output', type=Path, required=True); p.add_argument('--scratch', type=Path, required=True); a = p.parse_args()
root = Path(__file__).resolve().parents[1]; checks = 0

def check(ok):
    global checks
    assert ok
    checks += 1

def refused(fn):
    try: fn()
    except Refusal: check(True); return
    raise AssertionError('Expected refusal')

def hashes():
    return {str(f.relative_to(a.studies)): digest(f.read_bytes()) for f in a.studies.rglob('*') if f.is_file()}

before = hashes(); ws = Workspace(a.studies); reports = []; a.scratch.mkdir(parents=True, exist_ok=True)
for rid in ('free-64-cycle', 'restrained-64-cycle'):
    saved = read(ws, rid); view = bundle(ws, rid)
    check(view['physical_time_advance'] is False); check(view['inspection_kind'] == 'thermal_quasistatic')
    check(len(view['frames']) == len(saved['snapshots']) == 4)
    for snapshot, f in zip(saved['snapshots'], view['frames']):
        one = inspect(ws, rid, snapshot['sample']); check(one['frame'] == f)
        check(f['result'] == snapshot['result']); check(f['tick'] is None)
        check(f['thermal_sample'] == {k:snapshot[k] for k in ('sample', 'time_num', 'time_den')})
        check(f['time_s'] == snapshot['time_num'] / snapshot['time_den'])
        check(len(f['cells']) == 64)
        thermal = decode(ws.read(f"thermal_runs/{rid}/sample-{snapshot['sample']}-thermal.json"))
        for cell, source, temp in zip(f['cells'], saved['mapping'], thermal['members']):
            check(all(cell[k] == v for k,v in source.items()))
            check(all(cell[k] == v for k,v in temp.items()))
        nodes = {n['id']:n for n in f['result']['nodes']}
        for point in f['points']:
            if point['kind'] == 'nodes':
                check(point['raw'] == nodes[point['id']]); check(point['u'] == nodes[point['id']]['displacement'][:3])
    reports.append(dict(request_id=rid, frames=len(view['frames']), bytes=len(encode(view)), content_sha256=view['content_sha256']))
    (a.scratch / (rid + '-view.json')).write_bytes(encode(view))
    app = Workbench(a.studies, '/no-solver-required')
    check(app.execute('read_thermal_view', dict(request_id=rid)) == view)
    check(app.execute('read_thermal_inspection', dict(request_id=rid, sample=20)) == inspect(ws, rid, 20))
    for sample in (True, 0.5, -1, 1001, '20', 1): refused(lambda: inspect(ws, rid, sample))
    commands = [sys.executable, '-B', str(root/'tools/spatial_viewer.py'), '--workspace', str(a.studies), '--thermal-history', rid]
    result = subprocess.run(commands+['--thermal-sample','20'], capture_output=True, check=True)
    expected = dict(view, initial_sample=20); check(decode(result.stdout,32*1024*1024) == expected)
    for extra in (['--request-id','mixed'], ['--thermal-sample','1'], ['--thermal-sample','1.5']):
        check(subprocess.run(commands+extra, capture_output=True).returncode == 2)

rid = 'free-64-cycle'; selected = inspect(ws, rid, 20)
base = [sys.executable,'-B',str(root/'tools/structural_workbench.py'),'--workspace',str(a.studies),'--native','/no-solver-required']
args = dict(request_id=rid,sample=20)
check(decode(subprocess.check_output(base+['read_thermal_inspection','--arguments',json.dumps(args)]),32*1024*1024)==selected)
agent = dict(id=1,command='read_thermal_inspection',arguments=args)
reply = decode(subprocess.check_output(base+['agent-stdio'],input=encode(agent)),32*1024*1024)
check(reply['ok'] and reply['result']==selected)
requests = [dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='cp3',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='read_thermal_inspection',arguments=dict(request_id=rid,sample=True))),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='read_thermal_inspection',arguments=args))]
replies = [decode(line,32*1024*1024) for line in subprocess.check_output(base+['mcp-stdio'],input=b''.join(encode(r) for r in requests)).splitlines()]
check(replies[1]['result']['isError']); check(replies[2]['result']['structuredContent']==selected)
for tool in catalog():
    if tool['name'] in ('read_thermal_view','read_thermal_inspection'):check(tool['annotations']['readOnlyHint'])
# Exercise real receipt admission through task-owned corrupt/incomplete/symlink copies.
with tempfile.TemporaryDirectory(dir=a.scratch) as scratch:
    owned = Path(scratch); target=owned/'thermal_runs'/rid; target.parent.mkdir(); shutil.copytree(a.studies/'thermal_runs'/rid,target)
    local = Workspace(owned); check(inspect(local,rid,20)==selected)
    ready=(target/'READY').read_bytes(); (target/'READY').unlink(); refused(lambda: bundle(local,rid)); (target/'READY').write_bytes(ready)
    model=(target/'model.json').read_bytes(); (target/'model.json').write_bytes(model+b' '); refused(lambda: bundle(local,rid)); (target/'model.json').write_bytes(model)
    thermal=(target/'sample-20-thermal.json').read_bytes(); (target/'sample-20-thermal.json').unlink(); (target/'sample-20-thermal.json').symlink_to(a.studies/'thermal_runs'/rid/'sample-20-thermal.json'); refused(lambda: inspect(local,rid,20)); (target/'sample-20-thermal.json').unlink(); (target/'sample-20-thermal.json').write_bytes(thermal)
    check(inspect(local,rid,20)==selected)
check(hashes()==before)
a.output.write_bytes(encode(dict(status='passed',checks=checks,studies=reports,solver_used=False,source_files_unchanged=len(before))))
print(f'Thermal inspection PASS: {checks} checks')
