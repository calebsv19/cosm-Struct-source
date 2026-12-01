"""Static accepted-state retention and ordinary JSON/persistent MCP replay."""
import argparse
import copy
import json
from pathlib import Path
import subprocess
import sys
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import encode, decode, MAX_RESULT, Refusal


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--binary', type=Path, required=True)
    p.add_argument('--matrix', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=False)
    app, checks = Workbench(a.output, a.binary), 0

    def check(ok):
        nonlocal checks
        checks += 1
        assert ok

    scenes = {}
    for name in ['stability_imperfect_column', 'stability_column_stop']:
        scene = json.loads((ROOT/'examples'/f'{name}.json').read_text())
        path = f'experiments/{name}.json'
        app.execute('author_experiment', dict(path=path, scene=scene, request_id=name))
        scenes[name] = path, scene
    path, _ = scenes['stability_imperfect_column']
    factors = [0,.25,.5,.75,.9,0]
    result = app.execute('run_plastic_frame_experiment', dict(path=path, factors=factors))
    reference = json.loads((a.matrix/'pinned-n8-a0.0002-k1-r0.json').read_text())
    check(not result.get('stopped_at_solver_limit'))
    check(not result['physical_time_advance'])
    for frame, expected in zip(result['frames'][1:], reference['responses']):
        for x, y in zip(frame['displacement'], expected['displacement']):
            check(abs(x-y) <= 2e-9)
        check(frame['geometry']['zero_modes'] == frame['geometry']['negative_modes'] == 0)
    (a.output/'imperfect-history.json').write_bytes(encode(result))
    path, scene = scenes['stability_column_stop']
    safe = app.execute('run_plastic_frame_experiment', dict(path=path, factors=[0,.5,.9]))
    stopped = app.execute('run_plastic_frame_experiment', dict(path=path, factors=[0,.5,.9,1.02,1.1]))
    check(stopped['stopped_at_stability_limit'] and stopped['stopped_at_solver_limit'])
    check(stopped['stop_status'] == 'underconstrained')
    check(stopped['stop_classification'] in ['near_zero_tangent','negative_tangent'])
    check('last accepted state retained' in stopped['stop_reason'])
    check(stopped['requested_load_factor'] == 1.02 and stopped['unexecuted_commands'] == 1)
    check(stopped['last_accepted_load_factor'] == .9)
    check(stopped['frames'] == safe['frames'])
    check(stopped['final_frame'] == safe['frames'][-1])
    check(stopped['final_frame']['geometry']['minimum_scaled_tangent_eigenvalue'] > 1e-10)
    check(stopped['final_frame']['load_factor'] == .9 and not stopped['physical_time_advance'])
    (a.output/'stopped-history.json').write_bytes(encode(stopped))
    # Initial kinematic mechanism: retain virgin state without manufacturing an
    # accepted frame or silently treating initial support loss as buckling.
    mechanism = copy.deepcopy(scene)
    mechanism['nodes'][0]['fixed'][2] = False
    mechanism_path = 'experiments/initial-mechanism.json'
    app.execute('author_experiment', dict(path=mechanism_path, scene=mechanism, request_id='initial-mechanism'))
    initial = app.execute('run_plastic_frame_experiment', dict(path=mechanism_path, factors=[0,.1]))
    check(initial['stop_classification'] == 'near_zero_tangent')
    check(initial['frames'] == [] and initial['final_frame']['step'] == 0)
    check(initial['final_frame']['geometry']['zero_modes'] == 1)
    check(max(abs(x) for x in initial['final_frame']['displacement']) == 0)
    check(initial['last_accepted_load_factor'] == 0 and initial['requested_load_factor'] == 0)
    # Malformed/beyond-schema requests remain errors, not partial successes.
    try:
        app.execute('run_plastic_frame_experiment', dict(path=path, factors=[0,2]))
    except Refusal as error:
        check(error.status == 'invalid_argument')
    else:
        raise AssertionError('Out-of-bounds request was converted to a stop')
    messages = [dict(jsonrpc='2.0', id=1, method='initialize', params=dict(protocolVersion='2025-11-25', capabilities={}, clientInfo=dict(name='stability-history', version='1'))), dict(jsonrpc='2.0', method='notifications/initialized')]
    for number, factors in [(2,[0,.5,.9,1.02,1.1]), (3,[0,.5,.9])]:
        messages.append(dict(jsonrpc='2.0', id=number, method='tools/call', params=dict(name='run_plastic_frame_experiment', arguments=dict(path=path, factors=factors))))
    proc = subprocess.run([sys.executable, '-B', str(ROOT/'tools/structural_workbench.py'), '--workspace', str(a.output), '--native', str(a.binary), 'mcp-stdio'], input=b''.join(encode(x) for x in messages), capture_output=True, timeout=30)
    check(proc.returncode == 0)
    replies = [decode(line, limit=MAX_RESULT) for line in proc.stdout.splitlines()]
    check(replies[-2]['result']['structuredContent'] == stopped)
    check(replies[-1]['result']['structuredContent'] == safe)
    report = dict(status='passed', checks=checks, examples=2, initial_mechanism_case=1, mcp_calls=2, last_accepted_factor=stopped['last_accepted_load_factor'], stop_status=stopped['stop_status'], stop_classification=stopped['stop_classification'], stop_reason=stopped['stop_reason'])
    (a.output/'qualification.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report))


if __name__ == '__main__':
    main()
