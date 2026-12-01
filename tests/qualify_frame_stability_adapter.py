"""Replay selected stable column fixtures through unchanged JSON/MCP routes."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import frame_stability_reference as ref

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import encode, decode, MAX_RESULT


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--matrix', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    app = Workbench(args.output, args.binary)
    reports, checks = [], 0
    for support in ['cantilever', 'pinned']:
        nodes = [dict(id=f'n{i}', x_m=ref.L*i/8, y_m=0, fixed=[i == 0, i == 0 or (support == 'pinned' and i == 8), support == 'cantilever' and i == 0]) for i in range(9)]
        profile = dict(id='elastic-control', name='Elastic stability control', source='tests/frame_stability_contract.json', notes='Mathematical fixture, not a calibrated material', law='uniaxial_isotropic_hardening', properties=dict(youngs_modulus_pa=2e11, yield_stress_pa=1e9, hardening_modulus_pa=5e9, reference_temperature_k=293.15, expansion_per_k=0))
        scene = dict(schema='structural_sim_plastic_frame_experiment_v1', title=f'Stability control {support}', nodes=nodes, members=[dict(id=f'm{i}', node_a=f'n{i}', node_b=f'n{i+1}', width_m=ref.B, height_m=ref.D) for i in range(8)], material_profiles=[profile], material_assignments=[dict(target=f'm{i}', profile='elastic-control') for i in range(8)], loads=[dict(node='n8', fx_n=-.75*ref.euler(support), fy_n=ref.Q if support == 'cantilever' else 0, mz_nm=0)], controls=dict(load_factor=0, maximum_load_factor=1), geometry=dict(formulation='corotational', maximum_chord_rotation_rad=.75))
        if support == 'pinned':
            scene['loads'].append(dict(node='n4', fx_n=0, fy_n=ref.Q, mz_nm=0))
        path = f'experiments/stability-{support}.json'
        app.execute('author_experiment', dict(path=path, scene=scene, request_id='stability-'+support))
        result = app.execute('run_plastic_frame_experiment', dict(path=path, factors=[0, .25, .5, .75, 1]))
        core = json.loads((args.matrix/f'{support}-n8-f16.json').read_text())
        expected = next(x for x in core['responses'] if x['factor'] == .75 and x['increments'] == 4)
        for i, (x, y) in enumerate(zip(result['frames'][-1]['displacement'], expected['displacement'])):
            checks += 1
            assert abs(x-y) <= 2e-9+1e-4*abs(y), (support, i, x, y)
        checks += 1
        assert result['physical_time_advance'] is False
        reports.append(dict(support=support, scene_sha256=result['scene_sha256'], result_sha256=hashlib.sha256(encode(result)).hexdigest()))
        if support == 'pinned':
            messages = [dict(jsonrpc='2.0', id=1, method='initialize', params=dict(protocolVersion='2025-11-25', capabilities={}, clientInfo=dict(name='stability', version='1'))), dict(jsonrpc='2.0', method='notifications/initialized'), dict(jsonrpc='2.0', id=2, method='tools/call', params=dict(name='run_plastic_frame_experiment', arguments=dict(path=path, factors=[0, .25, .5, .75, 1])))]
            proc = subprocess.run([sys.executable, '-B', str(ROOT/'tools/structural_workbench.py'), '--workspace', str(args.output), '--native', str(args.binary), 'mcp-stdio'], input=b''.join(encode(x) for x in messages), capture_output=True, timeout=30)
            checks += 2
            assert proc.returncode == 0, proc.stderr
            assert decode(proc.stdout.splitlines()[-1], limit=MAX_RESULT)['result']['structuredContent'] == result
    report = dict(status='passed', checks=checks, json_cases=2, mcp_cases=1, cases=reports)
    (args.output/'qualification.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report))


if __name__ == '__main__':
    main()
