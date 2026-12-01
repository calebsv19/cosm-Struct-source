"""Selected16-fiber nonuniform histories through existing JSON/MCP editing."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import nonuniform_bending_reference as ref

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import encode, decode, MAX_RESULT


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--binary', type=Path, required=True)
    p.add_argument('--matrix', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=False)
    app = Workbench(a.output, a.binary)
    checks, reports = 0, []

    def near(x, y, absolute):
        nonlocal checks
        checks += 1
        assert abs(x-y) <= absolute+1e-6*abs(y), (x, y, absolute)

    factors = [0.]
    for x, y in zip(ref.FACTORS, ref.FACTORS[1:]):
        factors.extend(x+(y-x)*i/8 for i in range(1, 9))
    for case in ref.PEAKS:
        for n in [2, 4, 8]:
            profile = dict(id='diagnostic', name='Nonuniform bending reference', source='tests/nonuniform_bending_contract.json', notes='Illustrative law, not a calibrated steel grade', law='uniaxial_isotropic_hardening', properties=dict(youngs_modulus_pa=ref.E, yield_stress_pa=ref.Y, hardening_modulus_pa=ref.H, reference_temperature_k=293.15, expansion_per_k=0))
            scene = dict(schema='structural_sim_plastic_frame_experiment_v1', title=f'Nonuniform {case} n{n}', nodes=[dict(id=f'n{i}', x_m=ref.L*i/n, y_m=0, fixed=[i == 0]*3) for i in range(n+1)], members=[dict(id=f'm{i}', node_a=f'n{i}', node_b=f'n{i+1}', width_m=ref.B, height_m=ref.D) for i in range(n)], material_profiles=[profile], material_assignments=[dict(target=f'm{i}', profile='diagnostic') for i in range(n)], loads=[dict(node=f'n{n}', fx_n=0, fy_n=ref.PEAKS[case], mz_nm=0)], controls=dict(load_factor=0, maximum_load_factor=1))
            path = f'experiments/nonuniform-{case}-n{n}.json'
            app.execute('author_experiment', dict(path=path, scene=scene, request_id=f'nonuniform-{case}-{n}'))
            result = app.execute('run_plastic_frame_experiment', dict(path=path, factors=factors))
            native = json.loads((a.matrix/f'{case}-n{n}-f16-i8.json').read_text())
            checks += 2
            assert not result['physical_time_advance']
            assert len(result['frames']) == 41
            for phase, expected in enumerate(native['frames']):
                actual = result['frames'][phase*8]
                near(actual['load_factor'], expected['factor'], 0)
                for i, (x, y) in enumerate(zip(actual['displacement'], expected['displacement'])):
                    near(x, y, 1e-9)
                for j in range(3):
                    near(actual['reaction'][j], expected['support'][j], 1e-5 if j == 2 else 1e-4)
                for key, name in [('elastic_j', 'elastic_energy_j'), ('hardening_j', 'hardening_energy_j'), ('dissipation_j', 'dissipation_j'), ('internal_work_j', 'internal_work_j')]:
                    near(actual[name], expected[key], 1e-6)
                for e, member in enumerate(actual['members']):
                    for g in range(2):
                        near(member['moment_nm'][g], expected['sections'][2*e+g]['moment_nm'], 1e-5)
                    for j in range(6):
                        near(member['local_end_forces_n_nm'][j], expected['end_forces'][e][j], 1e-5 if j % 3 == 2 else 1e-4)
                    for i, point in enumerate(member['material_points']):
                        for j, name in enumerate(['strain', 'plastic_strain', 'accumulated_plastic_strain', 'stress_pa']):
                            near(point[name], expected['points'][32*e+i][j], 10 if j == 3 else 1e-10)
            reports.append(dict(case=case, members=n, scene_sha256=result['scene_sha256'], result_sha256=hashlib.sha256(encode(result)).hexdigest()))
            if case == 'plastic' and n == 8:
                messages = [dict(jsonrpc='2.0', id=1, method='initialize', params=dict(protocolVersion='2025-11-25', capabilities={}, clientInfo=dict(name='nonuniform', version='1'))), dict(jsonrpc='2.0', method='notifications/initialized'), dict(jsonrpc='2.0', id=2, method='tools/call', params=dict(name='run_plastic_frame_experiment', arguments=dict(path=path, factors=factors)))]
                proc = subprocess.run([sys.executable, '-B', str(ROOT/'tools/structural_workbench.py'), '--workspace', str(a.output), '--native', str(a.binary), 'mcp-stdio'], input=b''.join(encode(x) for x in messages), capture_output=True, timeout=30)
                checks += 2
                assert proc.returncode == 0, proc.stderr
                assert decode(proc.stdout.splitlines()[-1], limit=MAX_RESULT)['result']['structuredContent'] == result
    report = dict(status='passed', checks=checks, json_cases=6, mcp_cases=1, cases=reports, initial_state_note='Physical states compared; adapter commits zero while probe reads virgin zero')
    (a.output/'qualification.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report))


if __name__ == '__main__':
    main()
