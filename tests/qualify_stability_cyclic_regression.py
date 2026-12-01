"""Replay selected retained cyclic references after static reporting changes.

Caller selects the qualified retained baseline; no new continuum reference or
expanded sensitivity campaign is run for this reporting-only change.
"""
import argparse
import copy
import json
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from ss4.dispatch import Workbench


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--binary', type=Path, required=True)
    p.add_argument('--baseline', type=Path, required=True)
    p.add_argument('--legacy-binary', type=Path,
                   help='Compiler-matched pre-change adapter for exact comparison (required when baseline compiler differs)')
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=False)
    app, checks = Workbench(a.output, a.binary), 0
    contract = json.loads((ROOT/'tests/cyclic_bending_contract.json').read_text())
    template = json.loads((ROOT/'examples/cyclic_plastic_beam.json').read_text())

    def near(x, y, absolute):
        nonlocal checks
        checks += 1
        assert abs(x-y) <= absolute+1e-6*abs(y), (x,y)

    for name, spec in contract['paths'].items():
        scene = copy.deepcopy(template)
        scene['loads'][0]['fy_n'] = spec['peak_force_n']
        path = f'experiments/{name}.json'
        app.execute('author_experiment', dict(path=path, scene=scene, request_id=name))
        factors = [0.]
        for x,y in zip(spec['factors'],spec['factors'][1:]):
            factors.extend(x+(y-x)*i/6 for i in range(1,7))
        result = app.execute('run_plastic_frame_experiment', dict(path=path, factors=factors))
        baseline = json.loads((a.baseline/f'{name}-graded8-composite_lobatto16-i6.json').read_text())
        for phase, want in enumerate(baseline['frames']):
            frame = result['frames'][6*phase]
            for x,y in zip(frame['displacement'],want['displacement']):
                near(x,y,1e-9)
            for key, reference in [('elastic_energy_j','elastic_j'),('hardening_energy_j','hardening_j'),('dissipation_j','dissipation_j')]:
                near(frame[key],want[reference],1e-6)
            for e,member in enumerate(frame['members']):
                for f,point in enumerate(member['material_points']):
                    for j,key in enumerate(['strain','plastic_strain','accumulated_plastic_strain','stress_pa']):
                        near(point[key],want['points'][32*e+f][j],10 if j==3 else 1e-10)
    # Legacy nonnegative defaults must also remain bit-for-bit unchanged.
    legacy = json.loads((a.baseline/'legacy-pre-edit-results.json').read_text())
    if a.legacy_binary:
        (a.output/'legacy-owner').mkdir()
    previous = Workbench(a.output/'legacy-owner', a.legacy_binary) if a.legacy_binary else None
    for section, expected in legacy.items():
        scene = json.loads((ROOT/'examples/yield_region_plastic.json').read_text())
        for member in scene['members']:
            if section == 'midpoint16':
                member.pop('section_integration',None)
        path = f'experiments/legacy-{section}.json'
        app.execute('author_experiment',dict(path=path,scene=scene,request_id=f'legacy-{section}'))
        result = app.execute('run_plastic_frame_experiment',dict(path=path,factors=[0,.65,.85,1,.5,0]))
        if previous:
            previous.execute('author_experiment',dict(path=path,scene=scene,request_id=f'legacy-{section}'))
            expected = previous.execute('run_plastic_frame_experiment',dict(path=path,factors=[0,.65,.85,1,.5,0]))
        assert result == expected
        checks += 1
    report = dict(status='passed',checks=checks,retained_cyclic_histories=4,legacy_exact_histories=len(legacy))
    (a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report))


if __name__ == '__main__':
    main()
