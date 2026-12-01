#!/usr/bin/env python3
"""Runnable two-storey assembly; native owners perform every structural solve.

The scenario uses rigid planar beam connections and bilateral elastic braces.
No tension-only, connection fracture, geometric stiffness or floor mass is implied.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

from ss4.native import NativeSession, identity
from ss4.dispatch import Workbench


def encoded(value):
    return (json.dumps(value, indent=2, allow_nan=False) + '\n').encode()


def model(subdivisions=1, braced=True, loading='combined'):
    """14 physical members; subdivisions retain parent IDs as an ID prefix."""
    if subdivisions not in (1, 2, 4, 6):
        raise ValueError('Use 1, 2, 4 or 6 subdivisions per physical member')
    if loading not in ('vertical', 'lateral', 'combined', 'reverse'):
        raise ValueError('Unknown assembly loading')
    nodes = [dict(id=f'n{level}{bay}', x_m=3.0*bay, y_m=2.5*level)
             for level in range(3) for bay in range(3)]
    lookup = {n['id']: n for n in nodes}
    physical = []
    for level in (1, 2):
        for bay in range(3):
            physical.append((f'column-{level}-{bay}', f'n{level-1}{bay}', f'n{level}{bay}', 'frame'))
        for bay in range(2):
            physical.append((f'beam-{level}-{bay}', f'n{level}{bay}', f'n{level}{bay+1}', 'frame'))
        if braced:
            # Mirrored diagonals: outer base to inner top, repeated upstairs.
            physical.extend([(f'brace-{level}-0', f'n{level-1}0', f'n{level}1', 'brace'),
                             (f'brace-{level}-1', f'n{level-1}2', f'n{level}1', 'brace')])
    members = []
    for parent, a, b, section in physical:
        chain = [a]
        for part in range(1, subdivisions):
            name = f'{parent}-n{part}'
            nodes.append(dict(id=name, **{k: lookup[a][k]+(lookup[b][k]-lookup[a][k])*part/subdivisions
                                         for k in ('x_m', 'y_m')}))
            chain.append(name)
        chain.append(b)
        for part in range(subdivisions):
            members.append(dict(id=f'{parent}-e{part+1}', node_a=chain[part], node_b=chain[part+1],
                                material='illustrative-steel', section=section,
                                release_a=False, release_b=False))
    loads = []
    for level in (1, 2):
        for bay in range(3):
            fx = (150.0 if level == 1 else 300.0) if loading != 'vertical' else 0.0
            fy = -1000.0 if loading in ('vertical', 'combined') else 0.0
            if loading == 'reverse':
                fx = -fx
            loads.append(dict(id=f'load-{level}-{bay}', target=f'n{level}{bay}', kind='nodal',
                              components=[fx, fy, 0, 0, 0, 0], pressure_pa=0))
    return dict(schema='structural_sim_model_v1', profile='frame_2d', length_unit='m',
                gravity_m_s2=[0, 0, 0], nodes=nodes,
                materials=[dict(id='illustrative-steel', youngs_modulus_pa=200e9, poisson_ratio=.3,
                                density_kg_m3=7850, allowable_tension_pa=250e6,
                                allowable_compression_pa=250e6, allowable_shear_pa=140e6)],
                sections=[dict(id='frame', width_m=.08, height_m=.12),
                          dict(id='brace', width_m=.04, height_m=.06)], members=members, panels=[],
                supports=[dict(id=f'base-{bay}', node=f'n0{bay}', dof_mask=7) for bay in range(3)],
                connections=[], loads=loads)


def static_summary(scene, result):
    """Resolve actual member end forces across each story, including shear.

    End forces are external actions on the member. Their negative is the member
    action on the upper free body. Report positive resistance to +X loading.
    """
    geometry = {n['id']: n for n in scene['nodes']}
    fields = {m['id']: m for m in result['members']}
    displacements = {n['id']: n for n in result['nodes']}
    cuts = []
    for story, y in ((1, 1.25), (2, 3.75)):
        groups = {'brace': 0., 'column': 0.}
        vertical, moment = 0., 0.
        for member in scene['members']:
            a, b = (geometry[member[k]] for k in ('node_a', 'node_b'))
            if not min(a['y_m'], b['y_m']) < y < max(a['y_m'], b['y_m']):
                # Refined meshes may have a node on the cut; take the lower piece.
                if not (max(a['y_m'], b['y_m']) == y and min(a['y_m'], b['y_m']) < y):
                    continue
            length = math.hypot(b['x_m']-a['x_m'], b['y_m']-a['y_m'])
            c, s = (b['x_m']-a['x_m'])/length, (b['y_m']-a['y_m'])/length
            f = fields[member['id']]['end_forces']
            end = 3 if b['y_m'] > a['y_m'] else 0
            fx, fy = c*f[end]-s*f[end+1], s*f[end]+c*f[end+1]
            upper = b if end == 3 else a
            groups['brace' if member['id'].startswith('brace') else 'column'] += fx
            vertical += fy
            moment += f[end+2]+(upper['x_m']-3)*fy-(upper['y_m']-y)*fx
        applied = sum(load['components'][0] for load in scene['loads'] if geometry[load['target']]['y_m'] > y)
        applied_vertical = sum(load['components'][1] for load in scene['loads'] if geometry[load['target']]['y_m'] > y)
        applied_moment = sum((geometry[l['target']]['x_m']-3)*l['components'][1]
                             -(geometry[l['target']]['y_m']-y)*l['components'][0]+l['components'][2]
                             for l in scene['loads'] if geometry[l['target']]['y_m'] > y)
        cuts.append(dict(story=story, applied_above_n=applied, brace_resistance_n=groups['brace'],
                         column_resistance_n=groups['column'], imbalance_n=sum(groups.values())-applied,
                         vertical_cut_n=vertical, applied_vertical_above_n=applied_vertical,
                         vertical_imbalance_n=vertical-applied_vertical,
                         cut_moment_about_center_nm=moment, applied_moment_about_center_nm=applied_moment,
                         moment_imbalance_nm=moment-applied_moment))
    return dict(roof_mean_ux_m=sum(displacements[f'n2{b}']['ux_m'] for b in range(3))/3,
                story_drift_m=[sum(displacements[f'n{level}{b}']['ux_m']-displacements[f'n{level-1}{b}']['ux_m']
                                   for b in range(3))/3 for level in (1, 2)],
                cuts=cuts, supports=result['supports'], diagnostics=result['diagnostics'],
                brace_axial_n={m['id']: m['axial_force_coefficients_n'][0]
                               for m in result['members'] if m['id'].startswith('brace')})


def pulse_history():
    return dict(knots=[dict(time_s=t, value=v) for t, v in ((0, 0), (.12, 1), (.24, 0), (1, 0))],
                interpolation='smooth', outside='hold')


def write_review(workspace, report, scene, result):
    """Small diagram and readable result; full records remain in existing lanes."""
    rows = ['# Two-storey braced assembly', '',
            '6 m wide, 5 m high; two bays, two storeys, three fixed bases. '
            '14 physical members represented by 56 elements.', '',
            '| Lateral-load result | Braced | Unbraced |', '| --- | ---: | ---: |']
    for name, key, scale in [('Mean roof sway (mm)', 'roof_mean_ux_m', 1000)]:
        rows.append(f'| {name} | {report["static"]["braced-lateral"][key]*scale:.6f} | '
                    f'{report["static"]["unbraced-lateral"][key]*scale:.6f} |')
    rows += ['', 'Positive-X lateral loading is 450 N at the first floor and 900 N at the roof.', '',
             '| Story | Applied shear (N) | Through braces (N) | Through columns (N) |', '| --- | ---: | ---: | ---: |']
    for cut in report['static']['braced-lateral']['cuts']:
        rows.append(f'| {cut["story"]} | {cut["applied_above_n"]:.3f} | {cut["brace_resistance_n"]:.3f} | {cut["column_resistance_n"]:.3f} |')
    rows += ['', 'The first frequencies include local brace bending. Use the load-compliance '
             'shares in modal-results.json to identify modes relevant to the lateral load.', '',
             '| Mode | Braced Hz | Lateral compliance share |', '| --- | ---: | ---: |']
    modal = json.loads((workspace/'modal-results.json').read_text())
    for i, mode in enumerate(modal['braced']['modes']):
        rows.append(f'| {i+1} | {mode["frequency_hz"]:.6f} | {100*mode["lateral_load_compliance_share"]:.3f}% |')
    rows += ['', 'The 0–0.24 s smooth lateral pulse is followed by ring-down through 1 s. '
             'Both runs use dt=0.5 ms and assigned mass-proportional damping alpha=1/s. '
             'CSV files contain retained roof samples; all-tick governing extrema remain in the sealed records.', '',
             '## Model limits', ''] + [f'- {limit}' for limit in report['limits']]
    (workspace/'REPORT.md').write_text('\n'.join(rows)+'\n')
    nodes={n['id']:n for n in scene['nodes']}; fields={m['id']:m for m in result['members']}
    svg=['<svg xmlns="http://www.w3.org/2000/svg" width="760" height="650" viewBox="0 0 760 650">',
         '<rect width="760" height="650" fill="#f8fafc"/>',
         '<g font-family="sans-serif" fill="#0f172a"><text x="45" y="35" font-size="22">Two-storey braced frame</text>',
         '<text x="45" y="60" font-size="14">Combined static case: 6 kN vertical + 1.35 kN lateral</text>',
         '<text x="45" y="84" font-size="13">Blue: axial tension. Red: compression. Undeformed geometry.</text>']
    for m in scene['members']:
        a,b=nodes[m['node_a']],nodes[m['node_b']]
        force=fields[m['id']]['axial_force_coefficients_n'][0]
        color='#2563eb' if force>=0 else '#dc2626'
        svg.append(f'<line x1="{70+100*a["x_m"]}" y1="{590-90*a["y_m"]}" x2="{70+100*b["x_m"]}" y2="{590-90*b["y_m"]}" stroke="{color}" stroke-width="4"/>')
    for n in scene['nodes'][:9]:
        x,y=70+100*n['x_m'],590-90*n['y_m']
        svg.append(f'<circle cx="{x}" cy="{y}" r="5" fill="#0f172a"/><text x="{x+8}" y="{y-9}" font-size="12">{n["id"]}</text>')
    for bay in range(3):
        x=70+300*bay
        svg.append(f'<path d="M {x-18} 598 h 36 m -36 8 h 36" stroke="#0f172a" stroke-width="3"/>')
    svg += ['<text x="300" y="635" font-size="14">Two 3 m bays; two 2.5 m storeys</text></g></svg>']
    (workspace/'assembly.svg').write_text('\n'.join(svg))


def run(binary, workspace):
    """Fresh workspace only; saved runs are subsequently read through workbench."""
    workspace = Path(workspace).resolve()
    workspace.mkdir(parents=True, exist_ok=False)
    (workspace/'models').mkdir()
    results, summaries, modes = {}, {}, {}
    with NativeSession(binary, workspace) as session:
        for braced in (True, False):
            label = 'braced' if braced else 'unbraced'
            for loading in ('vertical', 'lateral', 'combined'):
                scene = model(4, braced, loading)
                path = workspace/'models'/f'{label}-{loading}.json'
                path.write_bytes(encoded(scene))
                result = session.solve(path)
                results[f'{label}-{loading}'] = result
                summaries[f'{label}-{loading}'] = static_summary(scene, result)
            modes[label] = session.call('dynamic_baseline', dict(path=f'models/{label}-lateral.json', mode_count=12))
            base = modes[label]
            node_results = {n['id']:n for n in results[f'{label}-lateral']['nodes']}
            force = base['reduced_force']
            compliance = sum(f*node_results[e['id']][('ux_m','uy_m','rz_rad')[e['component']]]
                             for f,e in zip(force,base['free_order']))
            for mode in base['modes']:
                gamma = sum(f*v for f,v in zip(force,mode['reduced_vector']))
                mode['lateral_load_compliance_share'] = gamma*gamma/mode['eigenvalue']/compliance
    (workspace/'static-results.json').write_bytes(encoded(results))
    (workspace/'static-summary.json').write_bytes(encoded(summaries))
    (workspace/'modal-results.json').write_bytes(encoded(modes))
    wb = Workbench(workspace, binary)
    dynamics = {}
    for label in ('braced', 'unbraced'):
        path = f'models/{label}-lateral.json'
        request = dict(schema='structural_sim_dynamic_run_v1', request_id=f'{label}-pulse', model_path=path,
                       model_sha256=hashlib.sha256((workspace/path).read_bytes()).hexdigest(),
                       config=dict(period=dict(numerator=1, denominator=2000), steps=2000,
                                   initial=dict(kind='zero'), history=pulse_history(),
                                   damping=dict(alpha_m=1., beta_k=0.)), sample_every=20, segment_steps=64)
        req_path = f'{label}-pulse.json'
        (workspace/req_path).write_bytes(encoded(request))
        print(f'Running {label}: static complete, 2000 vibration ticks', flush=True)
        wb.execute('validate_dynamic', dict(path=req_path))
        saved = wb.execute('run_dynamic', dict(path=req_path))
        if saved['status'] != 'completed':
            raise RuntimeError(f'{label} dynamic run stopped: {saved["status"]}')
        readback = wb.execute('read_dynamic', dict(request_id=f'{label}-pulse', attempt_id='initial'))
        history = wb.execute('read_dynamic_history', dict(request_id=f'{label}-pulse', attempt_id='initial'))
        indices=[next(i for i,e in enumerate(modes[label]['free_order']) if e['id']==f'n2{b}' and e['component']==0) for b in range(3)]
        with (workspace/f'{label}-roof-response.csv').open('w',newline='') as file:
            writer=csv.writer(file);writer.writerow(['tick','time_s','roof_left_ux_m','roof_center_ux_m','roof_right_ux_m'])
            for frame in history['frames']:
                state=frame['state'];writer.writerow([state['tick'],state['time_s']]+[state['u'][i] for i in indices])
        dynamics[label] = dict(status=readback['status'], accepted_tick=readback['accepted_tick'],
                               governing=readback['governing'], head_sha256=readback['head_sha256'])
    report = dict(schema='structural_sim_braced_assembly_summary_v1', native=identity(binary),
                  scenario_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  physical_members=dict(braced=14, unbraced=10), subdivisions=4,
                  static=summaries, frequencies_hz={k: [m['frequency_hz'] for m in v['modes']] for k, v in modes.items()},
                  dynamic=dynamics, limits=['Linear small displacement; no geometric stiffness or buckling',
                    'Rigid joints; bilateral beam braces, not tension-only rods',
                    'Assigned illustrative material and damping; member self-mass only',
                    'Dynamic pulse scales lateral loads; vertical loads are a separate static case',
                    'Applied vertical loads total 6 kN; body gravity is zero; no automatic self-weight'])
    (workspace/'summary.json').write_bytes(encoded(report))
    write_review(workspace,report,model(4,True,'combined'),results['braced-combined'])
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--native', type=Path, required=True)
    parser.add_argument('--workspace', type=Path, required=True, help='New output directory (must not exist)')
    args = parser.parse_args()
    report = run(args.native, args.workspace)
    print(json.dumps(dict(summary=str(args.workspace/'summary.json'), frequencies_hz=report['frequencies_hz']), indent=2))


if __name__ == '__main__':
    main()
