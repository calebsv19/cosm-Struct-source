"""Exercise the production CLI and strict codec with independent input mutations."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--binary', type=Path, required=True)
    args = parser.parse_args()
    binary = args.binary.resolve()
    root = Path(__file__).resolve().parents[1]
    checks = 0

    def run(arguments, code=0):
        nonlocal checks
        p = subprocess.run([str(binary), *arguments], capture_output=True, timeout=10)
        assert p.returncode == code, (arguments, p.returncode, p.stdout, p.stderr)
        checks += 1
        return p

    caps = json.loads(run(['capabilities']).stdout)
    assert caps['phase'] == 'SS3' and caps['solve_static'] is True and caps['mcp'] is True
    assert caps['profiles'] == ['frame_2d', 'membrane_2d', 'plate_2d']
    run(['help']); run(['unknown'], 2); run(['inspect'], 2); run(['capabilities', 'extra'], 2)
    base = json.loads((root / 'examples/frame.json').read_text())
    with tempfile.TemporaryDirectory(prefix='structural-cli-') as name:
        temp = Path(name)
        path = temp / 'model.json'
        prefix = ['--input-root', str(temp)]

        def document(value, expected=0, status=None, raw=False):
            data = value if raw else json.dumps(value).encode()
            path.write_bytes(data)
            before = hashlib.sha256(data).hexdigest()
            p = run([*prefix, 'validate', 'model.json'], expected)
            assert hashlib.sha256(path.read_bytes()).hexdigest() == before
            result = json.loads(p.stdout if expected == 0 else p.stderr)
            if status:
                assert result['status'] == status, result
            return result

        for file in ['frame.json', 'membrane_2d.json', 'plate_2d.json']:
            value = json.loads((root / 'examples' / file).read_text())
            result = document(value, status='ok')
            assert result['profile'] == value['profile'] and result['revision'] == 1
            assert result['validation_scope'] == 'descriptors_only' and result['solve_static'] == (value['profile'] in ['frame_2d','membrane_2d','plate_2d'])
            reordered = dict(reversed(list(value.items())))
            assert document(reordered) == result
            inspected = json.loads(run([*prefix, 'inspect', str(path)]).stdout)
            assert inspected == result
            p = run([*prefix, '--trace-lifecycle', 'inspect', str(path)])
            assert p.stderr.decode().splitlines() == [f'structural_sim.stage={s}' for s in
                ['bootstrap', 'config_load', 'state_seed', 'subsystems_init', 'runtime_start', 'run_loop', 'shutdown']]
        document(base)
        p = run([*prefix, 'solve-static', str(path)])
        assert json.loads(p.stdout)['status'] == 'ok' and not p.stderr

        mutations = []
        def add(label, edit, status='invalid_model'):
            value = copy.deepcopy(base); edit(value); mutations.append((label, value, status))
        add('schema', lambda m: m.update(schema='wrong'))
        add('unknown field', lambda m: m.update(surprise=1))
        add('unit', lambda m: m.update(length_unit='mm'))
        add('unknown profile', lambda m: m.update(profile='solid_3d'), 'unsupported')
        add('node array type', lambda m: m.update(nodes={}))
        add('no nodes', lambda m: m.update(nodes=[]))
        add('duplicate id', lambda m: m['nodes'][1].update(id='a'))
        add('invalid id', lambda m: m['nodes'][1].update(id='quote"'))
        add('long id', lambda m: m['nodes'][1].update(id='x'*48))
        add('bad field type', lambda m: m['nodes'][1].update(x_m=True))
        add('node unknown field', lambda m: m['nodes'][1].update(z=1))
        add('nonfinite', lambda m: m['nodes'][1].update(x_m=float('inf')))
        add('zero member length', lambda m: m['nodes'][1].update(x_m=0))
        add('unknown node', lambda m: m['members'][0].update(node_b='missing'))
        add('unknown material', lambda m: m['members'][0].update(material='missing'))
        add('unknown section', lambda m: m['members'][0].update(section='missing'))
        add('release type', lambda m: m['members'][0].update(release_b=1))
        for key in ['youngs_modulus_pa', 'density_kg_m3', 'allowable_tension_pa', 'allowable_compression_pa', 'allowable_shear_pa']:
            add(key, lambda m, k=key: m['materials'][0].update({k:0}))
        add('poisson', lambda m: m['materials'][0].update(poisson_ratio=.5))
        add('section', lambda m: m['sections'][0].update(width_m=-1))
        add('gravity dimension', lambda m: m.update(gravity_m_s2=[0,-9,1]))
        add('gravity length', lambda m: m.update(gravity_m_s2=[0,-9]))
        add('support mask', lambda m: m['supports'][0].update(dof_mask=8))
        add('support fractional mask', lambda m: m['supports'][0].update(dof_mask=1.5))
        add('duplicate support', lambda m: m['supports'].append({'id':'other','node':'a','dof_mask':1}))
        add('load target', lambda m: m['loads'][0].update(target='missing'))
        add('load dimension', lambda m: m['loads'][0].update(components=[0,0,0,1,0,0]))
        add('load kind', lambda m: m['loads'][0].update(kind='impulse'))
        for array, cap in [('nodes',128),('materials',32),('sections',64),('members',256),('panels',64),('supports',128),('connections',128),('loads',256)]:
            add('capacity '+array, lambda m, a=array, c=cap: m.update({a:[{}]*(c+1)}), 'capacity')
        for label, value, status in mutations:
            try:
                document(value, 2, status)
            except AssertionError as error:
                raise AssertionError(label) from error

        raw = json.dumps(base).encode()
        raw_cases = [b'', b'{', raw+b'{}', raw+b'\x00', b'\x01'+raw, b'[]',
            raw.replace(b'"x_m": 0', b'"x_m": 01',1),
            raw.replace(b'"x_m": 0', b'"x_m": 1.',1),
            raw.replace(b'"x_m": 0', b'"x_m": +1',1),
            raw.replace(b'"x_m": 0', b'"x_m": 1e999',1),
            raw.replace(b'"x_m": 0', b'"x_m": 0, "x_m": 1',1),
            raw.replace(b'"x_m": 0', b'"x_m": 0, "x_\\u006d": 1',1),
            raw.replace(b'"id": "a"', b'"id": "a\\u0000hidden"',1),
            raw.replace(b'"id": "a"', b'"id": "\xff"',1),
            b'['*17+b'0'+b']'*17]
        for data in raw_cases: document(data, 2, raw=True)
        document(b' '* (1024*1024+1), 2, 'capacity', raw=True)
        for profile in ['membrane_2d','plate_2d']:
            panel = json.loads((root/'examples'/f'{profile}.json').read_text())
            for change in ['repeated','orientation','thickness','material','component']:
                v=copy.deepcopy(panel)
                if change=='repeated':v['panels'][0]['nodes'][2]='a'
                if change=='orientation':v['panels'][0]['nodes'].reverse()
                if change=='thickness':v['panels'][0]['thickness_m']=0
                if change=='material':v['panels'][0]['material']='missing'
                if change=='component':v['gravity_m_s2']=[1,0,1]
                document(v,2,'invalid_model')
        document(base)
        run([*prefix,'inspect','missing.json'],2)
        run(['--input-root','relative','capabilities'],2)
        run([*prefix,'--input-root',str(temp),'capabilities'],2)
        run([*prefix,'inspect',str(temp)],2)
        with tempfile.TemporaryDirectory(prefix='structural-outside-') as other:
            outside=Path(other)/'model.json';outside.write_bytes(raw)
            run([*prefix,'inspect',str(outside)],2)
            (temp/'escape.json').symlink_to(outside)
            run([*prefix,'inspect','escape.json'],2)
        p=run([*prefix,'--trace-lifecycle','inspect','missing.json'],2)
        assert p.stderr.count(b'structural_sim.stage=shutdown') == 1
    print(f'CLI: {checks} successful/refusal/roundtrip/lifecycle invocations passed')


if __name__ == '__main__':
    main()
