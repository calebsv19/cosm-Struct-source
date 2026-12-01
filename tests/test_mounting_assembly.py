"""Independent rigid-body spring references and assembly lifecycle proof."""
import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from mounting.document import compile_model, cross, validate
from mounting.compare import compare
from mounting_assembly import read, run
from ss4.contracts import Refusal, decode, encode
from mounting_fixtures import cabinet, transform

BINARY=None


def solve_dense(a,b):
    """Validation-only pivoted elimination, independent of native FE assembly."""
    rows=[list(x)+[v] for x,v in zip(a,b)]
    for col in range(len(b)):
        pivot=max(range(col,len(b)),key=lambda i:abs(rows[i][col]))
        rows[pivot],rows[col]=rows[col],rows[pivot]
        scale=rows[col][col]
        rows[col]=[x/scale for x in rows[col]]
        for i in range(len(b)):
            if i!=col:
                f=rows[i][col];rows[i]=[x-f*y for x,y in zip(rows[i],rows[col])]
    return [r[-1] for r in rows]


def rigid_reference(d):
    # Work in world axes; fixtures use world-aligned joint bases. Every rail
    # point is tied to the carrier, so the members deform rigidly, exactly.
    m=d['model'];nodes={n['id']:n['xyz_m'] for n in m['nodes']};origin=nodes['cabinet']
    ks={j['id']:j['stiffness'] for j in m['connections']}
    k=[[0.]*6 for _ in range(6)];maps={}
    for j in m['connections']:
        if not j['id'].startswith('mount_'):continue
        key=j['id'][6:];point=nodes['b'+key];r=[x-y for x,y in zip(point,origin)]
        skew=[[0,r[2],-r[1]],[-r[2],0,r[0]],[r[1],-r[0],0]]
        h=[[float(i==q) for q in range(3)]+skew[i] for i in range(3)]
        stiffness=[1/(1/ks['body_'+key][i]+1/j['stiffness'][i]) for i in range(3)]
        maps[j['id']]=(h,stiffness)
        for i in range(6):
            for q in range(6):k[i][q]+=sum(h[c][i]*stiffness[c]*h[c][q] for c in range(3))
    force=[0.]*6
    for p in d['payloads']:
        f=[p['mass_kg']*g for g in m['gravity_m_s2']];off=[nodes[p['node']][i]+p['com_offset_m'][i]-origin[i] for i in range(3)]
        wrench=f+cross(off,f);force=[x+y for x,y in zip(force,wrench)]
    for v in m['members']:
        mat=next(x for x in m['materials'] if x['id']==v['material']);sec=next(x for x in m['sections'] if x['id']==v['section'])
        a=nodes[v['node_a']];b=nodes[v['node_b']];mass=mat['density_kg_m3']*sec['area_m2']*math.dist(a,b)
        f=[mass*g for g in m['gravity_m_s2']];arm=[(a[i]+b[i])/2-origin[i] for i in range(3)]
        force=[x+y for x,y in zip(force,f+cross(arm,f))]
    q=solve_dense(k,force)
    return q,{name:[st[i]*sum(h[i][c]*q[c] for c in range(6)) for i in range(3)] for name,(h,st) in maps.items()}


class MountingTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);self.serial=0
    def tearDown(self):self.tmp.cleanup()
    def solve(self,d):
        self.serial+=1;p=self.root/('case%d.json'%self.serial);p.write_bytes(encode(d));out=self.root/('run%d'%self.serial)
        return run(p,BINARY,out),out
    def near(self,a,b,tol=2e-8):
        self.assertLessEqual(abs(a-b),tol*max(1,abs(a),abs(b)),(a,b))
    def test_rigid_analytical_load_sharing(self):
        for eccentric in (0,.30,.6):
            for unequal in (False,True):
                with self.subTest(eccentric=eccentric,unequal=unequal):
                    d=cabinet(True);d['payloads'][0]['com_offset_m']=[eccentric-.3,.13 if unequal else 0,0]
                    if unequal:
                        for j in d['model']['connections']:
                            if j['id']=='mount_r00':j['stiffness']=[2e5,3e5,4e5,0,0,0]
                    expected,forces=rigid_reference(d);r,_=self.solve(d)
                    actual=next(x['displacement'] for x in r['nodes'] if x['id']=='cabinet')
                    for x,y in zip(expected,actual):self.near(x,y,2e-9)
                    for j in r['interfaces']:
                        if j['id'] in forces:
                            for x,y in zip(j['force_on_a_local'][:3],forces[j['id']]):self.near(x,y)
                    self.near(r['total_modeled_mass_kg'],21.52)
                    self.assertLess(r['equilibrium']['force_relative'],1e-10)
    def test_elastic_covariance_and_stiffness(self):
        d=cabinet();a,pa=self.solve(d)
        angle=.63;c=math.cos(angle);s=math.sin(angle)
        # Non-axis-aligned 3D proper rotation, not only a yaw in the plane.
        rotation=[[c,-s*c,s*s],[s,c*c,-c*s],[0,s,c]]
        rotated=transform(d,rotation,[3,-2,1]);b,_=self.solve(rotated)
        self.near(a['strain_energy_j'],b['strain_energy_j'])
        for x,y in zip(a['interfaces'],b['interfaces']):
            if x['demand'] is not None:
                for k in x['demand']:self.near(x['demand'][k],y['demand'][k])
        soft=deepcopy(d)
        for j in soft['model']['connections']:
            if j['id'].startswith('body_'):j['stiffness']=[v*.1 for v in j['stiffness']]
        b,pb=self.solve(soft);v=compare(a,b,d,soft)
        self.assertEqual(len(v['changed_connections']),4)
        self.assertGreater(v['candidate_maximum_nodal_translation_m'],v['baseline_maximum_nodal_translation_m'])
        self.assertGreater(max(x['force_change_n'] for x in v['interface_changes']),.01)
        self.assertEqual(read(pa),a);self.assertEqual(read(pb),b)
        with self.assertRaises(Refusal):compare(a,b,d,rotated)
    def test_capacity_and_exact_tie_gaps(self):
        d=cabinet();v=d['interfaces'][0]
        v['capacity_checks']=[dict(id='example',quantity='shear_n',allowable=1,basis='supplied_allowable',
                                   source='Synthetic test allowable, not hardware data',installation_ref=v['installation_ref'])]
        r,_=self.solve(d)
        self.assertEqual(r['structural_adequacy'],'unassessed')
        self.assertEqual(r['interfaces'][0]['capacity_checks'][0]['status'],'exceeds_supplied_allowable')
        ties=[x for x in r['interfaces'] if x['behavior']=='exact_tie']
        self.assertTrue(ties);self.assertTrue(all(x['demand'] is None for x in ties))
        d['interfaces'][2]['capacity_checks']=deepcopy(v['capacity_checks'])
        r,_=self.solve(d)
        self.assertEqual(r['interfaces'][2]['capacity_checks'][0]['status'],'unassessed')
    def test_payload_wrench_and_mass(self):
        d=cabinet();d['payloads'][0]['com_offset_m']=[.2,.1,0];m=compile_model(d)
        load=m['loads'][-1];self.assertEqual(load['values'][:3],[0,0,-196.13299999999998])
        self.near(load['values'][3],-19.6133);self.near(load['values'][4],39.2266)
        self.assertEqual(d['model']['loads'],[])
    def test_invalid_descriptions(self):
        mutations=[lambda d:d.update(length_unit='mm'),lambda d:d.update(coordinate_system='mm'),
                   lambda d:d['parts'].append(deepcopy(d['parts'][0])),
                   lambda d:d['parts'][2].update(member_ids=[]),
                   lambda d:d['interfaces'].pop(),lambda d:d['interfaces'][0].update(behavior='contact'),
                   lambda d:d['payloads'][0].update(mass_kg=-1),
                   lambda d:d['model'].update(profile='shell_3d'),
                   lambda d:d['interfaces'][0].update(stack=['missing','body'])]
        for mutate in mutations:
            d=cabinet();mutate(d)
            with self.assertRaises(Refusal):validate(d)
        d=cabinet();d['interfaces'][0]['capacity_checks']=[dict(id='bad',quantity='shear_n',allowable=10,basis='supplied_allowable',source='test',installation_ref='wrong')]
        with self.assertRaises(Refusal):validate(d)
        with self.assertRaises(Refusal):decode(b'{"id":1,"id":2}')
        with self.assertRaises(Refusal):decode(b'{"n":NaN}')
    def test_publication_and_read_integrity(self):
        d=cabinet();r,p=self.solve(d)
        with self.assertRaises(Refusal):run(p/'assembly.json',BINARY,p)
        (p/'REPORT.md').write_text('changed')
        with self.assertRaises(Refusal):read(p)
        d=cabinet();d['model']['supports']=[]
        f=self.root/'bad.json';f.write_bytes(encode(d));out=self.root/'refused'
        with self.assertRaises(Refusal):run(f,BINARY,out)
        self.assertFalse(out.exists());self.assertFalse(list(self.root.glob('.mounting-*')))
    def test_cli(self):
        d=cabinet();p=self.root/'cli.json';p.write_bytes(encode(d))
        cli=Path(__file__).resolve().parents[1]/'tools/mounting_assembly.py'
        a=subprocess.run([sys.executable,'-B',str(cli),'validate',str(p)],capture_output=True,text=True)
        self.assertEqual(a.returncode,0,a.stdout+a.stderr)
        self.assertEqual(json.loads(a.stdout)['native_admission'],'not_run')


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--binary',type=Path,required=True)
    args,rest=parser.parse_known_args();BINARY=args.binary.resolve();unittest.main(argv=[sys.argv[0]]+rest)
