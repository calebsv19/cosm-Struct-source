"""Independent layer-series/parallel references, limits and source compatibility."""
import argparse
from copy import deepcopy
import math
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from mounting.document import compile_model, validate
from mounting.compare import compare
from mounting_assembly import run, read
from ss4.contracts import Refusal, encode
from mounting_layer_fixtures import layered
from mounting_fixtures import cabinet, transform
from test_mounting_assembly import rigid_reference

BINARY = None


def equivalent_reference(d):
    # Independently form effective k = modulus*A/t + bypass k for the analytical
    # rigid-body spring reference. No production compiler/stiffness helper used.
    d=deepcopy(d)
    for g in d['compliant_interfaces']:
        l=g['layer'];values=[l['normal_modulus_pa'],*l['shear_moduli_pa']]
        k=[values[i]*l['area_m2']/l['thickness_m']+sum(p['stiffness_n_per_m'][i] for p in g['bypasses']) for i in range(3)]
        j=next(x for x in d['model']['connections'] if x['id']==g['interface_id'])
        j['stiffness']=k+[0,0,0]
    return rigid_reference(d)


class LayerTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);self.serial=0
    def tearDown(self):self.tmp.cleanup()
    def solve(self,d):
        self.serial+=1;case=self.root/('case%d.json'%self.serial);case.write_bytes(encode(d));out=self.root/('run%d'%self.serial)
        return run(case,BINARY,out),out
    def near(self,a,b,tol=2e-8):self.assertLessEqual(abs(a-b),tol*max(1,abs(a),abs(b)),(a,b))
    def test_series_parallel_analytical(self):
        for bypass in (False,True):
            for mode in ('gravity','mixed','unequal'):
                with self.subTest(bypass=bypass,mode=mode):
                    d=layered(True,bypass)
                    if mode!='gravity':
                        d['model']['gravity_m_s2']=[2,-3,-9.80665];d['payloads'][0]['com_offset_m']=[.1,.13,.02]
                    if mode=='unequal':
                        d['compliant_interfaces'][0]['layer']['area_m2']*=.3
                        d['compliant_interfaces'][1]['layer']['shear_moduli_pa']=[.1e6,.6e6]
                    q,forces=equivalent_reference(d);r,_=self.solve(d)
                    actual=next(x['displacement'] for x in r['nodes'] if x['id']=='cabinet')
                    for x,y in zip(q,actual):self.near(x,y,2e-9)
                    for v in r['interfaces']:
                        if v['id'] not in forces:continue
                        for x,y in zip(v['force_on_a_local'][:3],forces[v['id']]):self.near(x,y)
                        c=v['compliance'];delta=v['relative_displacement']
                        for path in c['paths']:
                            for i in range(3):self.near(path['force_on_a_local'][i],path['stiffness_n_per_m'][i]*delta[i])
                            self.near(path['strain_energy_j'],.5*sum(path['stiffness_n_per_m'][i]*delta[i]**2 for i in range(3)))
                        self.near(c['strain_energy_j'],.5*sum(x*y for x,y in zip(v['force_on_a_local'],delta)))
                        for i in range(3):self.near(sum(p['force_on_a_local'][i] for p in c['paths']),v['force_on_a_local'][i])
                        g=next(g for g in d['compliant_interfaces'] if g['interface_id']==v['id']);l=g['layer']
                        moduli=[l['normal_modulus_pa'],*l['shear_moduli_pa']]
                        layer_k=[e*l['area_m2']/l['thickness_m'] for e in moduli]
                        expected_k=[layer_k]+[p['stiffness_n_per_m'] for p in g['bypasses']]
                        for path,k in zip(c['paths'],expected_k):
                            for i in range(3):self.near(path['force_on_a_local'][i],forces[v['id']][i]*k[i]/sum(row[i] for row in expected_k))
    def test_stiff_thin_and_bypass_limits(self):
        baseline=layered(True,False);r,_=self.solve(baseline)
        for factor in (10,1000):
            d=deepcopy(baseline)
            for g in d['compliant_interfaces']:g['layer']['thickness_m']/=factor
            q,_=equivalent_reference(d);b,_=self.solve(d)
            for x,y in zip(q,next(n['displacement'] for n in b['nodes'] if n['id']=='cabinet')):self.near(x,y)
            self.assertLess(sum(v['compliance']['strain_energy_j'] for v in b['interfaces'] if 'compliance' in v),
                            sum(v['compliance']['strain_energy_j'] for v in r['interfaces'] if 'compliance' in v))
            stiff=deepcopy(baseline)
            for g in stiff['compliant_interfaces']:
                g['layer']['normal_modulus_pa']*=factor;g['layer']['shear_moduli_pa']=[x*factor for x in g['layer']['shear_moduli_pa']]
            stiff_result,_=self.solve(stiff)
            for x,y in zip(b['nodes'],stiff_result['nodes']):
                for u,v in zip(x['displacement'],y['displacement']):self.near(u,v)
            self.assertEqual(compile_model(d)['nodes'],d['model']['nodes'])
        d=layered(True,True)
        for g in d['compliant_interfaces']:g['bypasses'][0]['stiffness_n_per_m']=[1e9]*3
        b,_=self.solve(d)
        for v in b['interfaces']:
            if 'compliance' in v:
                for value in v['compliance']['paths'][1]['component_force_fraction']:
                    if value is not None:self.assertGreater(value,.999)
    def test_envelope_and_tension_diagnostics(self):
        d=layered(False,True)
        for g in d['compliant_interfaces']:g['layer']['maximum_abs_strain']=1e-6
        r,_=self.solve(d);groups=[x['compliance'] for x in r['interfaces'] if 'compliance' in x]
        self.assertTrue(all(x['diagnostics']['linear_strain_screen']=='outside_authored_range' for x in groups))
        self.assertTrue(any(x['diagnostics']['normal_state']=='tension_requires_bond_or_precompression' for x in groups))
        self.assertTrue(any(x['diagnostics']['normal_state']=='compression' for x in groups))
        self.assertEqual(r['structural_adequacy'],'unassessed')
    def test_covariance_and_material_sensitivity(self):
        d=layered();a,pa=self.solve(d);angle=.43;c=math.cos(angle);s=math.sin(angle)
        b,_=self.solve(transform(d,[[c,-s*c,s*s],[s,c*c,-c*s],[0,s,c]],[2,-4,3]))
        self.near(a['strain_energy_j'],b['strain_energy_j'])
        for x,y in zip(a['interfaces'],b['interfaces']):
            if x['demand'] is not None:
                for q in x['demand']:self.near(x['demand'][q],y['demand'][q])
        soft=deepcopy(d)
        for g in soft['compliant_interfaces']:
            g['layer']['normal_modulus_pa']/=10;g['layer']['shear_moduli_pa']=[v/10 for v in g['layer']['shear_moduli_pa']]
        b,pb=self.solve(soft);v=compare(a,b,d,soft)
        self.assertEqual(len(v['changed_connections']),4)
        self.assertTrue(any('path_changes' in row for row in v['interface_changes']))
        self.assertGreater(v['candidate_maximum_nodal_translation_m'],v['baseline_maximum_nodal_translation_m'])
        self.assertEqual(read(pa),a);self.assertEqual(read(pb),b)
        wrong=deepcopy(soft);wrong['compliant_interfaces'][0]['layer']['area_m2']*=2
        with self.assertRaises(Refusal):compare(a,b,d,wrong)
    def test_refusals_and_expansion(self):
        edits=[lambda d:d['compliant_interfaces'][0]['layer'].update(normal_behavior='compression_only'),
               lambda d:d['compliant_interfaces'][0]['layer'].update(thickness_m=0),
               lambda d:d['compliant_interfaces'][0]['layer'].update(area_m2=-1),
               lambda d:d['compliant_interfaces'][0]['layer'].update(normal_modulus_pa=1e308,thickness_m=1e-300),
               lambda d:d['compliant_interfaces'][0]['layer'].update(shear_moduli_pa=[1,0]),
               lambda d:d['compliant_interfaces'][0]['bypasses'][0].update(stiffness_n_per_m=[0,-1,0]),
               lambda d:d['compliant_interfaces'][0]['bypasses'][0].update(stiffness_n_per_m=[0,0,0]),
               lambda d:d['compliant_interfaces'][0].update(interface_id='missing'),
               lambda d:d['compliant_interfaces'].append(deepcopy(d['compliant_interfaces'][0])),
               lambda d:d['compliant_interfaces'].pop(),
               lambda d:d['model']['connections'][1].update(stiffness=[1,1,1,0,0,0])]
        for edit in edits:
            d=layered();edit(d)
            with self.assertRaises(Refusal):validate(d)
        d=layered();m=compile_model(d)
        self.assertEqual(len(m['connections']),len(d['model']['connections'])+4)
        self.assertTrue(all(j['stiffness'][:3]!=[0,0,0] for j in m['connections'] if j['kind']==1))
        # Direction-selective bypasses select only the native active axes.
        d['compliant_interfaces'][0]['bypasses'][0]['stiffness_n_per_m']=[1e6,0,0]
        m=compile_model(d);self.assertEqual(next(j['dof_mask'] for j in m['connections'] if j['id']=='bypass_pad_r00_bolt'),1)
        d=layered();g=d['compliant_interfaces'][0]
        for i in range(9):
            v=deepcopy(next(x for x in d['interfaces'] if x['id']==g['interface_id']));j=deepcopy(next(x for x in d['model']['connections'] if x['id']==v['connection_id']))
            v['id']=v['connection_id']=j['id']='extra%d'%i;d['interfaces'].append(v);d['model']['connections'].append(j)
            extra=deepcopy(g);extra['id']='extra%d'%i;extra['interface_id']=v['id'];d['compliant_interfaces'].append(extra)
        for g in d['compliant_interfaces']:
            g['bypasses']=[dict(g['bypasses'][0],id='p%d'%i) for i in range(4)]
        with self.assertRaises(Refusal) as error:validate(d)
        self.assertEqual(error.exception.status,'capacity')
    def test_legacy_compilation(self):
        d=cabinet();m=compile_model(d)
        self.assertEqual(m['connections'],d['model']['connections'])
        result, output = self.solve(d)
        self.assertEqual(read(output),result)
        self.assertTrue(all('compliance' not in v for v in result['interfaces']))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);args,rest=p.parse_known_args()
    BINARY=args.binary.resolve();unittest.main(argv=[sys.argv[0]]+rest)
