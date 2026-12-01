"""Independent thermal references, design tradeoffs and retained identity checks."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from design_comparison.document import validate, thermal_input
from design_comparison.run import prepare, read, run, sources
from mounting.compare import compare as sensitivity
from mounting.document import compile_model
from mounting_fixtures import cabinet, basis, transform
from ss4.contracts import Refusal, decode, digest, encode
BINARY = None


def fixture(root, assembly=None):
    a = assembly or cabinet()
    g = dict(schema='structural_sim_geometry_reference_v1', reference=a['reference'], entities=['synthetic_bay'],
             geometry=dict(description='Synthetic reference only, not actual101 geometry'))
    path = root/'geometry-source.json'; path.write_bytes(encode(g))
    variants = []
    for key in ('baseline', 'candidate'):
        variants.append(dict(id=key, assembly=deepcopy(a), space_envelope=dict(wall_x_m=-.1, opposite_wall_x_m=2,
                             inner_face_x_m=.5, inward_sign=1, node_ids=[n['id'] for n in a['model']['nodes']], basis=basis()),
                             geometry_links=[dict(part_id=p['id'], source_entity='synthetic_bay', basis=basis()) for p in a['parts']]))
    return dict(schema='structural_sim_design_comparison_v1', id='design_reference', geometry=dict(path=path.name,sha256=digest(path.read_bytes())), variants=variants)


def thermal(root, d, v, delta=40):
    a = v['assembly']
    t = dict(schema='structural_sim_thermal_interface_inputs_v1', reference=a['reference'],
             members=[dict(member=m['id'], material_id=m['material'], temperature_k=293.15+delta, stress_free_temperature_k=293.15,
                           expansion_per_k=12e-6, basis=basis(), property_basis=basis('Assumed constant properties at prescribed temperature')) for m in a['model']['members']],
             interfaces=[dict(interface_id=i['id'], side_a_temperature_k=293.15+delta, side_b_temperature_k=293.15,
                              fastener_paths='unknown', basis=basis()) for i in a['interfaces']])
    p = root/(v['id']+'-thermal-source.json'); p.write_bytes(encode(t));v['thermal_source']=dict(path=p.name,sha256=digest(p.read_bytes()))
    return t


def bar(restrained=False):
    a = cabinet(); old = a['model']; sec = deepcopy(old['sections'][0]); mat = deepcopy(old['materials'][0])
    a['payloads'] = []; a['interfaces'] = [deepcopy(a['interfaces'][0])]
    a['interfaces'][0].update(id='tie',connection_id='tie',stack=['rail','body'],behavior='exact_tie')
    a['parts'] = [dict(id='rail',role='furring',node_ids=['a','b'],member_ids=['bar'],basis=basis(),source_refs=[]),
                  dict(id='body',role='body_support',node_ids=['c'],member_ids=[],basis=basis(),source_refs=[])]
    a['model'] = dict(schema=old['schema'],profile='frame_3d',coordinate_system=old['coordinate_system'],length_unit='m',gravity_m_s2=[0,0,0],
                     materials=[mat],sections=[sec],nodes=[dict(id='a',xyz_m=[0,0,0]),dict(id='b',xyz_m=[2,0,0]),dict(id='c',xyz_m=[2,0,0])],
                     members=[dict(id='bar',node_a='a',node_b='b',material=mat['id'],section=sec['id'],local_y_hint=[0,1,0],release_a=0,release_b=0,deflection_limit_m=.1)],
                     connections=[dict(id='tie',node_a='b',node_b='c',kind=0,dof_mask=63,axis_x=[1,0,0],local_y_hint=[0,1,0],offset_a_m=[0,0,0],offset_b_m=[0,0,0],stiffness=[0]*6)],
                     panels=[], supports=[dict(id='root',node='a',dof_mask=63)]+([dict(id='end',node='b',dof_mask=1)] if restrained else []),loads=[])
    return a


class DesignComparisonTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.root = Path(self.tmp.name)
    def tearDown(self): self.tmp.cleanup()
    def solve(self,d):
        p=self.root/'request.json';p.write_bytes(encode(d));return run(p,BINARY,self.root/'result')
    def test_mass_space_and_member_geometry_tradeoffs(self):
        d=fixture(self.root);v=d['variants'][1];v['space_envelope']['inner_face_x_m']=.6
        s=v['assembly']['model']['sections'][0];s['area_m2']*=2;s['iy_m4']*=2;s['iz_m4']*=2;s['torsion_j_m4']*=2
        r=self.solve(d);a,b=r['variants'];self.assertAlmostEqual(b['modeled_mass_kg']-a['modeled_mass_kg'],1.52)
        self.assertAlmostEqual(r['changes'][0]['remaining_width_delta_m'],-.1)
        self.assertEqual(b['part_dimensions'][2]['members'][0]['length_m'],.5)
        self.assertEqual(read(self.root/'result'),r)
    def test_free_and_restrained_thermal_reference(self):
        for fixed in (False,True):
            with self.subTest(restrained=fixed), tempfile.TemporaryDirectory(dir=self.root) as td:
                root=Path(td);a=bar(fixed);d=fixture(root,a)
                for v in d['variants']:
                    v['space_envelope'].update(inner_face_x_m=2,opposite_wall_x_m=3)
                    thermal(root,d,v)
                p=root/'request.json';p.write_bytes(encode(d));r=run(p,BINARY,root/'result')
                raw=decode((root/'result/baseline.thermal.json').read_bytes())
                end=next(n for n in raw['nodes'] if n['id']=='b')
                if fixed:
                    expected=-a['model']['materials'][0]['youngs_modulus_pa']*12e-6*40
                    self.assertAlmostEqual(raw['members'][0]['mean_elastic_axial_strain'],-12e-6*40,places=12)
                    self.assertAlmostEqual(raw['members'][0]['end_forces'][6],expected*a['model']['sections'][0]['area_m2'],places=6)
                    self.assertAlmostEqual(end['displacement'][0],0,places=12)
                else:
                    self.assertAlmostEqual(end['displacement'][0],12e-6*40*2,places=12)
                    self.assertLess(abs(raw['members'][0]['end_forces'][6]),1e-7)
                self.assertEqual(r['variants'][0]['thermal_interface_evidence']['interfaces'][0]['fastener_paths'],'unknown')
    def test_zero_delta_parity(self):
        d=fixture(self.root)
        for v in d['variants']:thermal(self.root,d,v,0)
        r=self.solve(d)
        for v in r['variants']:self.assertLess(v['thermal_increment_maximum_nodal_translation_m'],1e-12)
    def test_revision_frame_and_load_refusal(self):
        for kind in ('revision','frame','load','payload'):
            d=fixture(self.root);v=d['variants'][1]['assembly']
            if kind in ('revision','frame'):v['reference'][kind]='other'
            elif kind=='load':v['model']['gravity_m_s2'][2]*=2
            else:v['payloads'][0]['mass_kg']*=2
            with self.subTest(kind=kind),self.assertRaises(Refusal):validate(d)
    def test_stale_geometry_and_entity_refusal(self):
        d=fixture(self.root);p=self.root/'geometry-source.json';p.write_bytes(p.read_bytes()+b' ')
        with self.assertRaises(Refusal):sources(d,self.root)
        d=fixture(self.root);d['variants'][0]['geometry_links'][0]['source_entity']='absent'
        with self.assertRaises(Refusal):prepare(d,sources(d,self.root))
    def test_opposite_wall_space_direction(self):
        d=fixture(self.root)
        for v in d['variants']:
            v['space_envelope'].update(wall_x_m=.1,opposite_wall_x_m=-2,inner_face_x_m=-.5,inward_sign=-1)
            v['assembly']=transform(v['assembly'],[[-1,0,0],[0,-1,0],[0,0,1]],[0,0,0])
        validate(d)
        self.assertEqual(d['variants'][0]['space_envelope']['inward_sign'],-1)
        r=self.solve(d);self.assertAlmostEqual(r['variants'][0]['remaining_width_m'],1.5)
    def test_source_reference_refusal(self):
        d=fixture(self.root);p=self.root/'geometry-source.json';g=decode(p.read_bytes());g['reference']['revision']='2';p.write_bytes(encode(g));d['geometry']['sha256']=digest(p.read_bytes())
        with self.assertRaises(Refusal):prepare(d,sources(d,self.root))
    def test_thermal_input_coverage_material_and_units(self):
        d=fixture(self.root);v=d['variants'][0];t=thermal(self.root,d,v)
        for field in ('missing','duplicate','temperature','material','bridge','extra'):
            x=deepcopy(t)
            if field=='missing':x['members'].pop()
            if field=='duplicate':x['members'][1]=deepcopy(x['members'][0])
            if field=='temperature':x['members'][0]['temperature_k']=-10
            if field=='material':x['members'][0]['material_id']='different'
            if field=='bridge':x['interfaces'][0]['fastener_paths']='isolated'
            if field=='extra':x['members'][0]['temperature_c']=20
            with self.subTest(field=field),self.assertRaises(Refusal):thermal_input(x,v['assembly'])
    def test_stale_thermal_refusal(self):
        d=fixture(self.root);thermal(self.root,d,d['variants'][0]);p=self.root/'baseline-thermal-source.json';p.write_bytes(p.read_bytes()+b' ')
        with self.assertRaises(Refusal):self.solve(d)
        self.assertFalse((self.root/'result').exists())
    def test_envelope_links_and_bounds(self):
        for field in ('space','duplicate','part'):
            d=fixture(self.root);v=d['variants'][0]
            if field=='space':v['space_envelope']['inner_face_x_m']=0
            if field=='duplicate':v['space_envelope']['node_ids'].append(v['space_envelope']['node_ids'][0])
            if field=='part':v['geometry_links'].pop()
            with self.subTest(field=field),self.assertRaises(Refusal):validate(d)
    def test_tampered_bundle_and_derived_result(self):
        d=fixture(self.root);self.solve(d);out=self.root/'result';p=out/'result.json';r=decode(p.read_bytes());r['variants'][0]['modeled_mass_kg']+=1;p.write_bytes(encode(r))
        with self.assertRaises(Refusal):read(out)
        # Rehashing the manifest must not hide inconsistent derived metrics.
        m=decode((out/'manifest.json').read_bytes());m['files']['result.json']=digest(p.read_bytes());(out/'manifest.json').write_bytes(encode(m))
        with self.assertRaises(Refusal):read(out)
    def test_output_conflict_and_native_failure_atomicity(self):
        d=fixture(self.root);self.solve(d);before=(self.root/'result/manifest.json').read_bytes()
        with self.assertRaises(Refusal):run(self.root/'request.json',BINARY,self.root/'result')
        self.assertEqual(before,(self.root/'result/manifest.json').read_bytes())
        d['variants'][1]['assembly']['model']['materials'][0]['youngs_modulus_pa']=-1
        p=self.root/'bad.json';p.write_bytes(encode(d))
        with self.assertRaises(Refusal):run(p,BINARY,self.root/'bad-output')
        self.assertFalse((self.root/'bad-output').exists());self.assertFalse(list(self.root.glob('.design-*')))
    def test_native_model_fingerprint_binding(self):
        d=fixture(self.root);self.solve(d);out=self.root/'result';p=out/'baseline.mechanical.json'
        raw=decode(p.read_bytes());raw['input_fingerprint_fnv1a64']='0000000000000000';p.write_bytes(encode(raw))
        manifest=decode((out/'manifest.json').read_bytes());manifest['files'][p.name]=digest(p.read_bytes());(out/'manifest.json').write_bytes(encode(manifest))
        with self.assertRaises(Refusal):read(out)
    def test_thermal_reference_revision_and_source_drift(self):
        d=fixture(self.root);v=d['variants'][0];t=thermal(self.root,d,v);t['reference']=deepcopy(t['reference']);t['reference']['revision']='new'
        with self.assertRaises(Refusal):thermal_input(t,v['assembly'])
    def test_offline_cli_and_source_independence(self):
        d=fixture(self.root);r=self.solve(d);(self.root/'geometry-source.json').unlink()
        p=Path(__file__).resolve().parents[1]/'tools/design_comparison.py'
        call=subprocess.run([sys.executable,'-B',str(p),'read',str(self.root/'result')],capture_output=True,text=True)
        self.assertEqual(call.returncode,0,call.stdout+call.stderr);self.assertEqual(json.loads(call.stdout),r)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--binary',required=True,type=Path);a,rest=p.parse_known_args();BINARY=a.binary.resolve();unittest.main(argv=[sys.argv[0],*rest])
