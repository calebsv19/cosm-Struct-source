"""Rigid-body spring, static-wrench and transactional drawer reference suite."""
import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from drawer.document import reference,validate
from drawer.author import compile_assembly
from drawer.run import run,read
from mounting_assembly import read as read_mounting
from ss4.contracts import encode,Refusal
from test_mounting_assembly import solve_dense
BINARY=None


def rigid_oracle(d,c):
    """Independent rigid drawer with 4 fixed-ground translational springs."""
    assert d['cabinet']['support_mode']=='fixed_fixture'
    g=d['geometry'];K=[[0.]*6 for _ in range(6)];maps={}
    for side,sign in [('left',-1),('right',1)]:
        for i,x in enumerate((0,g['mount_span_m'])):
            r=[x-c['extension_m'],sign*g['slide_spacing_m']/2,0]
            skew=[[0,r[2],-r[1]],[-r[2],0,r[0]],[r[1],-r[0],0]]
            h=[[float(i==j) for j in range(3)]+skew[i] for i in range(3)]
            k=c['slide_stiffness_n_per_m'][side];maps['slide_'+side+str(i)]=(h,k)
            for i in range(6):
                for j in range(6):K[i][j]+=sum(h[a][i]*k[a]*h[a][j] for a in range(3))
    force=[0.]*6
    for p in [d['drawer'],*d['contents']]:
        f=[p['mass_kg']*a for a in d['acceleration_m_s2']]
        r=p['com_m'];moment=[r[1]*f[2]-r[2]*f[1],r[2]*f[0]-r[0]*f[2],r[0]*f[1]-r[1]*f[0]]
        force=[a+b for a,b in zip(force,f+moment)]
    q=solve_dense(K,force)
    return q,{key:[-k[i]*sum(h[i][j]*q[j] for j in range(6)) for i in range(3)] for key,(h,k) in maps.items()}


class DrawerTests(unittest.TestCase):
    def setUp(self):self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);self.serial=0
    def tearDown(self):self.tmp.cleanup()
    def solve(self,d):
        self.serial+=1;case=self.root/('study%d.json'%self.serial);case.write_bytes(encode(d));output=self.root/('study%d'%self.serial)
        return run(case,BINARY,output),output
    def close(self,a,b,rel=2e-8,abs_=1e-10):self.assertTrue(math.isclose(a,b,rel_tol=rel,abs_tol=abs_),(a,b))
    def test_all_positions_independent_rigid_spring_solution(self):
        for unequal in (False,True):
            d=reference();d['cabinet']['support_mode']='fixed_fixture'
            if unequal:
                d['acceleration_m_s2']=[2,-1,-9.80665];d['contents'][0]['com_m']=[.31,-.13,.09]
                for c in d['configurations']:c['slide_stiffness_n_per_m']['right']=[3e5,7e5,4e5]
            r,_=self.solve(d)
            for c,actual in zip(d['configurations'],r['configurations']):
                q,forces=rigid_oracle(d,c)
                for a,b in zip(q,actual['drawer_datum_displacement']):self.close(a,b)
                front=next(p for p in actual['drawer_response_points'] if p['id']=='front_center')
                expected_front=[q[0],q[1]+q[5]*d['geometry']['drawer_length_m'],q[2]-q[4]*d['geometry']['drawer_length_m']]
                for a,b in zip(front['displacement_m'],expected_front):self.close(a,b)
                self.close(actual['maximum_drawer_translation_m'],max(p['translation_m'] for p in actual['drawer_response_points']))
                for side in actual['slides']:
                    for mount in side['mounts']:
                        for a,b in zip(mount['force_on_drawer_n'],forces[mount['interface_id']]):self.close(a,b)
    def test_vertical_statics_and_extension_moment(self):
        d=reference();d['cabinet']['support_mode']='fixed_fixture';r,_=self.solve(d);W=25*9.80665
        for c in r['configurations']:
            self.close(c['slides'][0]['force_on_drawer_n'][2],W*(.5-.08/.5))
            self.close(c['slides'][1]['force_on_drawer_n'][2],W*(.5+.08/.5))
            self.close(c['applied_moment_about_cabinet_center_nm'][1],W*c['extension_m'])
            # Equal four-corner spring reference: roll and pitch add linearly.
            for s,sgn in zip(c['slides'],(-1,1)):
                for mount,index in zip(s['mounts'],(0,1)):
                    target=W/4+sgn*W*.08/(2*.5)+(1 if index else -1)*W*c['extension_m']/(2*.4)
                    self.close(mount['force_on_drawer_n'][2],target)
        self.assertTrue(any(m['vertical_state']=='requires_downward_restraint_on_drawer' for s in r['configurations'][-1]['slides'] for m in s['mounts']))
    def test_symmetric_centered_pair(self):
        d=reference();d['contents'][0]['com_m'][1]=0;r,_=self.solve(d)
        for c in r['configurations']:
            self.close(c['slides'][0]['vertical_load_fraction'],.5);self.close(c['slides'][1]['vertical_load_fraction'],.5)
            self.assertLess(c['moment_balance_relative'],1e-10);self.assertLess(c['force_balance_relative'],1e-10)
    def test_elastic_mount_path_and_force_moment_closure(self):
        d=reference();r,out=self.solve(d)
        for c in r['configurations']:
            self.assertEqual(len(c['cabinet_mounts']),4)
            self.assertLess(c['force_balance_relative'],1e-9);self.assertLess(c['moment_balance_relative'],1e-9)
            native=read_mounting(out/'cases'/c['id']);m=compile_assembly(d,next(v for v in d['configurations'] if v['id']==c['id']))['model']
            xyz={n['id']:n['xyz_m'] for n in m['nodes']}
            # External support wrench independently balances rail and drawer gravity.
            reaction=[0.]*3;moment=[0.]*3
            for s in native['supports']:
                f=s['aggregate_nodal_constraint_reaction'];p=xyz[s['node']]
                for i in range(3):reaction[i]+=f[i]
                cross=[p[1]*f[2]-p[2]*f[1],p[2]*f[0]-p[0]*f[2],p[0]*f[1]-p[1]*f[0]]
                for i in range(3):moment[i]+=cross[i]+f[i+3]
            self.close(reaction[2],native['total_modeled_mass_kg']*9.80665)
            payload=c['payload_com_world_m'];rail_mass=native['total_modeled_mass_kg']-c['payload_mass_kg']
            self.close(moment[1],-9.80665*(c['payload_mass_kg']*payload[0]+rail_mass*.2))
    def test_mount_and_extension_stiffness_sensitivity(self):
        d=reference();base,_=self.solve(d);soft=deepcopy(d)
        soft['cabinet']['mount_stiffness']=[v*.1 for v in soft['cabinet']['mount_stiffness']]
        softer,_=self.solve(soft)
        self.assertGreater(softer['configurations'][-1]['payload_com_translation_m'],base['configurations'][-1]['payload_com_translation_m'])
        c=d['configurations'][-1];c['slide_stiffness_n_per_m']={k:[v*.25 for v in a] for k,a in c['slide_stiffness_n_per_m'].items()}
        changed,_=self.solve(d)
        self.assertGreater(changed['configurations'][-1]['payload_com_translation_m'],base['configurations'][-1]['payload_com_translation_m'])
        self.assertEqual(changed['configurations'][0],base['configurations'][0])
    def test_separate_mass_and_zero_acceleration(self):
        d=reference();d['contents']=[];r,_=self.solve(d)
        self.close(r['configurations'][0]['payload_mass_kg'],5)
        d['acceleration_m_s2']=[0,0,0];r,_=self.solve(d)
        for c in r['configurations']:
            self.close(c['payload_com_translation_m'],0);self.close(c['slide_strain_energy_j'],0)
            self.assertIsNone(c['slides'][0]['vertical_load_fraction'])
    def test_passive_energy_against_independent_work(self):
        d=reference();d['cabinet']['support_mode']='fixed_fixture';r,_=self.solve(d)
        for c in r['configurations']:
            work=sum(a*b for a,b in zip(c['applied_force_n']+c['applied_moment_about_drawer_datum_nm'],c['drawer_datum_displacement']))
            self.close(c['slide_strain_energy_j'],.5*work)
            self.close(c['total_strain_energy_j'],c['slide_strain_energy_j'])
    def test_ratings_are_retained_not_inferred_or_summed(self):
        d=reference()
        for s in d['slides']:s['rating']=dict(status='supplied',rated_load_n=1,scope='pair',source='Deliberately inapplicable synthetic rating',conditions='Only a different length/mount/load pattern')
        r,_=self.solve(d)
        for c in r['configurations']:
            for s in c['slides']:
                self.assertEqual(s['hardware']['rating']['rated_load_n'],1)
                self.assertIsNone(s['rating_utilization']);self.assertEqual(s['rating_applicability'],'unassessed_installation_and_load_conditions')
            self.assertEqual(c['structural_adequacy'],'unassessed')
    def test_response_limit_and_order_independence(self):
        d=reference();a,_=self.solve(d);d['configurations'].reverse();b,_=self.solve(d)
        self.assertEqual({v['id']:v for v in a['configurations']},{v['id']:v for v in b['configurations']})
        d['response_displacement_limit_m']=1e-10;b,_=self.solve(d)
        self.assertTrue(all(v['response_displacement_screen']=='exceeds_authored_limit' for v in b['configurations']))
    def test_strict_description_refusals(self):
        mutations=[lambda d:d['geometry'].update(mount_span_m=0),lambda d:d['configurations'][0].update(extension_m=-.1),
                   lambda d:d['configurations'][-1].update(extension_m=1),lambda d:d['slides'].pop(),
                   lambda d:d['slides'][0].update(orientation='flat_mount'),lambda d:d['drawer'].update(mass_kg=0),
                   lambda d:d['contents'][0].update(id='drawer_body'),lambda d:d['configurations'].append(deepcopy(d['configurations'][0])),
                   lambda d:d['configurations'][0]['slide_stiffness_n_per_m']['left'].__setitem__(0,0),
                   lambda d:d['cabinet'].update(composite_action='full'),lambda d:d['slides'][0]['rating'].update(status='supplied')]
        for mutate in mutations:
            d=reference();mutate(d)
            with self.assertRaises(Refusal):validate(d)
    def test_immutable_publication_and_integrity(self):
        d=reference();r,out=self.solve(d);self.assertEqual(read(out),r)
        with self.assertRaises(Refusal):run(out/'study.json',BINARY,out)
        (out/'cases/closed/REPORT.md').write_text('changed')
        with self.assertRaises(Refusal):read(out)
    def test_mid_study_failure_is_atomic(self):
        import drawer.run as owner
        d=reference();p=self.root/'failure.json';p.write_bytes(encode(d));out=self.root/'failure'
        real=owner.run_mounting;calls=[]
        def fail_later(*args):
            calls.append(args)
            if len(calls)==2:raise Refusal('worker_failure','Injected second-configuration failure')
            return real(*args)
        with patch.object(owner,'run_mounting',side_effect=fail_later):
            with self.assertRaises(Refusal):owner.run(p,BINARY,out)
        self.assertFalse(out.exists());self.assertFalse(list(self.root.glob('.drawer-*')))
    def test_sampled_extension_sweep(self):
        d=reference();d['cabinet']['support_mode']='fixed_fixture';template=d['configurations'][0]
        d['configurations']=[dict(deepcopy(template),id='position'+str(i),extension_m=.05*i) for i in range(10)]
        r,_=self.solve(d);motions=[]
        for source,c in zip(d['configurations'],r['configurations']):
            q,_=rigid_oracle(d,source)
            for a,b in zip(q,c['drawer_datum_displacement']):self.close(a,b)
            motions.append(c['payload_com_translation_m'])
        self.assertEqual(motions,sorted(motions))

    def test_mixed_native_identity_is_atomic(self):
        import drawer.run as owner
        d=reference();p=self.root/'mixed.json';p.write_bytes(encode(d));out=self.root/'mixed';real=owner.run_mounting;calls=[]
        def changed(*args):
            n=real(*args);calls.append(1)
            if len(calls)==2:n['identity']['native']['binary_sha256']='0'*64
            return n
        with patch.object(owner,'run_mounting',side_effect=changed):
            with self.assertRaises(Refusal):owner.run(p,BINARY,out)
        self.assertFalse(out.exists());self.assertFalse(list(self.root.glob('.drawer-*')))

    def test_native_refusal_is_atomic(self):
        d=reference();d['cabinet']['material']['poisson_ratio']=.9
        with self.assertRaises(Refusal):self.solve(d)
        self.assertFalse(list(self.root.glob('.drawer-*')))
    def test_cli_roundtrip(self):
        cli=Path(__file__).resolve().parents[1]/'tools/drawer_support.py';p=self.root/'cli.json';out=self.root/'cli'
        def command(*args):return subprocess.run([sys.executable,'-B',str(cli),*map(str,args)],capture_output=True,text=True)
        self.assertEqual(command('author','--output',p).returncode,0)
        self.assertNotEqual(command('author','--output',p).returncode,0)
        self.assertEqual(command('validate',p).returncode,0)
        a=command('run',p,'--binary',BINARY,'--output',out);self.assertEqual(a.returncode,0,a.stdout)
        b=command('read',out);self.assertEqual(b.returncode,0,b.stdout);self.assertEqual(json.loads(a.stdout),json.loads(b.stdout))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);a,rest=p.parse_known_args();BINARY=a.binary.resolve()
    unittest.main(argv=[sys.argv[0]]+rest)
