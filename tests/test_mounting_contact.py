"""Core scalar oracles, physical reconstruction, history and old-case proof."""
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
from mounting.document import compile_model
from mounting_assembly import run,read
from mounting_fixtures import transform
from mounting_contact_fixtures import contact_case
from ss4.contracts import Refusal,encode,decode

BINARY=None;CONTACT=None


class ContactTests(unittest.TestCase):
    def setUp(self):self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);self.serial=0
    def tearDown(self):self.tmp.cleanup()
    def solve(self,d):
        self.serial+=1;p=self.root/('case%d.json'%self.serial);p.write_bytes(encode(d));out=self.root/('run%d'%self.serial)
        return run(p,BINARY,out,CONTACT),out
    def near(self,a,b,tol=2e-7):self.assertLessEqual(abs(a-b),tol*max(1,abs(a),abs(b)),(a,b))
    def core(self,steps,gap=0,mu=0):
        self.serial+=1;p=self.root/('request%d.json'%self.serial)
        request=dict(count=1,compliance=[.001,0,0,0,.001,0,0,0,.001],normal_stiffness=[2000],
                     shear_stiffness=[1000],gap_m=[gap],friction=[mu],free_relative_steps=steps,maximum_iterations=64)
        p.write_bytes(encode(request));r=subprocess.run([str(CONTACT),str(p)],capture_output=True,text=True)
        self.assertEqual(r.returncode,0,r.stdout+r.stderr);return json.loads(r.stdout)['steps']
    def test_opening_reclosure_gap(self):
        free=[[-.1,0,0],[.1,0,0],[-.08,0,0],[0,0,0]]
        for gap in (0,.02):
            for q,s in zip(free,self.core(free,gap)):
                expected=q[0] if q[0]+gap>=0 else (q[0]-.002*1000*gap)/3
                self.near(s['relative_m'][0],expected)
                self.assertLessEqual(s['traction_on_a_local'][0],1e-7)
                if s['mode'][0]==0:self.assertLess(max(abs(v) for v in s['traction_on_a_local']),1e-7)
    def test_preload_then_slip_scalar(self):
        # kb1000, kp2000 and bolt shortening30mm give20N actual clamp.
        r=self.core([[-.03,0,0]],mu=.3)[0];self.near(r['traction_on_a_local'][0],-20)
        self.near(1000*(r['relative_m'][0]+.03),20)
        forces=[0,5,20,20,0,-20,0];steps=[[-.03,v/1000,0] for v in forces];history=self.core(steps,mu=.3)
        z=0;diss=0
        for force,s in zip(forces,history):
            traction=max(-6,min(6,500*(force/1000-z)));q=force/1000-traction/1000
            new_z=q-traction/1000;diss+=traction*(new_z-z);z=new_z
            self.near(s['traction_on_a_local'][1],traction);self.near(s['slip_m'][0][0],z)
            self.near(s['accumulated_dissipation_j'],diss);self.assertGreaterEqual(s['dissipation_increment_j'],0)
    def test_two_direction_slip_reference(self):
        # Independent convex multiplier/bisection oracle with a coupled SPD
        # tangential compliance; normal compression is held independently.
        steps=[[-.03,x,y] for x,y in [(0,0),(.02,.03),(-.03,.01),(.01,-.04),(0,0)]]
        request=dict(count=1,compliance=[.001,0,0,0,.001,.0002,0,.0002,.002],normal_stiffness=[2000],
                     shear_stiffness=[1000],gap_m=[0],friction=[.3],free_relative_steps=steps,maximum_iterations=96)
        p=self.root/'vector.json';p.write_bytes(encode(request));proc=subprocess.run([str(CONTACT),str(p)],capture_output=True,text=True)
        self.assertEqual(proc.returncode,0,proc.stdout+proc.stderr);history=json.loads(proc.stdout)['steps'];z=[0.,0.]
        for free,s in zip(steps,history):
            rhs=[free[1]-z[0],free[2]-z[1]]
            def trial(lam):
                a=.002+lam;b=.0002;c=.003+lam;det=a*c-b*b
                return [(c*rhs[0]-b*rhs[1])/det,(a*rhs[1]-b*rhs[0])/det]
            t=trial(0)
            if math.hypot(*t)>6:
                lo=0;hi=1
                for _ in range(90):
                    mid=(lo+hi)/2
                    if math.hypot(*trial(mid))>6:lo=mid
                    else:hi=mid
                t=trial(hi)
            q=[free[1]-.001*t[0]-.0002*t[1],free[2]-.0002*t[0]-.002*t[1]]
            z=[q[i]-t[i]/1000 for i in range(2)]
            for x,y in zip(t,s['pad_traction_on_a_local'][1:]):self.near(x,y)
            for x,y in zip(z,s['slip_m'][0]):self.near(x,y)
    def test_separate_assembly_subjects(self):
        for shortening,friction in [(0,0),(-.0001,0),(-.0001,.3)]:
            with self.subTest(shortening=shortening,friction=friction):
                result,out=self.solve(contact_case(shortening,friction));self.assertEqual(read(out),result)
                self.assertEqual(len(result['history']),6)
                seated=result['history'][0]
                if shortening:
                    for c in seated['contacts']:
                        self.near(c['normal_compression_n'],66.6666666667)
                        self.near(c['bypasses'][0]['force_on_a_local'][0],66.6666666667)
                else:self.assertTrue(all(c['mode']=='open' for c in seated['contacts']))
                self.assertTrue(any(c['mode']=='open' for h in result['history'][1:] for c in h['contacts']))
                if friction:self.assertTrue(any(c['mode']=='slip' for h in result['history'] for c in h['contacts']))
                for h in result['history']:
                    self.assertLess(h['reconstruction_error_m'],1e-8);self.assertLess(h['equilibrium']['force_relative'],1e-8)
                    for c in h['contacts']:
                        self.assertLessEqual(c['traction_on_a_local'][0],1e-6)
                        self.assertLessEqual(math.hypot(*c['traction_on_a_local'][1:]),c['friction_limit_n']+1e-5)
                        for bolt in c['bypasses']:self.assertGreaterEqual(bolt['force_on_a_local'][0],0)
    def test_rotation_and_repeat_history(self):
        d=contact_case(-.0001,.3);a,_=self.solve(d);c=math.cos(.37);s=math.sin(.37)
        b,_=self.solve(transform(d,[[c,-s*c,s*s],[s,c*c,-c*s],[0,s,c]],[2,-1,3]))
        for x,y in zip(a['history'],b['history']):
            self.near(x['physical_spring_energy_j'],y['physical_spring_energy_j'])
            for u,v in zip(x['contacts'],y['contacts']):
                self.assertEqual(u['mode'],v['mode'])
                for p,q in zip(u['traction_on_a_local'],v['traction_on_a_local']):self.near(p,q)
        c,_=self.solve(d);self.assertEqual(a['history'],c['history'])
    def test_preload_ramp_release(self):
        d=contact_case(-.0001,0);factors=[0,.5,1,.5,0]
        d['contact_history']['steps']=[dict(id='pre%d'%i,load_factor=0,preload_factor=f) for i,f in enumerate(factors)]
        result,_=self.solve(d)
        for f,h in zip(factors,result['history']):
            for c in h['contacts']:
                self.near(c['normal_compression_n'],66.6666666667*f)
                self.near(c['bypasses'][0]['force_on_a_local'][0],66.6666666667*f)
    def test_quasistatic_increment_refinement(self):
        results={}
        for subdivisions in (8,16):
            d=contact_case(-.0001,.3);old=d['contact_history']['steps'];steps=[old[0]]
            for k in range(1,len(old)):
                for i in range(1,subdivisions+1):steps.append(dict(id='s%d_%d'%(k,i),load_factor=old[k-1]['load_factor']+(old[k]['load_factor']-old[k-1]['load_factor'])*i/subdivisions,preload_factor=1))
            d['contact_history']['steps']=steps;results[subdivisions]=self.solve(d)[0]
        error=scale=force_error=force_scale=0
        for k in range(6):
            a=results[8]['history'][k*8];b=results[16]['history'][k*16]
            for x,y in zip(a['nodes'],b['nodes']):
                error=max(error,math.dist(x['displacement'][:3],y['displacement'][:3]));scale=max(scale,math.hypot(*y['displacement'][:3]))
            for x,y in zip(a['contacts'],b['contacts']):
                force_error=max(force_error,math.dist(x['traction_on_a_local'],y['traction_on_a_local']));force_scale=max(force_scale,math.hypot(*y['traction_on_a_local']))
        self.assertLess(error/scale,.01);self.assertLess(force_error/force_scale,.01)
        a=results[8]['algorithmic_accumulated_dissipation_j'];b=results[16]['algorithmic_accumulated_dissipation_j']
        self.assertLess(abs(a-b)/b,.05)
    def test_refusal_is_atomic(self):
        d=contact_case(-.0001,.3);d['contact_history']['maximum_iterations']=1
        p=self.root/'failure.json';p.write_bytes(encode(d));out=self.root/'failure'
        with self.assertRaises(Refusal):run(p,BINARY,out,CONTACT)
        self.assertFalse(out.exists());self.assertFalse(list(self.root.glob('.contact-*')))
        d=contact_case()
        for g in d['compliant_interfaces']:g['bypasses']=[]
        p=self.root/'mechanism.json';p.write_bytes(encode(d));out=self.root/'mechanism'
        with self.assertRaises(Refusal):run(p,BINARY,out,CONTACT)
        self.assertFalse(out.exists())
        for edit in [lambda d:d['contact_history']['steps'][0].update(preload_factor=-1),
                     lambda d:d['compliant_interfaces'][0]['layer'].update(friction_coefficient=-1),
                     lambda d:d['compliant_interfaces'][0]['layer'].update(shear_moduli_pa=[1,2]),
                     lambda d:d['compliant_interfaces'][0]['bypasses'][0].update(normal_rest_shift_m=.001)]:
            d=contact_case();edit(d)
            with self.assertRaises(Refusal):compile_model(d)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--contact-binary',type=Path,required=True)
    args,rest=p.parse_known_args();BINARY=args.binary.resolve();CONTACT=args.contact_binary.resolve();unittest.main(argv=[sys.argv[0]]+rest)
