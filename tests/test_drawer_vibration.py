"""Independent rigid inertia, modes, damped motion and base-excitation references."""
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
from drawer_vibration.document import reference,validate
from drawer_vibration.author import compile_dynamic,baseline_arguments
from drawer_vibration.engine import expand,indices,trajectory,mass_gravity_check
from drawer_vibration.diagnostics import comparison,checks,mode_tracks
from drawer_vibration.run import run,read
from ss4.native import NativeSession
from ss4.contracts import encode,Refusal
from test_mounting_assembly import solve_dense
BINARY=None


def small():
    d=reference();d['static_study']['configurations']=d['static_study']['configurations'][:1]
    d['static_study']['cabinet']['support_mode']='fixed_fixture'
    d['static_study']['contents'][0]['com_m'][1]=0
    d['integration']=dict(duration_s=.02,step_denominators=[2000,4000,8000])
    d['excitation']['history']['knots']=[dict(time_s=t,value=v) for t,v in [(0,0),(.01,1e-6),(.02,0)]]
    return d


def point_velocity(q,r):
    return [q[0]+q[4]*r[2]-q[5]*r[1],q[1]+q[5]*r[0]-q[3]*r[2],q[2]+q[3]*r[1]-q[4]*r[0]]


def quadratic(a,x):return sum(x[i]*a[i*len(x)+j]*x[j] for i in range(len(x)) for j in range(len(x)))


def reference_energy(d,c,q):
    kinetic=elastic=0.;props={p['id']:p['inertia_kg_m2'] for p in d['inertia']}
    for p in [d['static_study']['drawer'],*d['static_study']['contents']]:
        vel=point_velocity(q,p['com_m']);kinetic+=p['mass_kg']*sum(v*v for v in vel)+quadratic(props[p['id']],q[3:])
    g=d['static_study']['geometry']
    for side,sgn in [('left',-1),('right',1)]:
        for x in (0,g['mount_span_m']):
            vel=point_velocity(q,[x-c['extension_m'],sgn*g['slide_spacing_m']/2,0])
            elastic+=sum(k*v*v for k,v in zip(c['slide_stiffness_n_per_m'][side],vel))
    return kinetic,elastic


def smooth(history,t):
    knots=history['knots']
    if t>=knots[-1]['time_s']:return knots[-1]['value'],0.,0.
    for a,b in zip(knots,knots[1:]):
        if a['time_s']<=t<=b['time_s']:
            h=b['time_s']-a['time_s'];s=(t-a['time_s'])/h;v=b['value']-a['value']
            return a['value']+v*(10*s**3-15*s**4+6*s**5),v*(30*s**2-60*s**3+30*s**4)/h,v*(60*s-180*s**2+120*s**3)/h**2
    raise AssertionError(t)


def rk4_base(history,omega,alpha,beta,dt,steps):
    # Independent relative SDOF: absolute mass-proportional damping includes
    # alpha*base_velocity; stiffness-proportional damping acts on relative v.
    y=v=0.;out=[y]
    def rhs(t,q):
        _,bv,ba=smooth(history,t)
        return q[1],-omega*omega*q[0]-(alpha+beta*omega*omega)*q[1]-ba-alpha*bv
    for i in range(steps):
        t=i*dt;k1=rhs(t,(y,v));k2=rhs(t+dt/2,(y+dt*k1[0]/2,v+dt*k1[1]/2))
        k3=rhs(t+dt/2,(y+dt*k2[0]/2,v+dt*k2[1]/2));k4=rhs(t+dt,(y+dt*k3[0],v+dt*k3[1]))
        y+=dt*(k1[0]+2*k2[0]+2*k3[0]+k4[0])/6;v+=dt*(k1[1]+2*k2[1]+2*k3[1]+k4[1])/6;out.append(y)
    return out


class VibrationTests(unittest.TestCase):
    def setUp(self):self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);self.serial=0
    def tearDown(self):self.tmp.cleanup()
    def close(self,a,b,rel=2e-7,abs_=1e-10):self.assertTrue(math.isclose(a,b,rel_tol=rel,abs_tol=abs_),(a,b))
    def baseline(self,d,c=None):
        c=c or d['static_study']['configurations'][0];_,m,p=compile_dynamic(d,c);self.serial+=1;path=self.root/('model%d.json'%self.serial);path.write_bytes(encode(m))
        with NativeSession(BINARY,self.root) as native:b=native.call('dynamic_baseline',baseline_arguments(d,path,p))
        return path,m,p,b
    def study(self,d):
        self.serial+=1;p=self.root/('study%d.json'%self.serial);p.write_bytes(encode(d));out=self.root/('study%d'%self.serial)
        return run(p,BINARY,out),out
    def test_independent_mass_stiffness_and_virtual_work(self):
        d=small();d['static_study']['contents'][0]['com_m']=[.31,-.12,.08]
        path,m,p,b=self.baseline(d);n=b['free_coordinates'];self.assertEqual(n,6)
        T=[[sum(x for j,x in b['expansion'][i] if int(j)==k) for k in range(n)] for i in indices(b,'drawer')]
        for q in ([1,0,0,0,0,0],[0,0,0,1,0,0],[.3,-.7,.4,.2,.5,-.6]):
            red=solve_dense(T,q);mass,stiff=reference_energy(d,d['static_study']['configurations'][0],q)
            self.close(quadratic(b['mass'],red),mass);self.close(quadratic(b['stiffness'],red),stiff)
            self.close(quadratic(b['damping'],red),d['damping']['alpha_m_per_s']*mass+d['damping']['beta_k_s']*stiff)
            expected=sum(v['mass_kg']*sum(a*x for a,x in zip(d['static_study']['acceleration_m_s2'],point_velocity(q,v['com_m']))) for v in [d['static_study']['drawer'],*d['static_study']['contents']])
            self.close(sum(a*x for a,x in zip(b['reduced_force'],red)),expected)
    def test_vertical_mass_spring_frequency(self):
        d=small();_,_,_,b=self.baseline(d);omega=math.sqrt(4*2e6/25)
        self.assertLess(min(abs(m['frequency_hz']-omega/(2*math.pi)) for m in b['modes']),1e-7)
        self.assertTrue(all(m['relative_residual']<1e-8 and m['initial_displacement_admissible'] for m in b['modes']))
        n=b['free_coordinates']
        for mode in b['modes']:
            phi=mode['reduced_vector'];Kphi=[sum(b['stiffness'][i*n+j]*phi[j] for j in range(n)) for i in range(n)]
            Mphi=[sum(b['mass'][i*n+j]*phi[j] for j in range(n)) for i in range(n)]
            residual=math.sqrt(sum((x-mode['eigenvalue']*y)**2 for x,y in zip(Kphi,Mphi)))
            self.assertLess(residual/max(1,math.sqrt(sum(x*x for x in Kphi))),1e-8)
            self.close(sum(x*y for x,y in zip(phi,Mphi)),1)
    def test_inertia_mass_scaling_and_stiffness_sensitivity(self):
        d=small();_,_,_,b=self.baseline(d);scaled=deepcopy(d)
        for p in [scaled['static_study']['drawer'],*scaled['static_study']['contents']]:p['mass_kg']*=4
        for p in scaled['inertia']:p['inertia_kg_m2']=[4*x for x in p['inertia_kg_m2']]
        _,_,_,s=self.baseline(scaled)
        for x,y in zip(b['modes'],s['modes']):self.close(y['frequency_hz'],x['frequency_hz']/2)
        softer=deepcopy(d)
        for c in softer['static_study']['configurations']:
            for side in ('left','right'):c['slide_stiffness_n_per_m'][side]=[.25*x for x in c['slide_stiffness_n_per_m'][side]]
        _,_,_,s=self.baseline(softer)
        for x,y in zip(b['modes'],s['modes']):self.close(y['frequency_hz'],x['frequency_hz']/2)
    def test_explicit_inertia_adds_no_gravity(self):
        d=small();path,m,p,b=self.baseline(d)
        with NativeSession(BINARY,self.root) as native:
            static=native.solve(path);ledger=mass_gravity_check(d,d['static_study']['configurations'][0],m,p,b,static)
            twice=deepcopy(p)
            for x in twice:x['mass_kg']*=2;x['inertia_kg_m2']=[2*v for v in x['inertia_kg_m2']]
            b2=native.call('dynamic_baseline',baseline_arguments(d,path,twice))
        a=expand(b,b['u']);bb=expand(b2,b2['u'])
        for x,y in zip(a,bb):self.close(x,y)
        self.close(b2['mass_kg']-b['mass_kg'],25);self.assertLess(ledger['preload_static_displacement_difference'],1e-10)
    def test_stationary_preload_and_zero_excitation(self):
        d=small()
        for k in d['excitation']['history']['knots']:k['value']=0
        r,out=self.study(d);self.assertEqual(r['status'],'selected_temporal_screens_pass')
        self.assertLess(r['configurations'][0]['peaks']['maximum_sampled_incremental_relative_drawer_point_motion_m'],1e-12)
        self.assertEqual(read(out),r)
    def test_undamped_modal_ringdown_and_second_order_error(self):
        d=small();d['damping'].update(alpha_m_per_s=0,beta_k_s=0);path,m,p,b=self.baseline(d)
        phi=b['modes'][0]['reduced_vector'];omega=2*math.pi*b['modes'][0]['frequency_hz'];errors=[]
        # Exact scalar eigenmode around the gravity equilibrium, checked in M norm.
        for den in (4000,8000,16000):
            with NativeSession(BINARY,self.root) as native:
                a=baseline_arguments(d,path,p);a.pop('mode_count');a.update(expected_tick=0,period=dict(numerator=1,denominator=den),steps=den//50,
                    initial=dict(kind='authored',u=[u+1e-5*x for u,x in zip(b['u'],phi)],v=[0]*len(phi)))
                native.call('dynamic_open',a);tick=0
                while tick<den//50:
                    count=min(64,den//50-tick);r=native.call('dynamic_advance',dict(expected_tick=tick,ticks=count));tick+=count
                state=r['checkpoint']['state'];expected=1e-5*math.cos(omega*.02)
                delta=[state['u'][i]-b['u'][i]-phi[i]*expected for i in range(len(phi))]
                errors.append(math.sqrt(max(0,quadratic(b['mass'],delta)))/1e-5)
                self.assertLess(abs(state['reduced_energy_balance_j']),1e-10)
        self.assertLess(errors[2],errors[1]/3);self.assertLess(errors[1],errors[0]/3);self.assertLess(errors[-1],.002)
    def test_base_excitation_against_independent_rk4(self):
        d=small();r,out=self.study(d);traces=json.loads((out/'cases/closed/trajectories.json').read_text());omega=math.sqrt(8e6/25)
        ref=rk4_base(d['excitation']['history'],omega,.4,2e-6,1/256000,5120);errors=[]
        scale=max(abs(x) for x in ref)
        for t in traces:
            stride=256000//t['step_denominator'];error=max(abs(row['relative_increment'][2]-ref[i*stride]) for i,row in enumerate(t['rows']))/scale;errors.append(error)
            self.assertLess(t['rows'][-1]['full_dissipated_work_j']*-1,1e-12)
        self.assertLess(errors[2],errors[1]/3);self.assertLess(errors[1],errors[0]/3);self.assertLess(errors[-1],.01)
    def test_damping_passivity_and_ledger(self):
        d=small();d['damping'].update(alpha_m_per_s=4,beta_k_s=2e-5);r,out=self.study(d)
        c=r['configurations'][0]
        self.assertGreater(c['integrity'][-1]['dissipated_work_j'],0)
        self.assertLess(c['integrity'][-1]['maximum_energy_error_after_support_quadrature'],1e-6)
    def test_time_grid_failure_is_not_pass(self):
        d=small();d['integration']=dict(duration_s=.006,step_denominators=[1000,2000,4000])
        d['excitation']['history']['knots']=[dict(time_s=t,value=v) for t,v in [(0,0),(.003,1e-6),(.006,0)]]
        r,_=self.study(d);self.assertEqual(r['status'],'needs_temporal_refinement')
        self.assertEqual(r['configurations'][0]['comparisons'][-1]['screen'],'needs_refinement')
    def test_mode_tracking_sign_and_cluster_diagnostic(self):
        d=small();_,_,m,b=self.baseline(d);flipped=deepcopy(b)
        for mode in flipped['modes']:mode['reduced_vector']=[-x for x in mode['reduced_vector']]
        t=mode_tracks(b,flipped,m)
        for row in t['matches']:self.close(row['payload_kinetic_mac'],1)
        flipped['modes'][1]['frequency_hz']=flipped['modes'][0]['frequency_hz']
        t=mode_tracks(b,flipped,m);self.assertTrue(any(x['status']=='ambiguous_near_frequency_cluster' for x in t['matches']))
        t=mode_tracks(flipped,b,m);self.assertTrue(any(x['status']=='ambiguous_near_frequency_cluster' for x in t['matches']))
    def test_property_and_grid_refusals(self):
        for mutate in [lambda d:d['inertia'].pop(),lambda d:d['damping'].update(alpha_m_per_s=-1),lambda d:d['excitation'].update(component=3),
                       lambda d:d['excitation']['history'].update(interpolation='linear'),lambda d:d['integration'].update(step_denominators=[2000,3000,8000]),
                       lambda d:d['integration'].update(duration_s=.1234567),lambda d:d['inertia'][0].update(inertia_kg_m2=[1]*8)]:
            d=small();mutate(d)
            with self.assertRaises(Refusal):validate(d)
    def test_native_inertia_refusal_and_atomicity(self):
        d=small();d['inertia'][0]['inertia_kg_m2']=[1,0,0,0,.01,0,0,0,.01]
        with self.assertRaises(Refusal):self.study(d)
        self.assertFalse(list(self.root.glob('.drawer-vibration-*')))
    def test_publication_tamper_and_mid_study_failure(self):
        d=small();r,out=self.study(d);self.assertEqual(read(out),r)
        with self.assertRaises(Refusal):run(out/'study.json',BINARY,out)
        (out/'cases/closed/masses.json').write_text('[]')
        with self.assertRaises(Refusal):read(out)
        import drawer_vibration.run as owner
        original=owner.trajectory;count=[]
        def fail(*args):
            count.append(1)
            if len(count)==2:raise Refusal('worker_failure','Injected grid failure')
            return original(*args)
        with patch.object(owner,'trajectory',side_effect=fail):
            with self.assertRaises(Refusal):self.study(d)
        self.assertFalse(list(self.root.glob('.drawer-vibration-*')))
    def test_cli_roundtrip(self):
        cli=Path(__file__).resolve().parents[1]/'tools/drawer_vibration.py';p=self.root/'cli.json';out=self.root/'cli'
        def call(*args):return subprocess.run([sys.executable,'-B',str(cli),*map(str,args)],capture_output=True,text=True)
        self.assertEqual(call('author','--output',p).returncode,0);self.assertNotEqual(call('author','--output',p).returncode,0)
        p.write_bytes(encode(small()));self.assertEqual(call('validate',p).returncode,0)
        a=call('run',p,'--binary',BINARY,'--output',out);self.assertEqual(a.returncode,0,a.stdout)
        b=call('read',out);self.assertEqual(b.returncode,0,b.stdout);self.assertEqual(json.loads(a.stdout),json.loads(b.stdout))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);a,rest=p.parse_known_args();BINARY=a.binary.resolve()
    unittest.main(argv=[sys.argv[0]]+rest)
