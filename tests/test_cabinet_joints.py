"""Independent shelf formula, plate limit and planar racking references."""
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
from cabinet_joint_cases import reference
from mounting.document import validate
from mounting_assembly import run, read
from ss4.contracts import Refusal, encode
from ss4.native import NativeSession
from test_mounting_assembly import solve_dense
BINARY=None


def planar_oracle(d):
    """Independent 3-DOF planar direct stiffness, opposite rotation convention.

    Uses [X,Z, clockwise-about-Y] so standard counterclockwise 2D formulas apply.
    Only zero-gravity nodal-force cases are admitted by this validation oracle.
    """
    m=d['model'];assert m['gravity_m_s2']==[0,0,0]
    nodes={n['id']:n['xyz_m'] for n in m['nodes']};index={n:3*i for i,n in enumerate(nodes)}
    size=3*len(nodes);k=[[0.]*size for _ in range(size)];f=[0.]*size
    def add(ids,a):
        for i in range(len(ids)):
            for j in range(len(ids)):k[ids[i]][ids[j]]+=a[i][j]
    mat={v['id']:v for v in m['materials']};sec={v['id']:v for v in m['sections']}
    for e in m['members']:
        a,b=nodes[e['node_a']],nodes[e['node_b']];dx=b[0]-a[0];dz=b[2]-a[2];length=math.hypot(dx,dz);c=dx/length;s=dz/length
        E=mat[e['material']]['youngs_modulus_pa'];A=sec[e['section']]['area_m2'];I=sec[e['section']]['iy_m4']
        ax=E*A/length;v=E*I/length**3
        local=[[ax,0,0,-ax,0,0],[0,12*v,6*length*v,0,-12*v,6*length*v],
               [0,6*length*v,4*length**2*v,0,-6*length*v,2*length**2*v],
               [-ax,0,0,ax,0,0],[0,-12*v,-6*length*v,0,12*v,-6*length*v],
               [0,6*length*v,2*length**2*v,0,-6*length*v,4*length**2*v]]
        t=[[c,s,0,0,0,0],[-s,c,0,0,0,0],[0,0,1,0,0,0],
           [0,0,0,c,s,0],[0,0,0,-s,c,0],[0,0,0,0,0,1]]
        a=[[sum(t[q][i]*local[q][r]*t[r][j] for q in range(6) for r in range(6)) for j in range(6)] for i in range(6)]
        add([index[e['node_a']]+i for i in range(3)]+[index[e['node_b']]+i for i in range(3)],a)
    for j in m['connections']:
        assert j['axis_x']==[0,0,1] and j['local_y_hint']==[0,1,0]
        for coordinate,stiff in [(0,j['stiffness'][2]),(1,j['stiffness'][0]),(2,j['stiffness'][4])]:
            i=index[j['node_a']]+coordinate;q=index[j['node_b']]+coordinate
            add([i,q],[[stiff,-stiff],[-stiff,stiff]])
    fixed=set()
    for v in m['supports']:
        for c,bit in [(0,1),(1,4),(2,16)]:
            if v['dof_mask']&bit:fixed.add(index[v['node']]+c)
    for l in m['loads']:
        assert l['kind']==0 and l['local']==0
        for c,value in enumerate([l['values'][0],l['values'][2],-l['values'][4]]):f[index[l['target']]+c]+=value
    free=[i for i in range(size) if i not in fixed]
    u=solve_dense([[k[i][j] for j in free] for i in free],[f[i] for i in free]);full=[0.]*size
    for i,v in zip(free,u):full[i]=v
    return {key:[full[i],0,full[i+1],0,-full[i+2],0] for key,i in index.items()}


class CabinetTests(unittest.TestCase):
    def setUp(self):self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);self.serial=0
    def tearDown(self):self.tmp.cleanup()
    def solve(self,d):
        self.serial+=1;p=self.root/('case%d.json'%self.serial);p.write_bytes(encode(d));out=self.root/('run%d'%self.serial)
        return run(p,BINARY,out),out
    def close(self,a,b,rel=2e-7,abs_=1e-10):self.assertTrue(math.isclose(a,b,rel_tol=rel,abs_tol=abs_),(a,b))
    def test_shelf_beam_reference_all_joints(self):
        for kind in ('bearing_cleat','screw','bonded','grooved','integrated','screw_and_bond'):
            d=reference(kind);r,p=self.solve(d);c=r['cabinet_model']
            q=300+550*.3*.018*9.80665;L=.8;EI=8e9*.3*.018**3/12
            kn=sum(j['stiffness'][0] for j in d['model']['connections'] if j['node_a']=='left')
            kr=sum(j['stiffness'][4] for j in d['model']['connections'] if j['node_a']=='left')
            theta=q*L**3/(24*EI)/(1+kr*L/(2*EI));end_moment=kr*theta
            sag=5*q*L**4/(384*EI)-end_moment*L**2/(8*EI)+q*L/(2*kn)
            self.close(-c['response_nodes'][0]['displacement'][2],sag)
            self.close(r['total_modeled_mass_kg'],550*.3*.018*.8)
            for g in c['joints']:
                self.close(g['force_on_a_local'][0],-q*L/2)
                self.close(abs(g['force_on_a_local'][4]),end_moment)
            self.assertEqual(c['approximation_status'],'within_declared_linear_profile');self.assertEqual(read(p),r)
    def test_eccentric_shelf_unequal_supports(self):
        d=reference('screw');m=d['model'];m['gravity_m_s2']=[0,0,0]
        m['connections'][1]['stiffness'][0]=5e5
        m['loads']=[dict(id='eccentric',target='s2',kind=0,local=0,values=[0,0,-100,0,0,0])]
        d['cabinet_model']['response_nodes']=['s2']
        r,_=self.solve(d);c=r['cabinet_model'];P=100;a=.2;b=.6;L=.8;EI=8e9*.3*.018**3/12
        self.close(c['joints'][0]['force_on_a_local'][0],-75)
        self.close(c['joints'][1]['force_on_a_local'][0],-25)
        expected=P*a*a*b*b/(3*EI*L)+b/L*75/2e6+a/L*25/5e5
        self.close(-c['response_nodes'][0]['displacement'][2],expected)
        self.assertEqual(c['response_displacement_screen'],'within_authored_limit')
        d['cabinet_model']['response_displacement_limit_m']=1e-6
        r,_=self.solve(d);self.assertEqual(r['cabinet_model']['response_displacement_screen'],'exceeds_authored_limit')

    def test_joint_rotational_and_support_limits(self):
        sag=[]
        for kr in (0,10,1000,1e6):
            d=reference('bonded')
            for j in d['model']['connections']:
                j['stiffness'][4]=kr;j['dof_mask']=5+(16 if kr else 0)
            r,_=self.solve(d);sag.append(-r['cabinet_model']['response_nodes'][0]['displacement'][2])
        self.assertEqual(sag,sorted(sag,reverse=True));self.assertGreater(sag[0]/sag[-1],4.5)
    def test_parallel_sharing_not_capacity_summation(self):
        d=reference('screw_and_bond');r,_=self.solve(d)
        for g in r['cabinet_model']['joints']:
            p={v['kind']:v for v in g['paths']}
            self.close(p['screw']['component_force_fraction'][0],.25)
            self.close(p['bonded']['component_force_fraction'][0],.75)
            self.assertEqual(g['combined_capacity'],'unassessed_no_capacity_summation')
            self.assertEqual(p['screw']['individual_fastener_demand'],'unassessed')
        e=sum(p['strain_energy_j'] for g in r['cabinet_model']['joints'] for p in g['paths'])
        self.assertGreater(e,0);self.assertLess(e,r['strain_energy_j'])
    def test_bearing_uplift_flag(self):
        d=reference('bearing_cleat');d['model']['gravity_m_s2']=[0,0,9.80665]
        for l in d['model']['loads']:l['values'][2]*=-1
        r,_=self.solve(d)
        self.assertEqual(r['cabinet_model']['approximation_status'],'outside_bearing_domain')
        self.assertTrue(all(g['paths'][0]['bearing_domain'].startswith('uplift_') for g in r['cabinet_model']['joints']))
    def test_racking_independent_planar_equilibrium(self):
        for kind in ('screw','bonded','grooved','integrated','screw_and_bond'):
            d=reference(kind,'racking',4);expected=planar_oracle(d);r,_=self.solve(d)
            for n in r['nodes']:
                for a,b in zip(n['displacement'],expected[n['id']]):self.close(a,b,2e-6)
            self.assertLess(r['equilibrium']['force_relative'],1e-8)
    def test_integrated_shelf_changes_racking(self):
        pin,_=self.solve(reference('screw','racking'));integrated,_=self.solve(reference('integrated','racking'))
        a=max(n['displacement'][0] for n in pin['cabinet_model']['response_nodes'])
        b=max(n['displacement'][0] for n in integrated['cabinet_model']['response_nodes'])
        self.assertLess(b,.5*a)
    def test_mesh_reference_and_stress(self):
        results=[]
        for n in (4,8,16):
            r,_=self.solve(reference('grooved',divisions=n));results.append(r)
        for r in results:
            self.close(r['cabinet_model']['response_nodes'][0]['displacement'][2],results[-1]['cabinet_model']['response_nodes'][0]['displacement'][2])
            # Interior uniform-load moment exact recovery, independent beam formula.
            d=reference('grooved');q=300+550*.3*.018*9.80665;EI=8e9*.3*.018**3/12;L=.8;kr=2000
            moment=kr*q*L**3/(24*EI)/(1+kr*L/(2*EI))
            expected=max(moment,abs(q*L**2/8-moment))*.009/(.3*.018**3/12)
            peak=max(max(v['maximum_tension_pa'],v['maximum_compression_pa']) for v in r['members'])
            self.close(peak,expected,2e-6)
    def test_two_edge_panel_limit(self):
        # nu=0, two opposite simply supported edges and free sides: cylindrical
        # plate limit equals a beam strip. Thin Mindlin shear contribution remains.
        source=Path(__file__).resolve().parents[1]/'examples/plate_2d.json'
        m=json.loads(source.read_text());m['gravity_m_s2']=[0,0,0]
        for n in m['nodes']:n['x_m']*=.4;n['y_m']*=.3
        m['materials'][0].update(youngs_modulus_pa=8e9,poisson_ratio=0)
        m['region_supports']=[v for v in m['region_supports'] if v['region'] in ('edge1','edge3')]
        m['loads'][0]['pressure_pa']=-1000
        values=[]
        for n in (8,16,32):
            m['panels'][0].update(divisions_x=n,divisions_y=2)
            p=self.root/('plate%d.json'%n);p.write_bytes(encode(m))
            with NativeSession(BINARY,self.root) as native:r=native.solve(p)
            values.append(r['panels'][0]['max_displacement_m'])
        exact=5*300*.8**4/(384*8e9*(.3*.018**3/12))
        errors=[abs(v-exact)/exact for v in values]
        self.assertEqual(errors,sorted(errors,reverse=True))
        self.close(values[-1],exact,.006)
        self.assertLess(abs(values[-1]-values[-2])/values[-1],.005)
    def test_evidence_and_geometry_refusals(self):
        mutations=[lambda d:d['cabinet_model']['boards'][0].update(composite_action='full'),
                   lambda d:d['cabinet_model']['boards'][0].update(thickness_m=.036),
                   lambda d:d['cabinet_model']['joints'][0].update(engagement_m=0),
                   lambda d:d['cabinet_model']['joints'][0]['paths'][0].update(kind='magic_glue'),
                   lambda d:d['cabinet_model']['joints'][0]['paths'][0].update(fastener_count=0),
                   lambda d:d['cabinet_model']['boards'][0].update(member_ids=[]),
                   lambda d:d['model']['connections'][1].update(offset_b_m=[0,.001,0]),
                   lambda d:d['cabinet_model']['joints'][0]['interface_ids'].append('missing')]
        for mutate in mutations:
            d=reference('screw_and_bond');mutate(d)
            with self.assertRaises(Refusal):validate(d)
    def test_covariance_and_source_preservation(self):
        from mounting_fixtures import transform
        d=reference('screw_and_bond');d['model']['supports']=[v for v in d['model']['supports'] if v['id']!='axial_anchor'];a,_=self.solve(d);angle=.48;c=math.cos(angle);s=math.sin(angle)
        rotated=transform(d,[[c,0,s],[0,1,0],[-s,0,c]],[1,2,3]);b,_=self.solve(rotated)
        # Rotation about Y preserves the constrained out-of-plane subspace.
        self.assertTrue(math.isfinite(b['strain_energy_j']))
        self.close(a['strain_energy_j'],b['strain_energy_j'],2e-6)
    def test_atomic_refusal_and_bundle_integrity(self):
        d=reference();_,out=self.solve(d)
        with self.assertRaises(Refusal):run(out/'assembly.json',BINARY,out)
        (out/'REPORT.md').write_text('tampered')
        with self.assertRaises(Refusal):read(out)
        d['model']['supports']=[];p=self.root/'unstable.json';p.write_bytes(encode(d));dest=self.root/'unstable'
        with self.assertRaises(Refusal):run(p,BINARY,dest)
        self.assertFalse(dest.exists());self.assertFalse(list(self.root.glob('.mounting-*')))
    def test_author_cli(self):
        tool=Path(__file__).resolve().parents[1]/'tools/cabinet_joint_cases.py';out=self.root/'authored.json'
        args=[sys.executable,'-B',str(tool),'shelf','--joint','screw_and_bond','--output',str(out)]
        self.assertEqual(subprocess.run(args,capture_output=True).returncode,0)
        self.assertEqual(json.loads(out.read_text()),reference('screw_and_bond'))
        self.assertNotEqual(subprocess.run(args,capture_output=True).returncode,0)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);args,rest=p.parse_known_args()
    BINARY=args.binary.resolve();unittest.main(argv=[sys.argv[0]]+rest)
