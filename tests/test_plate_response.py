"""SS3 implementation regression. Independent final qualification is separate."""
import argparse
import copy
import json
import math
from pathlib import Path
import subprocess
import tempfile


def model(nx=6,ny=4):
    m=json.loads((Path(__file__).resolve().parents[1]/'examples/plate_2d.json').read_text())
    m['gravity_m_s2']=[0,0,0]
    m['panels'][0].update(divisions_x=nx,divisions_y=ny)
    return m


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--binary',type=Path,required=True);binary=ap.parse_args().binary.resolve()
    checks=0;cases=[]
    with tempfile.TemporaryDirectory(prefix='plate-response-') as name:
        root=Path(name);path=root/'model.json'
        def run(m,code=0,status=None,command='solve-static'):
            nonlocal checks
            path.write_text(json.dumps(m));p=subprocess.run([str(binary),'--input-root',str(root),command,str(path)],capture_output=True,text=True,timeout=30)
            assert p.returncode==code,(p.returncode,p.stderr)
            r=json.loads(p.stdout if code==0 else p.stderr);assert status is None or r['status']==status,r
            checks+=1
            return r
        def close(a,b,rel=1e-7,abs_=1e-8):
            nonlocal checks
            assert math.isclose(a,b,rel_tol=rel,abs_tol=abs_),(a,b);checks+=1
        def sag(r):return r['panels'][0]['max_displacement_m']
        def sum_reactions(r):return [sum(v[k] for v in r['reactions']) for k in ['fz_n','mx_origin_nm','my_origin_nm']]
        def accept(r):
            nonlocal checks
            assert r['full_qualification'] and not r['mesh_accuracy_verified'] and r['profile']=='plate_2d';checks+=1
            assert r['relative_residual']<1e-10 and r['force_balance_n']<1e-6 and r['moment_balance_nm']<1e-6;checks+=1
            close(2*r['strain_energy_j'],r['external_work_j'])
            for cell in r['cells']:
                for pt in cell['points']:
                    for a,b in zip(pt['top_stress_pa'],pt['bottom_stress_pa']):close(a,-b)
            cases.append(dict(sag_m=sag(r),energy_j=r['strain_energy_j'],scratch_bytes=r['scratch_bytes']))
        m=model();r=run(m);accept(r);base=sag(r);close(sum_reactions(r)[0],200);close(sum_reactions(r)[1],100);close(sum_reactions(r)[2],-200)
        mesh=run(m,command='mesh-inspect');assert mesh==r['mesh'];checks+=1
        doubled=copy.deepcopy(m);doubled['loads'][0]['pressure_pa']=-200;rr=run(doubled);close(sag(rr),2*base);close(rr['strain_energy_j'],4*r['strain_energy_j'])
        gravity=copy.deepcopy(m);gravity['loads']=[];gravity['gravity_m_s2']=[0,0,-10];gr=run(gravity);close(sum_reactions(gr)[0],gr['total_mass_kg']*10);close(sag(gr)/base,600*.018*10/100)
        clamped=copy.deepcopy(m)
        for v in clamped['region_supports']:v['dof_mask']=56
        cr=run(clamped);accept(cr);assert sag(cr)<base;checks+=1
        edge_clamped=copy.deepcopy(clamped)
        for v in edge_clamped['region_supports']:v['edge_basis']=True
        close(sag(run(edge_clamped)),sag(cr))
        for n in edge_clamped['nodes']:
            x,y=n['x_m'],n['y_m'];n['x_m']=math.cos(.37)*x-math.sin(.37)*y;n['y_m']=math.sin(.37)*x+math.cos(.37)*y
        close(sag(run(edge_clamped)),sag(cr))
        shelf=copy.deepcopy(m);shelf['region_supports']=[v for v in shelf['region_supports'] if v['region'] in ['edge1','edge3']];sr=run(shelf);accept(sr);assert sag(sr)>base;checks+=1
        patch=copy.deepcopy(m);patch['loads'][0]['patch']=[.13,.21,.68,.83];pr=run(patch);accept(pr);fz=100*2*(.68-.13)*(.83-.21);reactions=sum_reactions(pr);close(reactions[0],fz);close(reactions[1],fz*(.21+.83)/2);close(reactions[2],-fz*2*(.13+.68)/2)
        split=copy.deepcopy(m);split['loads'][0]['patch']=[0,0,.37,1];second=copy.deepcopy(split['loads'][0]);second['id']='part2';second['patch']=[.37,0,1,1];split['loads'].append(second);split_r=run(split);close(sag(split_r),base)
        limit=copy.deepcopy(m);limit['panels'][0]['displacement_limit_m']=base/2;lr=run(limit);assert lr['limits_exceeded'];close(lr['panels'][0]['displacement_utilization'],2)
        # End-couple cylindrical bending provides an exact sign/units/recovery check.
        pure=copy.deepcopy(m);pure['materials'][0]['poisson_ratio']=0;pure['region_supports']=[dict(id='root',region='edge3',dof_mask=56)]
        pure['loads']=[dict(id='couple',target='edge1',kind='edge_line',components=[0,0,0,0,0,-1],pressure_pa=0)]
        pur=run(pure);accept(pur);D=pure['materials'][0]['youngs_modulus_pa']*pure['panels'][0]['thickness_m']**3/12
        close(sag(pur),2/D)
        for cell in pur['cells']:
            for pt in cell['points']:
                close(pt['curvature_per_m'][0],1/D);close(pt['moment_nm_per_m'][0],1)
                close(pt['top_stress_pa'][0],-6/pure['panels'][0]['thickness_m']**2)
                close(pt['shear_n_per_m'][0],0,abs_=1e-6)
        # Isotropic equivalence under an orthotropic law with equal moduli.
        ortho=copy.deepcopy(m);mat=ortho['materials'][0];e=mat['youngs_modulus_pa'];nu=mat['poisson_ratio'];g=e/(2*(1+nu));mat['orthotropic']=dict(ex_pa=e,ey_pa=e,gxy_pa=g,nu_xy=nu,allowable_y_tension_pa=mat['allowable_tension_pa'],allowable_y_compression_pa=mat['allowable_compression_pa'],gxz_pa=g,gyz_pa=g)
        close(sag(run(ortho)),base)
        ortho['materials'][0]['orthotropic'].update(ex_pa=20e9,ey_pa=5e9,gxy_pa=2e9,gxz_pa=1e9,gyz_pa=.5e9)
        o0=run(ortho);ortho['panels'][0]['material_angle_rad']=math.pi/2;o90=run(ortho);assert abs(sag(o0)-sag(o90))>.05*sag(o0);checks+=1
        # Rotate all physical geometry and the material axis together.
        angle=.41;rot=copy.deepcopy(ortho);rot['panels'][0]['material_angle_rad']+=angle
        for n in rot['nodes']:x,y=n['x_m'],n['y_m'];n['x_m']=math.cos(angle)*x-math.sin(angle)*y+.7;n['y_m']=math.sin(angle)*x+math.cos(angle)*y-.2
        close(sag(run(rot)),sag(o90))
        # Exact matching interface reproduces one continuous cantilever mesh.
        single=model(6,4);single['region_supports']=[dict(id='root',region='edge3',dof_mask=56)];single_r=run(single);accept(single_r)
        pair=copy.deepcopy(single);pair['nodes']=[dict(id=id_,x_m=x,y_m=y) for id_,x,y in [('a',0,0),('b',1,0),('c',1,1),('d',0,1),('e',1,0),('f',2,0),('g',2,1),('h',1,1)]]
        pair['panels'][0].update(id='left',nodes=['a','b','c','d'],divisions_x=3);p2=copy.deepcopy(pair['panels'][0]);p2.update(id='right',nodes=['e','f','g','h']);pair['panels'].append(p2)
        pair['regions']=[dict(id='root',panel='left',edge=3,start=0,end=1),dict(id='left_join',panel='left',edge=1,start=0,end=1),dict(id='right_join',panel='right',edge=3,start=0,end=1)]
        pair['region_supports']=[dict(id='root_support',region='root',dof_mask=56)]
        pair['loads']=[dict(id='pressure_left',target='left',kind='pressure',components=[0]*6,pressure_pa=-100),dict(id='pressure_right',target='right',kind='pressure',components=[0]*6,pressure_pa=-100)]
        pair['attachments']=[dict(id='join',region_a='left_join',region_b='right_join',kind='rigid',dof_mask=56,stiffness=[0]*3)]
        paired=run(pair);accept(paired);close(max(p['max_displacement_m'] for p in paired['panels']),sag(single_r))
        nodemap={(round(n['x_m'],9),round(n['y_m'],9)):v for n,v in zip(single_r['mesh']['nodes'],single_r['nodes'])}
        for n,v in zip(paired['mesh']['nodes'],paired['nodes']):
            expected=nodemap[(round(n['x_m'],9),round(n['y_m'],9))]
            for key in ['w_m','rx_rad','ry_rad']:close(v[key],expected[key])
        elastic=copy.deepcopy(pair);elastic['attachments'][0].update(kind='elastic',stiffness=[1e6,1e4,1e4],force_limits=[10,10,10]);er=run(elastic);accept(er);assert max(p['max_displacement_m'] for p in er['panels'])>max(p['max_displacement_m'] for p in paired['panels']);checks+=1
        joint=er['attachments'][0];close(joint['force_on_a_fz_mx_my'][0],-100);assert joint['force_assessed'] and joint['limits_exceeded'];checks+=1
        # per_length/total units on this 1m interface agree; 2m interface checks below.
        elastic['attachments'][0]['per_length']=True;close(run(elastic)['attachment_energy_j'],er['attachment_energy_j'])
        wide=copy.deepcopy(elastic)
        for n in wide['nodes']:n['y_m']*=2
        total=copy.deepcopy(wide);total['attachments'][0]['per_length']=False;total['attachments'][0]['stiffness']=[2*v for v in wide['attachments'][0]['stiffness']]
        close(run(wide)['attachment_energy_j'],run(total)['attachment_energy_j'])
        rigid_ref=copy.deepcopy(pair)
        for reg in rigid_ref['regions']:reg['rigid']=True
        rigid_ref['region_supports'][0]['reference']=True
        rigid_ref['loads']=[dict(id='tip',target='right_join',kind='region_resultant',components=[0,0,0,-100,0,50],pressure_pa=0)]
        rigid_ref['panels'][1]['displacement_reference_region']='right_join';ref_r=run(rigid_ref);accept(ref_r)
        # Edge force/couple uses components [Fz/length,Mx/length,My/length].
        edge=copy.deepcopy(single);edge['loads']=[dict(id='edge_load',target='edge1',kind='edge_line',components=[0,0,0,-100,20,30],pressure_pa=0)];edge_r=run(edge);accept(edge_r);force,mx,my=sum_reactions(edge_r);close(force,100);close(mx,30);close(my,-230)
        nodal=copy.deepcopy(single);nodal['loads']=[dict(id='tip',target='c',kind='nodal',components=[0,0,0,-100,20,30],pressure_pa=0)];nr=run(nodal);accept(nr);close(sum_reactions(nr)[1],80);close(sum_reactions(nr)[2],-230)
        reordered=copy.deepcopy(m)
        for key in ['nodes','materials','panels','regions','region_supports','loads']:reordered[key].reverse()
        ro=run(reordered);ro.pop('input_fingerprint_fnv1a64');rr=copy.deepcopy(r);rr.pop('input_fingerprint_fnv1a64');assert ro==rr;checks+=1
        def refuse(edit,code,status):v=copy.deepcopy(m);edit(v);run(v,code,status)
        refuse(lambda v:v.update(region_supports=[]),4,'underconstrained')
        refuse(lambda v:v['nodes'][2].update(x_m=2.1),3,'unsupported')
        refuse(lambda v:v['loads'][0].update(patch=[.5,0,.5,1]),2,'invalid_model')
        refuse(lambda v:v['loads'][0].update(unknown=1),2,'invalid_model')
        bad=copy.deepcopy(ortho);del bad['materials'][0]['orthotropic']['gxz_pa'];run(bad,2,'invalid_model')
        refuse(lambda v:v['panels'][0].update(divisions_x=64,divisions_y=64),4,'capacity')
        refuse(lambda v:v['loads'][0].update(pressure_pa=1e308),4,'numerical_failure')
        nonmatching=copy.deepcopy(pair);nonmatching['panels'][1]['divisions_y']=3;run(nonmatching,3,'unsupported')
    print(json.dumps(dict(checkpoint='SS3',assertions=checks,cases=cases,full_qualification=True)))


if __name__=='__main__':main()
