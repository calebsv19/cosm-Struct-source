"""Production CLI against frozen closed-form frame/connection references."""
import argparse
import copy
from decimal import Decimal, localcontext
import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile
import time


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--binary',type=Path,required=True)
    args=parser.parse_args();binary=args.binary.resolve()
    root=Path(__file__).resolve().parents[1]
    fixtures=root/'tests/fixtures/ss1_checkpoint1'
    with localcontext() as ctx:
        ctx.prec=60
        e=Decimal('200e9');b=Decimal('.1');h=Decimal('.2');l=Decimal(2);p=Decimal(1000)
        area=b*h;inertia=b*h**3/12
        axial=float(p*l/(e*area));tip=float(-p*l**3/(3*e*inertia))
        rotation=float(-p*l**2/(2*e*inertia));center=float(-p*l**3/(48*e*inertia))
    checks=0;report=[]

    def close(actual,expected,floor=1e-10):
        nonlocal checks
        checks+=1
        assert abs(actual-expected)<=floor+abs(expected)*1e-6,(actual,expected)

    def run(name,status='ok',code=0,path=None):
        path=path or fixtures/(name+'.json')
        before=hashlib.sha256(path.read_bytes()).hexdigest();start=time.monotonic()
        proc=subprocess.run([str(binary),'--input-root',str(path.parent),'solve-static',str(path)],capture_output=True,text=True,timeout=10)
        assert proc.returncode==code,(name,proc.returncode,proc.stderr)
        assert hashlib.sha256(path.read_bytes()).hexdigest()==before
        result=json.loads(proc.stdout if code==0 else proc.stderr)
        assert result['status']==status,(name,result)
        report.append({'case':name,'status':status,'wall_seconds':time.monotonic()-start})
        if code:
            assert not proc.stdout
            return result
        assert result['checkpoint']=='SS1' and result['model_revision']==1 and result['solve_sequence']==1
        diagnostics=result['diagnostics']
        assert diagnostics['geometric_rank']==diagnostics['free_coordinates']
        assert diagnostics['relative_residual']<=1e-10
        close(diagnostics['external_work_j'],2*diagnostics['strain_energy_j'],1e-12)
        return result

    def node(r,id):return next(n for n in r['nodes'] if n['id']==id)
    def support(r,id):return next(n for n in r['supports'] if n['id']==id)
    a=run('axial');close(node(a,'b')['ux_m'],axial);close(support(a,'anchor')['fx_n'],-1000,1e-7)
    c=run('cantilever');close(node(c,'b')['uy_m'],tip);close(node(c,'b')['rz_rad'],rotation)
    close(support(c,'anchor')['fy_n'],1000,1e-7);close(support(c,'anchor')['mz_nm'],2000,1e-7)
    close(c['diagnostics']['strain_energy_j'],-500*tip,1e-12)
    m=run('tip_moment');close(node(m,'b')['uy_m'],-rotation);close(node(m,'b')['rz_rad'],-rotation)
    close(support(m,'anchor')['mz_nm'],-1000,1e-7)
    s=run('supported_span');close(node(s,'mid')['uy_m'],center)
    close(support(s,'left_support')['fy_n'],500,1e-7);close(support(s,'right_support')['fy_n'],500,1e-7)
    r=run('released_tip');close(node(r,'b')['uy_m'],tip);assert node(r,'b')['active_dof_mask']==3
    assert r['diagnostics']['inactive_rotations']==1 and node(r,'b')['rz_rad']==0
    r=run('rotated');close(node(r,'b')['ux_m'],-tip);close(node(r,'b')['rz_rad'],rotation)
    r=run('endpoint_reversed');close(node(r,'b')['uy_m'],tip);close(node(r,'b')['rz_rad'],rotation)
    r=run('rigid_tie');close(node(r,'d')['uy_m'],tip);close(node(r,'d')['rz_rad'],rotation)
    for key in ['ux_m','uy_m','rz_rad']:close(node(r,'b')[key],node(r,'c')[key])
    r=run('pinned_two_cantilevers');close(node(r,'b')['uy_m'],center);close(node(r,'c')['uy_m'],center)
    close(node(r,'b')['rz_rad'],rotation/8);close(node(r,'c')['rz_rad'],-rotation/8)
    r=run('tie_cycle');close(node(r,'d')['uy_m'],tip);assert r['diagnostics']['redundant_ties']==3
    r=run('stable_unloaded');assert r['diagnostics']['external_work_j']==0
    r=run('fully_fixed');assert r['diagnostics']['free_coordinates']==0
    close(support(r,'tip_fixed')['fy_n'],1000,1e-7)
    for name in ['free_unloaded','pinned_chain_mechanism','released_anchor_mechanism','released_moment']:run(name,'underconstrained',4)
    run('duplicate_tied_support','invalid_model',4)
    run('stiffness_contrast','ill_conditioned',4)
    run('coefficient_overflow','numerical_failure',4)
    run('offset_tie','unsupported',3)
    run('elastic_deferred','underconstrained',4)  # rotational spring does not join translations
    g=run('gravity_deferred')
    gravity_tip=-600*float(area)*9.80665*float(l)**4/(8*float(e)*float(inertia))
    close(node(g,'b')['uy_m'],tip+gravity_tip)
    # Plate solver admission is exercised by test_plate_response, separately from frame results.
    with tempfile.TemporaryDirectory(prefix='frame-order-') as name:
        path=Path(name)/'model.json';model=json.loads((fixtures/'rigid_tie.json').read_text())
        for key,value in model.items():
            if isinstance(value,list) and key!='gravity_m_s2':value.reverse()
        path.write_text(json.dumps(model))
        reordered=run('reordered',path=path)
        ordinary=run('rigid_tie_repeat',path=fixtures/'rigid_tie.json')
        reordered.pop('input_fingerprint_fnv1a64');ordinary.pop('input_fingerprint_fnv1a64')
        assert reordered==ordinary
        for angle in [37,-53,179]:
            model=json.loads((fixtures/'cantilever.json').read_text())
            c=math.cos(math.radians(angle));s=math.sin(math.radians(angle))
            model['nodes'][0].update(x_m=10,y_m=-4)
            model['nodes'][1].update(x_m=10+2*c,y_m=-4+2*s)
            model['loads'][0]['components']=[1000*s,-1000*c,0,0,0,0]
            path.write_text(json.dumps(model))
            rotated=run('rotation_translation_'+str(angle),path=path)
            close(node(rotated,'b')['ux_m'],-tip*s);close(node(rotated,'b')['uy_m'],tip*c)
            close(node(rotated,'b')['rz_rad'],rotation);close(support(rotated,'anchor')['mz_nm'],2000,1e-7)
        model=json.loads((fixtures/'rigid_tie.json').read_text())
        model['materials'].append(dict(model['materials'][0],id='soft',youngs_modulus_pa=2e7))
        model['members'][0]['material']='soft';model['loads'][0]['components'][1]=-.001
        path.write_text(json.dumps(model))
        contrast=run('moderate_stiffness_contrast',path=path)
        ei_soft=2e7*float(inertia);ei_stiff=200e9*float(inertia)
        close(node(contrast,'d')['uy_m'],-.001*(7/ei_soft+1/ei_stiff)/3)
        close(node(contrast,'d')['rz_rad'],-.001*(3/ei_soft+1/ei_stiff)/2)
        model=json.loads((fixtures/'axial.json').read_text())
        model['members'][0].update(release_a=True,release_b=True)
        model['supports'].append({'id':'roller','node':'b','dof_mask':2})
        path.write_text(json.dumps(model))
        released=run('both_end_releases_axial',path=path)
        close(node(released,'b')['ux_m'],axial)
        assert node(released,'b')['active_dof_mask']==3
    r=run('capacity_chain')
    expected=-1e-3*127**3/(3*float(e)*float(inertia))
    close(node(r,'n127')['uy_m'],expected)
    assert r['diagnostics']['free_coordinates']==381
    print(json.dumps({'schema':'structural_sim_ss1_checkpoint_proof_v1','comparisons':checks,'cases':report},sort_keys=True))


if __name__=='__main__':main()
