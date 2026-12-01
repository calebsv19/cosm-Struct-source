"""Frozen SS2 continuum/refinement qualification; higher-order reference remains optional."""
import argparse,hashlib,json,math,subprocess,tempfile,time
from pathlib import Path
import numpy as np
import skfem
import scipy
from membrane_qualification_models import bending,racking,combined
from membrane_skfem_reference import reference

def main():
 parser=argparse.ArgumentParser();parser.add_argument('--binary',required=True);parser.add_argument('--output',required=True);args=parser.parse_args();assert skfem.__version__=='11.0.0';assert scipy.__version__=='1.15.3';report=dict(schema='structural_sim_ss2_continuum_proof_v1',reference='scikit-fem Q2 11.0.0',bending=[],racking=[],orthotropic=[],resource=[]);checks=0
 def check(value,detail):
  nonlocal checks;checks+=1;assert value,detail
 with tempfile.TemporaryDirectory(prefix='membrane-continuum-') as temp:
  def native(m):
   path=Path(temp)/'model.json';raw=json.dumps(m,sort_keys=True).encode();path.write_bytes(raw);start=time.monotonic();p=subprocess.run([args.binary,'--input-root',temp,'solve-static',str(path)],capture_output=True,text=True);check(p.returncode==0,p.stderr);r=json.loads(p.stdout);report['resource'].append(dict(nodes=len(r['nodes']),cells=len(r['cells']),scratch_bytes=r['scratch_bytes'],input_sha256=hashlib.sha256(raw).hexdigest(),native_output_sha256=hashlib.sha256(p.stdout.encode()).hexdigest(),elapsed_s=time.monotonic()-start));check(r['scratch_bytes']<=128*1024*1024,'scratch budget');return r
  # Independent reference adapter's affine patches must meet closed forms before comparison.
  for kind,expected,energy in [('tension',[.0002,-.000025],2),('shear',[.00025,0],5)]:
   q=reference(kind,4,2);value,_=q['evaluate'](2,1);check(np.all(np.abs(value-expected)<=1e-10+1e-6*np.abs(expected)),kind+' Q2 exact patch');check(abs(q['energy']-energy)<=1e-12+1e-6*energy,kind+' Q2 energy')
  # External adapter must reproduce exact continuum bending before it serves as a reference.
  for length in [2,10]:
   q2=reference('bending',4,2,length=length,ymin=-.5);expected_energy=.03*length;tip,stress=q2['evaluate'](length,0);check(abs(tip[1]/(.00003*length**2)-1)<1e-6,'Q2 exact bending movement');check(abs(q2['energy']/expected_energy-1)<1e-6,'Q2 exact bending energy')
   errors=[];energy_errors=[]
   for nx,ny in [(4,2),(8,2),(16,4),(32,4),(64,8)]:
    r=native(bending(length,nx,ny));end=[n for n,xy in zip(r['nodes'],r['mesh']['nodes']) if abs(xy['x_m']-length)<1e-10];uy=sum(n['uy_m'] for n in end)/len(end);err=abs(uy/(.00003*length**2)-1);ee=abs(r['strain_energy_j']/expected_energy-1);errors.append(err);energy_errors.append(ee);actual=[];expected=[]
    for cell in r['cells']:
     for p in cell['points']:
      if .25*length<=p['x_m']<=.75*length and abs(p['y_m'])<=.25:actual.append(p['stress_sx_sy_txy_pa']);expected.append([-600000*p['y_m'],0,0])
    field=np.linalg.norm(np.array(actual)-np.array(expected))/math.sqrt(len(actual))/300000;record=dict(length=length,nx=nx,ny=ny,movement_error=err,energy_error=ee,interior_stress_rms_error=float(field));report['bending'].append(record);print('BENDING',json.dumps(record),flush=True)
   check(errors[-1]<=.02 and energy_errors[-1]<=.02,'bending finest response2%');check(report['bending'][-1]['interior_stress_rms_error']<=.05,'bending interior5%');check(all(b<=a+1e-10 for a,b in zip(errors,errors[1:])),'bending improving movement');check(errors[-1]<=errors[0]/4,'bending fourfold reduction')
  # Independently converged Q2 racking; native Q4 comparison excludes singular corners.
  refs=[reference('racking',16,8),reference('racking',32,16)];coarse,fine=refs
  check(abs(coarse['topmean']/fine['topmean']-1)<=.0025,'Q2 mean refinement.25%');check(abs(coarse['energy']/fine['energy']-1)<=.0025,'Q2 energy refinement.25%');points=[(x,y) for x in np.linspace(.5,1.5,9) for y in np.linspace(.25,.75,9)];s0=np.array([coarse['evaluate'](x,y)[1] for x,y in points]);s1=np.array([fine['evaluate'](x,y)[1] for x,y in points]);reference_field_error=float(np.linalg.norm(s0-s1)/np.linalg.norm(s1));check(reference_field_error<=.005,'Q2 central field convergence.5%');errors=[]
  q2_outputs=Path(args.output).parent/'q2_racking_fields.npz';np.savez_compressed(q2_outputs,coarse_grid=coarse['grid'],fine_grid=fine['grid'],probe_points=np.array(points),coarse_stresses=s0,fine_stresses=s1);report['q2_fields_sha256']=hashlib.sha256(q2_outputs.read_bytes()).hexdigest()
  report['racking_reference']=dict(coarse_topmean=coarse['topmean'],fine_topmean=fine['topmean'],coarse_energy=coarse['energy'],fine_energy=fine['energy'],field_refinement_error=reference_field_error)
  for nx,ny in [(4,2),(8,4),(16,8),(32,16)]:
   r=native(racking(nx,ny));top=[(xy,n) for xy,n in zip(r['mesh']['nodes'],r['nodes']) if abs(xy['y_m']-1)<1e-10];top.sort(key=lambda v:v[0]['x_m']);mean=sum((b[0]['x_m']-a[0]['x_m'])*(a[1]['ux_m']+b[1]['ux_m'])/2 for a,b in zip(top,top[1:]))/2;err=abs(mean/fine['topmean']-1);ee=abs(r['strain_energy_j']/fine['energy']-1);errors.append(err);actual=[];expected=[]
   for cell in r['cells']:
    for p in cell['points']:
     if .5<=p['x_m']<=1.5 and .25<=p['y_m']<=.75:actual.append(p['stress_sx_sy_txy_pa']);expected.append(fine['evaluate'](p['x_m'],p['y_m'])[1])
   field=float(np.linalg.norm(np.array(actual)-np.array(expected))/np.linalg.norm(expected));record=dict(nx=nx,ny=ny,movement_error=err,energy_error=ee,interior_stress_rms_error=field);report['racking'].append(record);print('RACKING',json.dumps(record),flush=True)
  check(errors[-1]<=.02 and report['racking'][-1]['energy_error']<=.02,'racking finest2%');check(report['racking'][-1]['interior_stress_rms_error']<=.05,'racking interior5%');check(all(b<=a+1e-10 for a,b in zip(errors,errors[1:])),'racking improving');check(errors[-1]<=errors[0]/4,'racking fourfold reduction')
  for ratio in [.01,1,100]:
   for angle in [0,.31,math.pi/2]:
    m=combined(angle,ratio);mat=m['materials'][0]['orthotropic'];ex,ey,g,nu=[mat[k] for k in ['ex_pa','ey_pa','gxy_pa','nu_xy']];ref=reference('combined',4,2,angle=angle,orthotropic=(ex,ey,g,nu));r=native(m);max_error=0
    c,si=math.cos(angle),math.sin(angle);sx,sy,tau=1e6,-.5e6,.3e6;smx=c*c*sx+si*si*sy+2*c*si*tau;smy=si*si*sx+c*c*sy-2*c*si*tau;tm=-c*si*sx+c*si*sy+(c*c-si*si)*tau;exm=smx/ex-nu*smy/ex;eym=-nu*smx/ex+smy/ey;gm=tm/g;epsx=c*c*exm+si*si*eym-c*si*gm;epsy=si*si*exm+c*c*eym+c*si*gm;gamma=2*c*si*(exm-eym)+(c*c-si*si)*gm
    value,stress=ref['evaluate'](2,1);expected=np.array([2*epsx+gamma,epsy]);check(np.all(np.abs(value-expected)<=1e-10+1e-6*np.abs(expected)),'Q2 independent orthotropic compliance');check(np.all(np.abs(stress-[sx,sy,tau])<=.01+1e-6*np.abs([sx,sy,tau])),'Q2 exact combined stress')
    for n,xy in zip(r['nodes'],r['mesh']['nodes']):
     expected=ref['evaluate'](xy['x_m'],xy['y_m'])[0];delta=np.abs(np.array([n['ux_m'],n['uy_m']])-expected);budget=1e-10+1e-6*np.abs(expected);check(np.all(delta<=budget),'orthotropic independent Q2 movement');max_error=max(max_error,float(np.max(delta/budget)))
    for cell in r['cells']:
     for p in cell['points']:
      expected=ref['evaluate'](p['x_m'],p['y_m'])[1];check(np.all(np.abs(np.array(p['stress_sx_sy_txy_pa'])-expected)<=.01+1e-6*np.abs(expected)),'orthotropic independent field')
    check(abs(r['strain_energy_j']-ref['energy'])<=1e-12+1e-6*abs(ref['energy']),'orthotropic energy');report['orthotropic'].append(dict(ratio=ratio,angle=angle,max_movement_budget_ratio=max_error))
 report['checks']=checks;report['binary_sha256']=hashlib.sha256(Path(args.binary).read_bytes()).hexdigest();Path(args.output).write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(dict(checks=checks,bending_levels=len(report['bending']),racking_levels=len(report['racking']),orthotropic_cases=len(report['orthotropic']))))
if __name__=='__main__':main()
