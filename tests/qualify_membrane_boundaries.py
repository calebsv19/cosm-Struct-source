"""Frozen SS2 admission/resource/rigid-reference checks; no optional dependencies."""
import argparse,json,math,subprocess,tempfile,time
from pathlib import Path
from membrane_qualification_models import tension,example

def main():
 p=argparse.ArgumentParser();p.add_argument('--binary',required=True);p.add_argument('--output',required=True);a=p.parse_args();cases=[];checks=0
 def check(v,detail):
  nonlocal checks;checks+=1;assert v,detail
 with tempfile.TemporaryDirectory(prefix='membrane-boundaries-') as temp:
  def call(name,m,command='solve-static',code=0,status=None):
   path=Path(temp)/'model.json';path.write_text(json.dumps(m));start=time.monotonic();p=subprocess.run([a.binary,'--input-root',temp,command,str(path)],capture_output=True,text=True);check(p.returncode==code,(name,p.returncode,p.stderr));r=json.loads(p.stdout if not code else p.stderr.splitlines()[-1]);check(status is None or r['status']==status,(name,r));cases.append(dict(case=name,exit_code=code,elapsed_s=time.monotonic()-start,scratch_bytes=r.get('scratch_bytes'),nodes=len(r.get('nodes',[])),cells=len(r.get('cells',[]))));return r
  for aspect,code in [(999,0),(1001,2)]:
   m=tension(1,1)
   for n in m['nodes']:n['x_m']*=aspect/2
   call('local_aspect_'+str(aspect),m,'mesh-inspect',code,'invalid_model' if code else None)
  for epsilon,code in [(.00101,0),(.00099,2)]:
   m=tension(1,1)
   for n,xy in zip(m['nodes'],[(0,0),(1,0),(2,epsilon),(1,epsilon)]):n.update(x_m=xy[0],y_m=xy[1])
   call('scaled_jacobian_'+str(epsilon),m,'mesh-inspect',code,'invalid_model' if code else None)
  for n in [1,8,16,32]:
   r=call('resource_'+str(n),tension(n,n));check(r['scratch_bytes']<=128*1024*1024,'128MiB estimated scratch');check(abs(r['strain_energy_j']-2)<=2e-6+1e-12,'resource affine energy')
  m=tension(44,44);m['regions'] += [dict(id='rigid'+str(i),panel='panel',edge=1,start=0,end=1,rigid=True) for i in range(64)];call('constraint_budget',m,code=4,status='capacity')
  m=tension(64,64);call('generated_budget',m,'mesh-inspect',2,'capacity')
  m=example('two_panel');m['attachments'][0]['stiffness']=[1e-6,1e-6,0];call('soft_interface_conditioning',m,code=4,status='ill_conditioned')
  m=tension();m['loads'][0].update(kind='edge_line',components=[1e308,0,0,0,0,0]);failed=call('load_field_overflow',m,code=4,status='numerical_failure');check('attempt' not in failed,'uncomputed acceptance metrics must be absent')
  # Two bending panels with a rotational reference spring: exact M/K and convergent total response.
  for kr in [1e6,1e8]:
   m=example('two_panel');m['materials'][0]['poisson_ratio']=0
   for n in m['nodes']:n['y_m']-=.5
   for p in m['panels']:p.update(divisions_x=32,divisions_y=4)
   for r in m['regions']:r['rigid']=True
   m['supports']=[];m['region_supports']=[dict(id='fixed',region='left',dof_mask=7,reference=True)];m['loads']=[dict(id='moment',target='far',kind='region_resultant',components=[0,0,1000,0,0,0],pressure_pa=0)];m['attachments'][0].update(dof_mask=7,stiffness=[1e8,1e8,kr]);r=call('rigid_reference_moment_'+str(kr),m);joint=r['attachments'][0];check(abs(joint['relative_displacement_ux_uy_rz'][2]-1000/kr)<=1e-10+1e-6*1000/kr,'rotation M/K');check(abs(joint['force_on_a_fx_fy_mz'][2]-1000)<=1e-7+1e-6*1000,'joint moment');check(abs(r['attachment_energy_j']-.5e6/kr)<=1e-12+1e-6*.5e6/kr,'spring energy');end=[n['uy_m'] for n,xy in zip(r['nodes'],r['mesh']['nodes']) if abs(xy['x_m']-4)<1e-10];expected=.00048+2000/kr;check(abs(sum(end)/len(end)/expected-1)<=.02,'joint+panel continuum response');check(r['moment_balance_nm']<=1e-5,'reference global moment balance')
 report=dict(schema='structural_sim_ss2_boundary_proof_v1',checks=checks,cases=cases);Path(a.output).write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
if __name__=='__main__':main()
