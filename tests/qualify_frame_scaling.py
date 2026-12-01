#!/usr/bin/env python3
"""Independent SVD/AD/quadrature checks of the larger-profile frame cohort."""
import argparse,json,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from frame_scaling import read
from frame_record_chunks import read_case
from frame_scaling_diagnostics import assess
import slack_brace_reference as ref
from frame_connections_reference import assemble
p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();study=read(a.workspace);checks=0;rows={};cache={}
def check(ok,message):
 global checks
 checks+=1
 if not ok:raise AssertionError(message)
for name in study['cases']:
 record=read_case(a.workspace,name);s=json.loads(record['model_text']);q=json.loads(record['request_text']);r=record['result'];check(r['status']=='completed' and r['completed_ticks']==q['steps'],'Complete trajectory')
 ix={n['id']:i for i,n in enumerate(s['nodes'])};f=3*len(ix);n=r['free_coordinates'];T=np.zeros((f,n));order=np.array([3*ix[v['id']]+v['component'] for v in r['full_order']])
 for i,entries in enumerate(r['expansion']):
  for column,value in entries:T[order[i],int(column)]=value
 def authored(values):
  result=np.zeros(f);result[order]=values;return result
 ref.BRACES={v['member']:v['slack_m'] for v in q['braces']};key=(len(s['nodes']),len(s['members']))
 if key not in cache:
  assembled=assemble(s,ref.BRACES);M=assembled['mass'];Z=assembled['nullspace']
  for payload in q['masses']:
   i=3*ix[payload['node']];M[i,i]+=payload['mass_kg'];M[i+1,i+1]+=payload['mass_kg'];M[i+2,i+2]+=payload.get('inertia_kg_m2',0)
  cache[key]=(M,Z)
 M,Z=cache[key];check(Z.shape[1]==n and np.linalg.norm(Z@(Z.T@T)-T)<1e-10,'Independent constraint rank/subspace')
 native_m=np.array(r['mass']).reshape(n,n);mr=T.T@M@T;mass_error=float(np.linalg.norm(native_m-mr)/np.linalg.norm(mr));check(mass_error<1e-11,'Independent quadrature mass');np.linalg.cholesky(mr)
 max_force=0.;max_energy=0.;max_residual=0.
 selected=sorted(set([0,len(r['samples'])//2,len(r['samples'])-1]))
 for j in selected:
  sample=r['samples'][j];u=authored(sample['total_u']);energy,g,K=ref.evaluate(s,u);native_g=authored(sample['elastic']);max_force=max(max_force,float(max(abs(g-native_g))));max_energy=max(max_energy,abs(energy-sample['strain_energy_j']));check(max(abs(g-native_g))<4e-6,'Independent AD internal force');check(abs(energy-sample['strain_energy_j'])<2e-7,'Independent elastic energy')
  velocity=T@np.array(sample['v']);acceleration=T@np.array(sample['a']);check(abs(float(velocity@M@velocity/2)-sample['kinetic_energy_j'])<2e-7,'Independent kinetic energy');check(max(abs(M@acceleration-authored(sample['inertial'])))<4e-6,'Independent inertial force')
  residual=T.T@(g+M@acceleration+authored(sample['damping'])-authored(sample['applied']));max_residual=max(max_residual,float(max(abs(residual))));check(max(abs(residual))<5e-6,'Independent physical equilibrium')
  reduced=T.T@K@T;sc=np.sqrt(np.maximum(abs(np.diag(reduced)),1e-30));np.linalg.cholesky(reduced/sc[:,None]/sc[None,:]);checks+=1
  if j==0:
   native_k=np.array(r['stiffness']).reshape(n,n);tangent_error=float(np.linalg.norm(native_k-reduced)/np.linalg.norm(reduced));check(tangent_error<1e-11,'Independent loaded tangent')
  for m in sample['members']:
   if m['brace_state']:check(m['axial_force_n']>=0 and m['end_moment_nm']==[0,0],'Tension-only no bending')
 check(abs(r['mass_kg']-2529.010207788)<1e-8,'Unchanged physical mass')
 rows[name]=dict(free=n,full=len(r['full_order']),mass_relative=mass_error,tangent_relative=tangent_error,maximum_ad_force_error_n=max_force,maximum_ad_energy_error_j=max_energy,maximum_independent_equilibrium_residual_n=max_residual)
 print(name,json.dumps(rows[name]),flush=True)
comparison=assess(a.workspace);output=dict(checks=checks,cases=rows,confidence=comparison);a.output.write_text(json.dumps(output,indent=2)+'\n');print('Independent checks passed',checks,'confidence',comparison['status'])
