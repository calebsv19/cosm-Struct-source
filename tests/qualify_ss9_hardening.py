"""Bounded static capacity, analytical response, exact old controls and resource evidence."""
import argparse,copy,json,math,subprocess,time,tempfile,resource
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--baseline',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();ROOT=Path(__file__).resolve().parents[1];checks=0;cases=[];measurements=[]
def check(v,msg):
 global checks
 checks+=1;assert v,msg

def close(x,y,kind='force'):
 floor=dict(displacement=1e-12,force=1e-6,stress=1e-3,strain=1e-12,energy=1e-10)[kind];check(abs(x-y)<=floor+1e-9*max(abs(x),abs(y)),f'{kind}: {x} vs {y}')

def strip(x):
 if isinstance(x,dict):return {k:strip(v) for k,v in x.items() if k!='core_version'}
 if isinstance(x,list):return [strip(v) for v in x]
 return x
# Baseline is an immutable pre-edit build. Verify its binary hash, not current source bytes.
import hashlib
record=json.loads((a.baseline.parent.parent/'build_identity.json').read_text());check(hashlib.sha256(a.baseline.read_bytes()).hexdigest()==record['binary_sha256'],'baseline binary hash')
a.output.parent.mkdir(parents=True,exist_ok=True)
with tempfile.TemporaryDirectory(prefix='capacity-',dir=a.output.parent) as td:
 root=Path(td)
 def model(count,mode='free',mechanical=False,permuted=False):
  base=json.loads((ROOT/'examples/thermal_slender_member.json').read_text());m=copy.deepcopy(base);m['nodes']=[dict(id='n'+str(i),xyz_m=[i/count,0,0]) for i in range(count+1)];m['members']=[dict(base['members'][0],id='m'+str(i),node_a='n'+str(i),node_b='n'+str(i+1)) for i in range(count)];m['supports']=[dict(id='fix',node='n0',dof_mask=63)]
  if mode=='fixed':m['supports'].append(dict(id='right',node='n'+str(count),dof_mask=63))
  if mode=='spring':
   m['nodes'].append(dict(id='ground',xyz_m=[1,0,0]));m['supports'].append(dict(id='groundfix',node='ground',dof_mask=63));m['connections']=[dict(id='spring',node_a='n'+str(count),node_b='ground',kind=1,dof_mask=1,axis_x=[1,0,0],local_y_hint=[0,1,0],offset_a_m=[0,0,0],offset_b_m=[0,0,0],stiffness=[4e6,0,0,0,0,0])]
  if mechanical:m['loads']=[dict(id='force',target='n'+str(count),kind=0,local=0,values=[100,.2,0,.02,0,.03])]
  t=dict(schema='structural_sim_prescribed_member_temperature_v1',members=[dict(member='m'+str(i),temperature_k=343.15 if i<count//2 else 273.15,stress_free_temperature_k=293.15,expansion_per_k=12e-6) for i in range(count)])
  if permuted:
   for node in m['nodes']:x,y,z=node['xyz_m'];node['xyz_m']=[z,x,y]
   for member in m['members']:member['local_y_hint']=[0,0,1]
  return m,t
 def solve(binary,m,t,factor=1,expect=True):
  (root/'model.json').write_text(json.dumps(m,allow_nan=False));(root/'temperature.json').write_text(json.dumps(t,allow_nan=False));start=time.monotonic()
  proc=subprocess.run([str(binary),'--input-root',str(root),'agent-stdio'],input=json.dumps(dict(id=1,command='spatial_solve',arguments=dict(path='model.json',thermal_path='temperature.json',load_factor=factor)))+'\n',capture_output=True,text=True,timeout=15)
  reply=json.loads(proc.stdout)
  elapsed=time.monotonic()-start
  if not expect:check(not reply['ok'],'oversized candidate refused');return reply['error'],elapsed
  check(proc.returncode==0 and reply['ok'],proc.stderr or proc.stdout);check(elapsed<10,'selected-host bounded solve time');return reply['result'],elapsed
 def reference(m,t,r,mode='free',factor=1,mechanical=False,axis=0):
  count=len(m['members']);D=sum(x['expansion_per_k']*(x['temperature_k']-x['stress_free_temperature_k'])/count for x in t['members']);C=1/2e7;P=100*factor if mechanical else 0;k=4e6 if mode=='spring' else 0;u=0 if mode=='fixed' else (D+P*C)/(1+k*C);N=-D/C if mode=='fixed' else P-k*u;nodes={x['id']:x for x in r['nodes']}
  tip=nodes['n'+str(count)];close(tip['displacement'][axis],u,'displacement');close(nodes['n0']['reaction'][axis],-N)
  for member in r['members']:close(member['end_forces'][6],N);close(member['mean_elastic_axial_strain'],N/2e7,'strain')
  if not mechanical:close(r['strain_energy_j'],.5*N*N*C+.5*k*u*u,'energy')
  check(r['relative_residual']<=1e-10 and r['minimum_scaled_pivot']>1e-10,'unchanged numerical admission');check(r['scratch_bytes']<=128*1024*1024,'unchanged native scratch bound')
  if mechanical:
   EI=2e11*(1e-8/12);close(tip['displacement'][1],factor*(.2/(3*EI)+.03/(2*EI)),'displacement');close(tip['displacement'][3],factor*.02/(8e10*.1406e-8),'displacement')
 for count in [16,32,42,64]:
  for repeat in range(3):
   m,t=model(count);r,elapsed=solve(a.binary,m,t);reference(m,t,r)
   measurements.append(dict(segments=count,repeat=repeat,seconds=elapsed,scratch_bytes=r['scratch_bytes'],free_coordinates=r['free_coordinates'],minimum_scaled_pivot=r['minimum_scaled_pivot'],relative_residual=r['relative_residual']))
  cases.append('repeated resource/axial reference '+str(count))
  if count<=42:
   old,_=solve(a.baseline,m,t);check(strip(old)==strip(r),'exact pre-change static equality below original limit');cases.append('exact prior static '+str(count))
 for mode in ['free','fixed','spring']:
  m,t=model(64,mode);r,_=solve(a.binary,m,t);reference(m,t,r,mode);cases.append('64 thermal '+mode)
 for factor in [-1,0,2]:
  m,t=model(64,'free',True);r,_=solve(a.binary,m,t,factor);reference(m,t,r,'free',factor,True);cases.append('64 thermal+mechanical '+str(factor))
 m,t=model(64,permuted=True);r,_=solve(a.binary,m,t);reference(m,t,r,axis=1);cases.append('64 signed-axis world permutation')
 m,t=model(65);result,_=solve(a.binary,m,t,expect=False);check('capacity' in json.dumps(result),'new static capacity remains bounded');cases.append('65 static capacity refusal')
 # Dynamic admission remains separate even though the static model can now solve.
 for count in [43,64]:
  m,t=model(count);(root/'model.json').write_text(json.dumps(m));proc=subprocess.run([str(a.binary),'--input-root',str(root),'agent-stdio'],input=json.dumps(dict(id=1,command='dynamic_baseline',arguments=dict(path='model.json',spatial=True)))+'\n',capture_output=True,text=True);reply=json.loads(proc.stdout);check(not reply['ok'] and reply['error']['status']=='capacity','dynamic256 refusal before fixed buffers');cases.append('dynamic unchanged refusal '+str(count))
report=dict(status='pass',cases=len(cases),checks=checks,case_names=cases,measurements=measurements,resource_scope='selected-host wall time per fresh process; native scratch bytes per result; no throughput or total RSS bound',static_free_limit=384,dynamic_free_limit=256,full_coordinate_limit=512,scratch_limit_bytes=128*1024*1024)
a.output.write_text(json.dumps(report,indent=2)+'\n');print('PASS structural hardening',len(cases),'cases',checks,'checks')
