"""Independent axial-compliance/eigenstrain references; no thermal-engine dependency."""
import argparse,copy,json,math,subprocess,sys,tempfile,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.native import NativeSession,identity
from ss4.contracts import Refusal
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--baseline',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();checks=0;cases=[]
def check(v,why):
 global checks
 checks+=1;assert v,why

def close(x,y,kind='force'):
 floor=dict(displacement=1e-12,force=1e-6,stress=1e-3,strain=1e-12,energy=1e-10)[kind];check(abs(x-y)<=floor+1e-9*max(abs(x),abs(y)),f'{kind}: {x} vs {y}')

def make(lengths,es=None,areas=None):
 m=json.loads((ROOT/'examples/thermal_slender_member.json').read_text());n=len(lengths);es=es or [2e11]*n;areas=areas or [1e-4]*n;m['nodes']=[dict(id='n0',xyz_m=[0,0,0])];x=0
 for i,L in enumerate(lengths):x+=L;m['nodes'].append(dict(id='n'+str(i+1),xyz_m=[x,0,0]))
 m['members']=[dict(m['members'][0],id='m'+str(i),node_a='n'+str(i),node_b='n'+str(i+1),material='mat'+str(i),section='sec'+str(i)) for i in range(n)]
 m['materials']=[dict(m['materials'][0],id='mat'+str(i),youngs_modulus_pa=es[i],shear_modulus_pa=.4*es[i]) for i in range(n)]
 m['sections']=[dict(m['sections'][0],id='sec'+str(i),area_m2=areas[i],iy_m4=areas[i]**2/12,iz_m4=areas[i]**2/12,torsion_j_m4=.1406*areas[i]**2,extreme_y_m=math.sqrt(areas[i])/2,extreme_z_m=math.sqrt(areas[i])/2) for i in range(n)];m['supports']=[dict(id='anchor',node='n0',dof_mask=63)];m['loads']=[];return m

def temp(values,alphas=None,refs=None):
 alphas=alphas or [12e-6]*len(values);refs=refs or [293.15]*len(values)
 return dict(schema='structural_sim_prescribed_member_temperature_v1',members=[dict(member='m'+str(i),temperature_k=v,stress_free_temperature_k=refs[i],expansion_per_k=alphas[i]) for i,v in enumerate(values)])

def strip(v):
 if isinstance(v,dict):return {k:strip(x) for k,x in v.items() if k not in ('core_version','scratch_bytes','scratch_estimate_bytes')}
 if isinstance(v,list):return [strip(x) for x in v]
 return v

a.output.parent.mkdir(parents=True,exist_ok=True)
with tempfile.TemporaryDirectory(prefix='thermal-proof-',dir=a.output.parent) as td:
 root=Path(td)
 def write(name,data): (root/name).write_text(json.dumps(data,allow_nan=False));return name
 with NativeSession(a.binary,root) as s:
  def solve(m,t,factor=1):
   write('model.json',m);write('temperature.json',t);return s.call('spatial_solve',dict(path='model.json',thermal_path='temperature.json',load_factor=factor))
  def reference(m,t,restraint='free',spring=None,load=0):
   lengths=[abs(m['nodes'][i+1]['xyz_m'][0]-m['nodes'][i]['xyz_m'][0]) for i in range(len(m['members']))];eps=[x['expansion_per_k']*(x['temperature_k']-x['stress_free_temperature_k']) for x in t['members']];EA=[mat['youngs_modulus_pa']*sec['area_m2'] for mat,sec in zip(m['materials'],m['sections'])];C=sum(L/k for L,k in zip(lengths,EA));D=sum(L*e for L,e in zip(lengths,eps));u=0 if restraint=='fixed' else (D+load*C)/(1+(spring or 0)*C);N=-D/C if restraint=='fixed' else load-(spring or 0)*u
   return lengths,eps,EA,C,u,N
  def axial(name,m,t,restraint='free',spring=None,load=0,factor=1):
   lengths,eps,EA,C,u,N=reference(m,t,restraint,spring,load*factor)
   if restraint=='fixed':m['supports'].append(dict(id='right',node='n'+str(len(lengths)),dof_mask=63))
   if spring:
    tip='n'+str(len(lengths));m['nodes'].append(dict(id='ground',xyz_m=list(m['nodes'][-1]['xyz_m'])));m['supports'].append(dict(id='groundfix',node='ground',dof_mask=63));m['connections']=[dict(id='spring',node_a=tip,node_b='ground',kind=1,dof_mask=1,axis_x=[1,0,0],local_y_hint=[0,1,0],offset_a_m=[0,0,0],offset_b_m=[0,0,0],stiffness=[spring,0,0,0,0,0])]
   if load:m['loads']=[dict(id='load',target='n'+str(len(lengths)),kind=0,local=0,values=[load,0,0,0,0,0])]
   r=solve(m,t,factor);nodes={x['id']:x for x in r['nodes']};members={x['id']:x for x in r['members']};x=0
   for i,(L,e,k) in enumerate(zip(lengths,eps,EA)):
    x+=L*(e+N/k);close(nodes['n'+str(i+1)]['displacement'][0],x,'displacement');p=members['m'+str(i)];close(-p['end_forces'][0],N);close(p['end_forces'][6],N);close(p['mean_elastic_axial_strain'],N/k,'strain');close(p['thermal_strain'],e,'strain');close(p['maximum_compression_pa'],max(0,-N/m['sections'][i]['area_m2']),'stress');close(p['maximum_tension_pa'],max(0,N/m['sections'][i]['area_m2']),'stress')
   close(nodes['n'+str(len(lengths))]['displacement'][0],u,'displacement');close(nodes['n0']['reaction'][0],-N);close(r['strain_energy_j'],.5*N*N*C+.5*(spring or 0)*u*u,'energy')
   for v in r['force_balance_n']:close(v,0)
   check(r['prescribed_thermal_strain'] and r['relative_residual']<=1e-10,'thermal metadata/residual');cases.append(name);return r
  for dt in [-100,0,50,100]:
   for mode in ['free','fixed','spring']:axial('uniform '+str(dt)+' '+mode,make([1]),temp([293.15+dt]),'fixed' if mode=='fixed' else 'free',spring=4e6 if mode=='spring' else None)
  for L,E,A in [(.1,1e6,1e-6),(2,7e10,2e-4),(10,2e11,1e-3)]:
   for mode in ['free','fixed']:axial('SI scale '+mode,make([L],[E],[A]),temp([343.15]),mode)
  for parts in [1,2,4,8]:
   axial('subdivision '+str(parts),make([1/parts]*parts),temp([343.15]*parts),'fixed');axial('free subdivision '+str(parts),make([1/parts]*parts),temp([343.15]*parts))
  for mode in ['free','fixed','spring']:
   axial('material/temperature segments '+mode,make([.3,.7,1],[2e11,7e10,1e10],[1e-4,2e-4,1.5e-4]),temp([343.15,273.15,333.15],[12e-6,23e-6,7e-6]),'fixed' if mode=='fixed' else 'free',spring=1e6 if mode=='spring' else None)
  for parts in [1,2,4]:
   axial('piecewise field refinement '+str(parts),make([.5/parts]*parts+[1.5/parts]*parts),temp([343.15]*parts+[273.15]*parts),'fixed')
  axial('signed expansion coefficient',make([1]),temp([343.15],[-12e-6]),'fixed')
  for factor in [-2,0,1,3]:axial('load factor thermal separation '+str(factor),make([1]),temp([343.15]),spring=4e6,load=100,factor=factor)
  # Explicit heating/cooling to Tref has no residual static response.
  for T in [343.15,253.15,293.15]:axial('elastic return '+str(T),make([1]),temp([T]))
  axial('explicit nondefault stress-free temperature',make([1]),temp([523.15],refs=[423.15]),'fixed')
  m=make([1]);t=temp([343.15]);hot=solve(m,t);m['loads']=[dict(id='load',target='n1',kind=0,local=0,values=[100,.2,-.3,.02,.03,.04])];both=solve(m,t);zero=temp([293.15]);mechanical=solve(m,zero)
  for i,n in enumerate(both['nodes']):
   for j,x in enumerate(n['displacement']):close(x,hot['nodes'][i]['displacement'][j]+mechanical['nodes'][i]['displacement'][j],'displacement')
  iso=s.call('spatial_solve',dict(path='model.json'))
  for x,y in zip(iso['nodes'],mechanical['nodes']):
   for field in ['displacement','reaction','applied']:
    for v,w in zip(x[field],y[field]):close(v,w,'displacement' if field=='displacement' else 'force')
  close(iso['strain_energy_j'],mechanical['strain_energy_j'],'energy');cases.append('mechanical/thermal superposition and zero-increment identity')
  # Member orientation reversal preserves world response and local tensile sign.
  m=make([.4,.6]);t=temp([343.15,273.15]);base=solve(m,t)
  for e in m['members']:e['node_a'],e['node_b']=e['node_b'],e['node_a']
  reverse=solve(m,t)
  for x,y in zip(base['nodes'],reverse['nodes']):
   for v,w in zip(x['displacement'],y['displacement']):close(v,w,'displacement')
  sys.path.insert(0,str(ROOT/'tests'));from ss8_frame_models import rotated,rotate
  m=make([1]);t=temp([343.15]);r=solve(rotated(m,.73),t);expected=rotate([.0006,0,0],.73)
  for x,y in zip(r['nodes'][1]['displacement'][:3],expected):close(x,y,'displacement')
  cases.append('member reversal and world rotation')
  # Uniform mechanical axial loading retains its exact recovery polynomial;
  # only the nodal/generalized energy is claimed, excluding the static bubble.
  m=make([1]);m['loads']=[dict(id='line',target='m0',kind=1,local=1,values=[200,0,0,0,0,0])];r=solve(m,temp([343.15]));q=200;EA=2e7;member=r['members'][0]
  close(r['nodes'][1]['displacement'][0],.0006+q/(2*EA),'displacement');close(member['maximum_tension_pa'],q/1e-4,'stress');close(member['maximum_compression_pa'],0,'stress');close(r['strain_energy_j'],q*q/(8*EA),'energy')
  c=member['displacement_coefficients'][0]
  for xi in [0,.25,.5,.75,1]:close(2e11*(c[1]+2*c[2]*xi-.0006),q/1e-4*(1-xi),'stress')
  cases.append('uniform mechanical load and eigenstrain recovery/energy scope')
  # Full CLI/agent/MCP exact dispatch parity, no alternate calculation path.
  m=make([1]);t=temp([343.15]);expected=solve(m,t);cli=json.loads(subprocess.check_output([str(a.binary),'--input-root',str(root),'spatial-solve','model.json','--thermal-input','temperature.json']));check(cli==expected,'direct CLI/native parity')
  packets=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='thermal-proof',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='spatial_solve',arguments=dict(path='model.json',thermal_path='temperature.json')))]
  out=subprocess.check_output([str(a.binary),'--input-root',str(root),'mcp-stdio'],input=''.join(json.dumps(x)+'\n' for x in packets).encode());reply=json.loads(out.splitlines()[-1])['result'];check(not reply['isError'] and reply['structuredContent']==expected,'actual MCP parity')
  # Preserve a separately accepted planar result across every thermal refusal.
  write('legacy.json',json.loads((ROOT/'examples/cantilever_nodal.json').read_text()));s.solve(root/'legacy.json');saved=s.call('read_result',dict(expected_revision=s.revision))
  invalid=[]
  for change in ['missing temperature','missing reference','missing coefficient','unknown member','duplicate','missing member','negative absolute','overflow','gradient','mapping','nan']:
   bad=copy.deepcopy(t)
   if change=='missing temperature':del bad['members'][0]['temperature_k']
   if change=='missing reference':del bad['members'][0]['stress_free_temperature_k']
   if change=='missing coefficient':del bad['members'][0]['expansion_per_k']
   if change=='unknown member':bad['members'][0]['member']='absent'
   if change=='duplicate':bad['members']*=2
   if change=='missing member':bad['members']=[]
   if change=='negative absolute':bad['members'][0]['temperature_k']=-1
   if change=='overflow':bad['members'][0]['expansion_per_k']=1e308
   if change in ['gradient','mapping']:bad[change]={}
   raw=json.dumps(bad) if change!='nan' else json.dumps(bad).replace('343.15','NaN');(root/'temperature.json').write_text(raw)
   try:s.call('spatial_solve',dict(path='model.json',thermal_path='temperature.json'));raise AssertionError('Invalid thermal input admitted '+change)
   except Refusal:check(s.call('read_result',dict(expected_revision=s.revision))==saved,'accepted planar owner preserved');invalid.append(change)
  write('model.json',make([.5,.5]));duplicate=temp([343.15,343.15]);duplicate['members'][1]['member']='m0';write('temperature.json',duplicate)
  try:s.call('spatial_solve',dict(path='model.json',thermal_path='temperature.json'));raise AssertionError('duplicate member mapping admitted')
  except Refusal:check(s.call('read_result',dict(expected_revision=s.revision))==saved,'duplicate mapping preserves accepted owner')
  for args in [dict(path='model.json',thermal_path='../temperature.json'),dict(path='model.json',thermal_path=None)]:
   try:s.call('spatial_solve',args);raise AssertionError('invalid thermal path admitted')
   except Refusal:check(s.call('read_result',dict(expected_revision=s.revision))==saved,'invalid path preserves accepted owner')
  write('temperature.json',t);write('shell.json',json.loads((ROOT/'examples/spatial_shell_plate_static.json').read_text()))
  try:s.call('spatial_solve',dict(path='shell.json',thermal_path='temperature.json'));raise AssertionError('thermal shell admitted')
  except Refusal as e:check(e.status=='unsupported','explicit shell refusal')
 # Baseline executable was captured before changing source; invoke directly, not
 # through a current-source identity wrapper that must reject historical inputs.
 baseline_cases=[]
 for path in ['cantilever_nodal.json','membrane_tension.json','dynamic_plate_model.json','spatial_cantilever_static.json','spatial_shell_plate_static.json','spatial_frame_shell_shelf_static.json']:
  command='spatial-solve' if path.startswith('spatial') else 'solve-static';args=['--input-root',str(ROOT),command,'examples/'+path];old=strip(json.loads(subprocess.check_output([str(a.baseline),*args])));new=strip(json.loads(subprocess.check_output([str(a.binary),*args])));check(old==new,'exact isothermal baseline '+path);baseline_cases.append(path)
for path,u,force,energy in [('thermal_slender_member.json',.0006,0,0),('thermal_restrained_member.json',0,-12000,3.6),('thermal_spring_restraint.json',.0005,-2000,.6)]:
 r=json.loads(subprocess.check_output([str(a.binary),'--input-root',str(ROOT),'spatial-solve','examples/'+path,'--thermal-input','examples/thermal_slender_temperature.json']));nodes={n['id']:n for n in r['nodes']};close(nodes['b']['displacement'][0],u,'displacement');close(-r['members'][0]['end_forces'][0],force);close(r['strain_energy_j'],energy,'energy');cases.append('delivered '+path)
report=dict(status='pass',checkpoint='SS9.thermal1',checks=checks,cases=cases,refusals=invalid,baseline_cases=baseline_cases,native=identity(a.binary),baseline_binary_sha256=hashlib.sha256(a.baseline.read_bytes()).hexdigest(),gates=dict(relative=1e-9,displacement_m=1e-12,force_n=1e-6,stress_pa=1e-3,strain=1e-12,energy_j=1e-10),stop_before='checkpoint2 TS9 mapping')
a.output.write_text(json.dumps(report,indent=2)+'\n');print('Thermal strain',len(cases),'cases',checks,'checks PASS')
