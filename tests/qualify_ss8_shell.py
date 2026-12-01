"""SS8.7–9 native shell/mixed fields, reference corpus, covariance and refusal gates."""
import argparse,copy,json,math,subprocess,sys,tempfile,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.native import NativeSession,identity
from ss4.contracts import Refusal,encode,decode,digest
from ss8_shell_models import plate,corner,box,mixed,distributor,patch,base
from ss8_frame_models import rotated,rotate
from ss8_shell_reference import opensees,navier,navier_fields
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--opensees',action='store_true');a=p.parse_args();checks=0;rows=[];references=[];started=time.monotonic()
def check(ok,label):
 global checks
 checks+=1;assert ok,label

def close(x,y,label='comparison',rtol=1e-6,atol=1e-9):check(math.isclose(x,y,rel_tol=rtol,abs_tol=atol),f'{label}: {x} != {y}')
def refused(fn,status=None):
 try:fn()
 except Refusal as e:check(status is None or e.status==status,'refusal '+e.status);return
 raise AssertionError('expected refusal')
def peak(r):return max(abs(n['displacement'][2]) for n in r['nodes'])
def byid(r):return {n['id']:n for n in r['nodes']}
with tempfile.TemporaryDirectory(prefix='ss8-shell-native-') as td:
 root=Path(td)
 with NativeSession(a.binary,root) as session:
  def solve(m,name,factor=1):
   (root/(name+'.json')).write_bytes(encode(m));r=session.call('spatial_solve',dict(path=name+'.json',load_factor=factor));check(r['checkpoint']=='SS8.9','checkpoint');check(r['relative_residual']<=1e-10,'equilibrium residual');check(r['scratch_bytes']<=128*1024**2,'scratch');check(r['drilling_energy_fraction']<=.01,'global artificial energy');check(not r['ss8_qualified'] and not r['physical_time_advance'],'scope')
   loadscale=max(1,sum(abs(x) for n in r['nodes'] for x in n['applied']));lengthscale=max(1,max(abs(x) for n in m['nodes'] for x in n['xyz_m']))
   for x in r['force_balance_n']:check(abs(x)<=1e-8*loadscale,'force balance')
   for x in r['moment_balance_nm']:check(abs(x)<=1e-8*loadscale*lengthscale,'moment balance')
   for panel in r['panels']:
    check(panel['drilling_energy_fraction']<=.1,'cell artificial energy');check(len(panel['points'])==4,'raw 2x2 fields')
    for q in panel['points']:
     t=panel['thickness_m']
     for c in range(3):close(q['top_stress_pa'][c],q['membrane_n_per_m'][c]/t-6*q['moment_nm_per_m'][c]/t**2,'combined top stress');close(q['bottom_stress_pa'][c],q['membrane_n_per_m'][c]/t+6*q['moment_nm_per_m'][c]/t**2,'combined bottom stress')
   rows.append(dict(name=name,nodes=len(m['nodes']),cells=len(m['panels']),free=r['free_coordinates'],drilling_fraction=r['drilling_energy_fraction']));return r
  # Mesh and thickness convergence, two independent constitutive families.
  for ortho in [False,True]:
   for thickness in [.002,.02,.05]:
    errors=[]
    for n in [2,4,8]:
     m=plate(n,thickness,ortho,pressure=-1000*(thickness/.02)**3);r=solve(m,f'navier-{ortho}-{thickness}-{n}');reference=navier(m);mid=byid(r)[f'plate-n{n//2}-{n//2}']['displacement'][2];error=abs(mid/reference-1);errors.append(error);check(abs(mid)<.01,'small-deflection reference amplitude')
     if n==8:
      check(error<.02,'fine Navier deflection error<2%');# Interior region uses physical world coordinates across all authored cells.
      points=[q for panel in r['panels'] for q in panel['points'] if all(.25<=x<=.75 for x in q['xyz_m'][:2])];wref,mref,qref=navier_fields(m,[q['xyz_m'][:2] for q in points]);actual=np.array([q['moment_nm_per_m'] for q in points]);field_error=float(np.max(np.abs(actual-mref))/np.max(np.abs(mref)));check(field_error<.08,'interior moment/stress error<8%');references.append(dict(kind='Navier Mindlin',orthotropic=ortho,thickness=thickness,deflection_error=error,interior_moment_error=field_error,region='world x/y in [.25,.75]'))
    check(errors[2]<errors[1]<errors[0],'monotonic mesh convergence')
  # Thickness response and axis exchange have independent expected directions.
  thin=solve(plate(4,.01),'thin');thick=solve(plate(4,.02),'thick');check(peak(thin)>7*peak(thick),'thickness cubed trend')
  m=plate(4,.02,True);m['panels'][0]['material_angle_rad']=0
  for pcell in m['panels']:pcell['material_angle_rad']=math.pi/2
  rotated_grain=solve(m,'grain90');swap=copy.deepcopy(m)
  for pcell in swap['panels']:pcell['material_angle_rad']=0
  mat=swap['materials'][0];mat['ex_pa'],mat['ey_pa']=mat['ey_pa'],mat['ex_pa'];mat['nu_xy']*=mat['ex_pa']/mat['ey_pa'];mat['gxz_pa'],mat['gyz_pa']=mat['gyz_pa'],mat['gxz_pa'];swapped=solve(swap,'grain-exchange')
  for n,nn in zip(rotated_grain['nodes'],swapped['nodes']):
   for x,y in zip(n['displacement'],nn['displacement']):close(x,y,'orthotropic axes exchange')
  # Combined in-plane and pressure/gravity loads, exact scaling and disabled limits.
  m=plate(3,support='clamped');m['gravity_m_s2']=[1,2,-9.81]
  for pcell in m['panels']:m['loads'].append(dict(id='tangent-'+pcell['id'],target=pcell['id'],kind=2,local=1,values=[30,-20,0,0,0,0]))
  one=solve(m,'combined');two=solve(m,'combined-double',2)
  close(two['strain_energy_j'],4*one['strain_energy_j'],'energy scaling')
  for po,pt in zip(one['panels'],two['panels']):
   close(pt['maximum_sampled_utilization'],2*po['maximum_sampled_utilization']);close(pt['deflection_utilization'],2*po['deflection_utilization'])
  disabled=copy.deepcopy(m)
  for mat in disabled['materials']:
   for key in ['allowable_tension_pa','allowable_compression_pa','allowable_shear_pa']:mat.pop(key,None)
  for pcell in disabled['panels']:pcell.pop('deflection_limit_m',None)
  rr=solve(disabled,'unassessed');check(all(not p['stress_limits_assessed'] and not p['deflection_limit_assessed'] for p in rr['panels']),'unassessed flags')
  # Edge traction patch and membrane exact solution in a rectangle.
  m=base();ids=patch(m,'patch',[0,0,0],[1,0,0],[0,1,0],1,1);m['supports']=[dict(id='a',node=ids[0,0],dof_mask=31),dict(id='d',node=ids[0,1],dof_mask=29)];m['loads']=[dict(id='traction',target='patch-c0-0',kind=3,edge=1,local=1,values=[1000,0,0,0,0,0])];r=solve(m,'traction')
  for q in r['panels'][0]['points']:close(q['membrane_n_per_m'][0],1000);close(q['membrane_n_per_m'][1],0);close(q['membrane_n_per_m'][2],0);close(q['material_top_stress_pa'][0],50000)
  # Explicit noncoplanar/mixed assemblies, springs, offsets and no load duplication.
  corpus=[('corner',corner(3)),('corner-elastic',corner(3,True)),('open-box',box(3)),('mixed',mixed()),('mixed-elastic',mixed(elastic=True)),('distributor',distributor())]
  for name,m in corpus:
   r=solve(m,name);base_r=r
   if name!='distributor':
    for angle in [.37,1.13]:
     rotated_result=solve(rotated(m,angle),name+'-world'+str(angle))
     for n,nn in zip(r['nodes'],rotated_result['nodes']):
      for field in ['displacement','applied','reaction']:
       expected=rotate(n[field][:3],angle)+rotate(n[field][3:],angle)
       for x,y in zip(expected,nn[field]):close(x,y,'world covariance '+field,atol=1e-7)
     for pcell,other in zip(r['panels'],rotated_result['panels']):
      for q,qq in zip(pcell['points'],other['points']):
       for field in ['membrane_n_per_m','moment_nm_per_m','shear_n_per_m','top_stress_pa','material_bottom_stress_pa']:
        for x,y in zip(q[field],qq[field]):close(x,y,'local field covariance',atol=1e-5)
   values=[]
   for alpha in [1e-4,1e-3,1e-2]:
    changed=copy.deepcopy(m);changed['shell_drilling_factor']=alpha;res=solve(changed,name+'-drill'+str(alpha));values.append(np.array([n['displacement'] for n in res['nodes']]))
   scale=max(1e-12,float(np.max(np.abs(values[1]))));check(float(np.max(np.abs(values[0]-values[2])))/scale<.01,'drilling sensitivity<1%')
   if a.opensees and name!='distributor':
    reference,fields=opensees(m);actual=np.array([n['displacement'] for n in r['nodes']]);expected=np.array([reference[n['id']]['displacement'] for n in r['nodes']]);relative=float(np.max(np.abs(actual[:,:3]-expected[:,:3]))/np.max(np.abs(expected[:,:3])));rotation_difference=float(np.max(np.abs(actual[:,3:]-expected[:,3:]))/np.max(np.abs(expected[:,3:])));check(relative<.01,f'independent assembly {name} translation<1%: {relative}');references.append(dict(kind='OpenSees Bbar ShellMITC4 assembly',name=name,relative_translation=relative,relative_rotations_including_drilling=rotation_difference,rotation_scope='different drilling/membrane formulations; reported comparison, no common 1% rotation claim'))
  # Normal reversal preserves world response and swaps physical top/bottom surfaces.
  for ortho in [False,True]:
   m=plate(3,ortho=ortho,support='clamped');old=solve(m,'normal-original'+str(ortho));reverse=copy.deepcopy(m)
   for pcell in reverse['panels']:pcell['nodes']=[pcell['nodes'][i] for i in [0,3,2,1]];pcell['material_angle_rad']=math.pi/2-pcell['material_angle_rad']
   for l in reverse['loads']:l['local']=0
   new=solve(reverse,'normal-reversed'+str(ortho))
   for n,nn in zip(old['nodes'],new['nodes']):
    for x,y in zip(n['displacement'],nn['displacement']):close(x,y,'normal reversal world response')
   for pcell,other in zip(old['panels'],new['panels']):
    for q in pcell['points']:
     qq=min(other['points'],key=lambda z:sum((x-y)**2 for x,y in zip(q['xyz_m'],z['xyz_m'])))
     for c in range(3):close(qq['material_top_stress_pa'][c],q['material_bottom_stress_pa'][c]*(1 if c<2 else -1),'normal reversal surface stress')
  # Matched external plate fields and global reactions (OpenSees moment sign is opposite).
  if a.opensees:
   for t in [.002,.02,.05]:
    m=plate(4,t,pressure=-1000*(t/.02)**3);r=solve(m,'opensees-plate'+str(t));ref,fields=opensees(m)
    for n in r['nodes']:
     for x,y in zip(n['displacement'],ref[n['id']]['displacement']):close(x,y,'OpenSees plate displacement')
     for x,y in zip(n['reaction'],ref[n['id']]['reaction']):check(abs(x-y)<=1e-6*max(1,abs(y),sum(abs(z) for node in r['nodes'] for z in node['applied'])),'OpenSees reaction scaled by applied wrench norm')
    for pcell in r['panels']:
     response=fields[pcell['id']]
     for qi,oi in enumerate([0,1,3,2]):
      q=pcell['points'][qi]
      for c in range(3):close(q['moment_nm_per_m'][c],-response[oi*8+3+c],'OpenSees moment convention',atol=1e-6)
      for c in range(2):close(q['shear_n_per_m'][c],response[oi*8+6+c],'OpenSees transverse shear',atol=1e-6)
    references.append(dict(kind='OpenSees matched plate nodal and Gauss fields',thickness=t))
  # Actual transport parity, persistent owner preservation and structured refusals.
  m=corner();r=solve(m,'transport');cli=decode(subprocess.check_output([str(a.binary),'--input-root',td,'spatial-solve','transport.json']));check(cli==r,'CLI parity')
  packets=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='SS8-shell',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='spatial_solve',arguments=dict(path='transport.json')))]
  response=subprocess.check_output([str(a.binary),'--input-root',td,'mcp-stdio'],input=b''.join(encode(x) for x in packets));out=[decode(x) for x in response.splitlines()];check(out[1]['result']['structuredContent']==r,'MCP parity')
  (root/'legacy.json').write_bytes((ROOT/'examples/cantilever_nodal.json').read_bytes());session.solve(root/'legacy.json');saved=session.call('read_result',dict(expected_revision=session.revision));session.call('dynamic_open',dict(path='legacy.json',expected_tick=0,period=dict(numerator=1,denominator=10000),steps=8));session.call('dynamic_advance',dict(expected_tick=0,ticks=2));dynamic=session.call('dynamic_read',dict(expected_tick=2,inspection=True));solve(corner(),'owner-preservation-shell')
  for change in ['coincident-no-joint','warped','skew','duplicate','thick','aspect','mechanism','drill-factor','drill-dominated','negative-material','partial-allowables','overflow','bad-edge','unsupported-couple','capacity']:
   bad=plate(1,support='cantilever')
   if change=='coincident-no-joint':bad=corner(2,True);bad['connections']=[]
   if change=='warped':bad['nodes'][2]['xyz_m'][2]=.01
   if change=='skew':bad['nodes'][2]['xyz_m'][0]+=.1
   if change=='duplicate':bad['panels'].append(dict(bad['panels'][0],id='copy'))
   if change=='thick':bad['panels'][0]['thickness_m']=1
   if change=='aspect':
    for n in bad['nodes']:n['xyz_m'][0]*=21
   if change=='mechanism':bad['supports']=[]
   if change=='drill-factor':bad['shell_drilling_factor']=-1
   if change=='drill-dominated':bad['loads']=[dict(id='moment',target='plate-n1-0',kind=0,local=0,values=[0,0,0,0,0,100])]
   if change=='negative-material':bad['materials'][0]['shear_modulus_pa']=-1
   if change=='partial-allowables':del bad['materials'][0]['allowable_tension_pa']
   if change=='overflow':bad['loads'][0]['values'][2]=1e308
   if change=='bad-edge':bad['loads'][0].update(kind=3,edge=4)
   if change=='unsupported-couple':bad['loads'][0]['values'][5]=1
   if change=='capacity':bad['panels']=[dict(bad['panels'][0],id='p'+str(i)) for i in range(65)]
   (root/'bad.json').write_bytes(encode(bad));refused(lambda:session.call('spatial_solve',dict(path='bad.json',load_factor=1e6 if change=='overflow' else 1)))
  check(session.call('read_result',dict(expected_revision=session.revision))==saved,'planar accepted result preserved');check(session.call('dynamic_read',dict(expected_tick=2,inspection=True))==dynamic,'dynamic accepted checkpoint preserved')
  report=dict(status='pass',checks=checks,cases=len(rows),rows=rows,references=references,opensees=a.opensees,elapsed_s=time.monotonic()-started,native=identity(a.binary),contract_sha256=digest((ROOT/'config/ss8_shell_static.json').read_bytes()));a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,indent=2)+'\n');print('SS8 shell qualification:',len(rows),'cases,',checks,'checks PASS')
