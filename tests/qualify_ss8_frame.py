"""Native spatial static behavioral/transport and optional independent OpenSees proof."""
import argparse,copy,json,math,subprocess,sys,tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.native import NativeSession,identity
from ss4.contracts import Refusal,encode,decode,digest
from ss8_frame_models import cantilever,connector,portal,rotate,rotated
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--opensees',action='store_true');a=p.parse_args();checks=0;cases=[]
def check(ok,label):
 global checks
 checks+=1;assert ok,label

def close(x,y,label='comparison'):
 check(math.isclose(x,y,rel_tol=1e-6,abs_tol=1e-9),f'{label}: {x} != {y}')
def refused(fn):
 try:fn()
 except Refusal:return check(True,'refused')
 raise AssertionError('expected refusal')

def oracle(m):
 import numpy as np
 import openseespy.opensees as ops
 ops.wipe();ops.model('basic','-ndm',3,'-ndf',6);tags={n['id']:i+1 for i,n in enumerate(m['nodes'])}
 for n in m['nodes']:ops.node(tags[n['id']],*n['xyz_m'])
 for s in m['supports']:ops.fix(tags[s['node']],*[int(bool(s['dof_mask']&(1<<i))) for i in range(6)])
 # Match only truly inactive released nodal rotations for axis-aligned reference fixtures.
 if m['members'][0].get('release_b',0):
  mask=m['members'][0]['release_b'];ops.fix(tags[m['members'][0]['node_b']],0,0,0,*[int(bool(mask&(1<<i))) for i in range(3)])
 for i,e in enumerate(m['members'],1):
  nodes={n['id']:np.array(n['xyz_m'],float) for n in m['nodes']};x=nodes[e['node_b']]-nodes[e['node_a']];x/=np.linalg.norm(x);y=np.array(e['local_y_hint'],float);y-=x*np.dot(x,y);y/=np.linalg.norm(y);z=np.cross(x,y);ops.geomTransf('Linear',i,*z)
  mat=m['materials'][0];sec=m['sections'][0];args=[]
  for axis,key in [('y',2),('z',4)]:
   code=int(bool(e.get('release_a',0)&key))+2*int(bool(e.get('release_b',0)&key))
   if code:args+=['-release'+axis,code]
  ops.element('elasticBeamColumn',i,tags[e['node_a']],tags[e['node_b']],sec['area_m2'],mat['youngs_modulus_pa'],mat['shear_modulus_pa'],sec['torsion_j_m4'],sec['iy_m4'],sec['iz_m4'],i,*args)
 for j in m.get('connections',[]):
  assert j['axis_x']==[1,0,0] and j['local_y_hint']==[0,1,0] and not any(j['offset_a_m']+j['offset_b_m'])
  if j['kind']==0:ops.equalDOF(tags[j['node_a']],tags[j['node_b']],*[c+1 for c in range(6) if j['dof_mask']&(1<<c)])
  else:
   mats=[];dirs=[]
   for c in range(6):
    if j['dof_mask']&(1<<c):t=100+c;ops.uniaxialMaterial('Elastic',t,j['stiffness'][c]);mats.append(t);dirs.append(c+1)
   ops.element('zeroLength',100,tags[j['node_a']],tags[j['node_b']],'-mat',*mats,'-dir',*dirs)
 ops.timeSeries('Linear',1);ops.pattern('Plain',1,1)
 for l in m['loads']:
  if l['kind']==0:ops.load(tags[l['target']],*l['values'])
 for i,e in enumerate(m['members'],1):
  nodes={n['id']:np.array(n['xyz_m'],float) for n in m['nodes']};x=nodes[e['node_b']]-nodes[e['node_a']];x/=np.linalg.norm(x);y=np.array(e['local_y_hint'],float);y-=x*np.dot(x,y);y/=np.linalg.norm(y);R=np.array([x,y,np.cross(x,y)]);q=R@np.array(m['gravity_m_s2'])*m['materials'][0]['density_kg_m3']*m['sections'][0]['area_m2']
  for l in m['loads']:
   if l['kind']==1 and l['target']==e['id']:q+=np.array(l['values'][:3]) if l['local'] else R@np.array(l['values'][:3])
  ops.eleLoad('-ele',i,'-type','-beamUniform',q[1],q[2],q[0])
 ops.constraints('Transformation');ops.numberer('RCM');ops.system('BandGeneral');ops.test('NormUnbalance',1e-8,10);ops.algorithm('Linear');ops.integrator('LoadControl',1);ops.analysis('Static');check(ops.analyze(1)==0,'OpenSees converged');ops.reactions()
 return ({k:(ops.nodeDisp(t),ops.nodeReaction(t)) for k,t in tags.items()},[ops.eleResponse(i,'localForce') for i in range(1,len(m['members'])+1)])

with tempfile.TemporaryDirectory(prefix='ss8-frame-') as td:
 root=Path(td)
 with NativeSession(a.binary,root) as session:
  def solve(m,name='case',factor=1):
   (root/(name+'.json')).write_bytes(encode(m));r=session.call('spatial_solve',dict(path=name+'.json',load_factor=factor));check(r['relative_residual']<=1e-10,'residual');check(r['scratch_bytes']<=128*1024**2,'scratch');check(not r['ss8_qualified'] and not r['physical_time_advance'],'scope');cases.append(name)
   for v in r['force_balance_n']+r['moment_balance_nm']:check(abs(v)<1e-6,'global balance')
   return r
  fixtures=[]
  for axis in range(6):
   m=cantilever();m['loads'][0]['values']=[0]*6;m['loads'][0]['values'][axis]=1000;r=solve(m,'wrench'+str(axis));mat=m['materials'][0];s=m['sections'][0];expected=[1000*2/(1e10*.02),1000*8/(3e10*s['iz_m4']),1000*8/(3e10*s['iy_m4']),1000*2/(4e9*s['torsion_j_m4']),1000*2/(1e10*s['iy_m4']),1000*2/(1e10*s['iz_m4'])][axis];close(r['nodes'][1]['displacement'][axis],expected,'analytical cantilever');fixtures.append((m,r))
  for name,m in [('combined',cantilever()),('portal',portal()),('exact',connector()),('elastic',connector(1))]:r=solve(m,name);fixtures.append((m,r))
  for local in [0,1]:
   m=portal();m['loads'].append(dict(id='uniform',target='beam1',kind=1,local=local,values=[13,-22,37,0,0,0]));r=solve(m,'distributed'+str(local));fixtures.append((m,r))
  # Consistent loads on released internal rotations must still appear in physical wrench balance.
  for release in [2,4,6]:
   m=cantilever();m['members'][0]['release_b']=release;m['loads']=[dict(id='line',target='beam',kind=1,local=1,values=[30,-100,-200,0,0,0])];r=solve(m,'distributed-release'+str(release));fixtures.append((m,r))
  for release in [2,4,6]:
   m=cantilever();m['members'][0]['release_b']=release;m['loads'][0]['values']=[0,-1000,-700,0,0,0];r=solve(m,'release'+str(release));check(r['inactive_rotations']==int(bool(release&2))+int(bool(release&4)),'inactive rotation count')
   for c in range(3):
    if release&(1<<c):close(r['members'][0]['end_forces'][9+c],0,'released moment')
   fixtures.append((m,r))
  m=connector(offset=True);r=solve(m,'eccentric');b,c=r['nodes'][1:];u=b['displacement'];close(c['displacement'][0],u[0]-u[5],'offset theta cross r x');close(c['displacement'][2],u[2]+u[3],'offset theta cross r z');check(not r['connections'][0]['force_assessed'],'no invented exact joint force')
  # Independent virtual work from transformed applied wrench at beam end.
  equiv=cantilever();f=m['loads'][0]['values'];equiv['loads'][0]['values']=f[:3]+[f[3]+f[2],f[4],f[5]-f[0]];er=solve(equiv,'offset-equivalent')
  for x,y in zip(b['displacement'],er['nodes'][1]['displacement']):close(x,y,'eccentric wrench work')
  spring=connector(1);sr=solve(spring,'spring-slip');f=spring['loads'][0]['values'];j=sr['connections'][0]
  for c in range(6):close(j['relative_displacement'][c],f[c]/spring['connections'][0]['stiffness'][c]);close(j['force_on_a_local'][c],f[c])
  hinge=connector(mask=7);hinge['supports'].append(dict(id='gauge',node='c',dof_mask=56));hinge['loads'][0]['values'][3:]=[0]*3;hr=solve(hinge,'hinge');close(hr['members'][0]['end_forces'][9],0);close(hr['members'][0]['end_forces'][10],0);close(hr['members'][0]['end_forces'][11],0)
  # Global covariance includes released independent coordinates and eccentric connection axes.
  for name,m in [('portal',portal()),('release',fixtures[-1][0]),('offset',connector(offset=True)),('elastic',connector(1))]:
   old=solve(m,name+'-original')
   for angle in [.31,1.17]:
    new=solve(rotated(m,angle),name+'-rotated'+str(angle))
    for n,nn in zip(old['nodes'],new['nodes']):
     for field in ['displacement','applied','reaction']:
      expected=rotate(n[field][:3],angle)+rotate(n[field][3:],angle)
      for x,y in zip(expected,nn[field]):close(x,y,'rotation covariance '+field)
    for om,nm in zip(old['members'],new['members']):
     for field in ['end_forces','local_displacement','uniform_load']:
      for x,y in zip(om[field],nm[field]):close(x,y,'local rotation invariance')
  # A physical very-soft spring remains active; it is not dropped as a gauge.
  soft=connector(1);soft['connections'][0]['stiffness']=[1e-12]*6;soft['loads'][0]['values']=[1e-12,0,0,0,0,0];softresult=solve(soft,'soft-physical-spring');close(softresult['connections'][0]['relative_displacement'][0],1,'soft spring retained')
  # Reordering authored records preserves physical responses, independent of input hash.
  m=portal();old=solve(m,'order-original');m['nodes'].reverse();m['members'].reverse();m['supports'].reverse();new=solve(m,'order-shuffled')
  for key in ['nodes','members']:
   for x,y in zip(old[key],new[key]):check(x==y,'deterministic sorted frame assembly')
  # Limits are explicit, conservative, scale correctly, and can be unassessed.
  m=cantilever();one=solve(m,'limits-one');two=solve(m,'limits-two',2)
  for key in ['maximum_tension_pa','maximum_compression_pa','shear_stress_bound_pa','stress_utilization','chord_deflection_bound_m','deflection_utilization']:close(two['members'][0][key],2*one['members'][0][key],'limit scaling')
  m['sections'][0]={k:v for k,v in m['sections'][0].items() if k in ['id','area_m2','iy_m4','iz_m4','torsion_j_m4']};rr=solve(m,'unassessed');check(not rr['members'][0]['stress_limits_assessed'],'missing recovery data not claimed safe')
  # Exact projected 2D mechanics: same E,A,Iz, in-plane loads and masks.
  planar=decode((ROOT/'examples/cantilever_nodal.json').read_bytes());spatial=cantilever();pm=planar['materials'][0];sec=planar['sections'][0];spatial['materials'][0]['youngs_modulus_pa']=pm['youngs_modulus_pa'];spatial['materials'][0]['shear_modulus_pa']=pm['youngs_modulus_pa']/(2*(1+pm['poisson_ratio']));spatial['sections'][0]['area_m2']=sec['width_m']*sec['height_m'];spatial['sections'][0]['iz_m4']=sec['width_m']*sec['height_m']**3/12;spatial['loads'][0]['values']=[0,-1000,0,0,0,0]
  (root/'projection.json').write_bytes(encode(planar));pr=session.solve(root/'projection.json');sr=solve(spatial,'planar-projection')
  for pn,sn in zip(pr['nodes'],sr['nodes']):
   for pi,si in [('ux_m',0),('uy_m',1),('rz_rad',5)]:close(pn[pi],sn['displacement'][si],'projected planar displacement')
  # Headless transports share the command and preserve legacy static/dynamic owners.
  m=cantilever();r=solve(m,'transport');cli=decode(subprocess.check_output([str(a.binary),'--input-root',td,'spatial-solve','transport.json']));expected=copy.deepcopy(r);expected['revision']=0;check(cli==expected,'CLI parity')
  packets=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='SS8-frame',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list'),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='spatial_solve',arguments=dict(path='transport.json')))]
  output=subprocess.check_output([str(a.binary),'--input-root',td,'mcp-stdio'],input=b''.join(encode(x) for x in packets));responses=[decode(x) for x in output.splitlines()];check(responses[2]['result']['structuredContent']==expected,'MCP parity');tool=next(t for t in responses[1]['result']['tools'] if t['name']=='spatial_solve');check(tool['inputSchema']['required']==['path'] and tool['annotations']['readOnlyHint'],'MCP discovery')
  (root/'legacy.json').write_bytes((ROOT/'examples/cantilever_nodal.json').read_bytes());session.solve(root/'legacy.json');state=session.call('read_result',dict(expected_revision=session.revision));session.call('dynamic_open',dict(path='legacy.json',expected_tick=0,period=dict(numerator=1,denominator=10000),steps=8));session.call('dynamic_advance',dict(expected_tick=0,ticks=2));dynamic=session.call('dynamic_read',dict(expected_tick=2,inspection=True));solve(cantilever(),'owner-preservation')
  bad=[]
  for change in ['mechanism','overflow','negative-spring','offset-mismatch','missing-J','invalid-load','inactive-moment','internal-torsion','shell','capacity','free-capacity','ill-conditioning']:
   m=cantilever()
   if change=='mechanism':m['supports']=[]
   if change=='overflow':m['loads'][0]['values'][0]=1e308
   if change=='negative-spring':m=connector(1);m['connections'][0]['stiffness'][2]=-1
   if change=='offset-mismatch':m=connector();m['connections'][0]['offset_a_m']=[0,1,0]
   if change=='missing-J':del m['sections'][0]['torsion_j_m4']
   if change=='invalid-load':m['loads'][0]['local']=1
   if change=='inactive-moment':m['members'][0]['release_b']=4
   if change=='internal-torsion':m['members'][0]['release_a']=m['members'][0]['release_b']=1
   if change=='shell':m=decode((ROOT/'examples/spatial_shell_foundation.json').read_bytes());m['panels'][0]['thickness_m']=10
   if change=='capacity':m['members']=[dict(m['members'][0],id='m'+str(i),release_a=7,release_b=7) for i in range(84)]
   if change=='free-capacity':
    m['nodes']=[dict(id='n'+str(i).zfill(2),xyz_m=[i,0,0]) for i in range(45)];m['members']=[dict(m['members'][0],id='m'+str(i),node_a=m['nodes'][i]['id'],node_b=m['nodes'][i+1]['id']) for i in range(44)];m['supports'][0]['node']='n00';m['loads'][0]['target']='n44'
   if change=='ill-conditioning':
    m=connector(1);m['connections'][0]['stiffness']=[1e30]*6
   (root/'bad.json').write_bytes(encode(m));refused(lambda:session.call('spatial_solve',dict(path='bad.json',load_factor=1e6 if change=='overflow' else 1)));bad.append(change)
  for candidate in [dict(path='../bad.json'),dict(path='transport.json',load_factor=1000001),dict(path='transport.json',unexpected=1)]:refused(lambda:session.call('spatial_solve',candidate))
  check(state==session.call('read_result',dict(expected_revision=session.revision)),'legacy accepted result preserved');check(dynamic==session.call('dynamic_read',dict(expected_tick=2,inspection=True)),'dynamic state preserved')
  if a.opensees:
   for m,r in fixtures:
    reference,endforces=oracle(m)
    for member,forces in zip(m['members'],endforces):
     actual=next(x for x in r['members'] if x['id']==member['id'])
     for x,y in zip(actual['end_forces'],forces):close(x,y,'OpenSees local end force')
    for n in r['nodes']:
     disp,reaction=reference[n['id']]
     for x,y in zip(n['displacement'],disp):close(x,y,'OpenSees displacement')
     # Tied-node internal reactions are not uniquely apportioned by constraint handlers.
     if not m['connections']:
      for x,y in zip(n['reaction'],reaction):close(x,y,'OpenSees reaction')
  if a.opensees:
   # Subdivide an independent reference model; compare internal stations against
   # our continuous field, including uniform-load terms absent from nodal-only interpolation.
   import numpy as np
   for fixed in [False,True]:
    m=cantilever();m['loads']=[dict(id='distributed',target='beam',kind=1,local=1,values=[20,-1000,-300,0,0,0])]
    if fixed:m['supports'].append(dict(id='fixb',node='b',dof_mask=63))
    r=solve(m,'field-fixed'+str(fixed));sub=copy.deepcopy(m);sub['members']=[];sub['loads']=[];count=8
    for i in range(1,count):sub['nodes'].append(dict(id='s'+str(i),xyz_m=[2*i/count,0,0]))
    ids=['a']+['s'+str(i) for i in range(1,count)]+['b']
    for i in range(count):
     sub['members'].append(dict(m['members'][0],id='segment'+str(i),node_a=ids[i],node_b=ids[i+1]));sub['loads'].append(dict(m['loads'][0],id='line'+str(i),target='segment'+str(i)))
    ref,_=oracle(sub)
    for i in range(1,count):
     xi=i/count
     for c in range(3):
      coeff=r['members'][0]['displacement_coefficients'][c];value=sum(coeff[j]*xi**j for j in range(5));close(value,ref['s'+str(i)][0][c],'OpenSees subdivided interior displacement')
  a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(dict(status='pass',checks=checks,cases=cases,refusals=bad,opensees_cases=len(fixtures) if a.opensees else 0,native=identity(a.binary),contract_sha256=digest((ROOT/'config/ss8_frame_static.json').read_bytes())),indent=2)+'\n');print(f'SS8 frame: {len(cases)} cases, {checks} checks passed')
