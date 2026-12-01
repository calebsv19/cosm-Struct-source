"""Actual MCP shelf study plus independent load/rotation/resource boundary audits."""
import argparse,json,subprocess,tempfile,copy,select,math
from pathlib import Path
from plate_qualification_models import plate,orthotropic

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--binary',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();rows=[];checks=0
 with tempfile.TemporaryDirectory(prefix='ss3-behavior-') as folder:
  root=Path(folder);p=subprocess.Popen([str(a.binary),'--input-root',folder,'mcp-stdio'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True);serial=0
  def rpc(method,params):
   nonlocal serial,checks
   serial+=1;p.stdin.write(json.dumps(dict(jsonrpc='2.0',id=serial,method=method,params=params))+'\n');p.stdin.flush();assert select.select([p.stdout],[],[],30)[0];r=json.loads(p.stdout.readline());assert r['id']==serial and 'error' not in r,r;checks+=1;return r['result']
  rpc('initialize',dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='ss3-qualification',version='1')));p.stdin.write(json.dumps(dict(jsonrpc='2.0',method='notifications/initialized'))+'\n');p.stdin.flush()
  def call(name,args,ok=True):
   r=rpc('tools/call',dict(name=name,arguments=args));assert r['isError']==(not ok),r;return r['structuredContent']
  rev=0
  def run(m,label,ok=True):
   nonlocal rev,checks
   path=root/(label+'.json');path.write_text(json.dumps(m));saved=a.output.parent/'behavior_inputs'/path.name;saved.parent.mkdir(exist_ok=True);saved.write_bytes(path.read_bytes());call('apply_model',dict(path=str(path),expected_revision=rev));rev+=1;r=call('solve_static',dict(expected_revision=rev),ok)
   if ok:assert call('read_result',dict(expected_revision=rev))==r;checks+=1
   return r
  base=plate(12,8,length=2,support='shelf',thickness=.018,patch=[.3,.15,.7,.85]);base['loads'][0]['pressure_pa']=-100
  for t in [.012,.018,.024]:
   m=copy.deepcopy(base);m['panels'][0]['thickness_m']=t;r=run(m,'shelf_'+str(t));sag=r['panels'][0]['max_displacement_m'];react=sum(v['fz_n'] for v in r['reactions']);assert abs(react-56)<1e-6;checks+=1
   assert min(n['w_m'] for n in r['nodes'])<0 and max(n['w_m'] for n in r['nodes'])<1e-10;checks+=1
   for n,xy in zip(r['nodes'],r['mesh']['nodes']):
    if xy['i'] in [0,12]:assert abs(n['w_m'])<1e-10;checks+=1
   rows.append(dict(study='thickness',thickness_m=t,sag_m=sag,reaction_n=react,max_utilization=r['panels'][0]['max_utilization']))
  assert rows[0]['sag_m']>rows[1]['sag_m']>rows[2]['sag_m'];checks+=1
  limit=copy.deepcopy(base);limit['panels'][0]['displacement_limit_m']=rows[1]['sag_m']*1.5;r=run(limit,'below_limit');assert not r['limits_exceeded'];checks+=1
  limit['loads'][0]['pressure_pa']=-200;r=run(limit,'above_limit');assert r['limits_exceeded'];checks+=1;assert math.isclose(r['panels'][0]['max_displacement_m'],2*rows[1]['sag_m'],rel_tol=1e-6);checks+=1
  for angle in [0,math.pi/2]:
   m=copy.deepcopy(base);m['materials'][0]['orthotropic']=orthotropic();m['panels'][0]['material_angle_rad']=angle;r=run(m,'axis_'+str(angle));rows.append(dict(study='material_axis',angle=angle,sag_m=r['panels'][0]['max_displacement_m']))
  assert abs(rows[-1]['sag_m']-rows[-2]['sag_m'])>.05*rows[-1]['sag_m'];checks+=1
  gravity=copy.deepcopy(base);gravity['loads']=[];gravity['gravity_m_s2']=[0,0,-10];r=run(gravity,'gravity');assert abs(sum(v['fz_n'] for v in r['reactions'])-r['total_mass_kg']*10)<1e-6;checks+=1
  # Manufactured rigid-reference pure couple: nu=0 cylindrical bending exactly.
  ref=plate(8,4,length=2,thickness=.03,support='cantilever');ref['materials'][0]['poisson_ratio']=0
  ref['regions']=[dict(id='root',panel='panel',edge=3,start=0,end=1,rigid=True),dict(id='tip',panel='panel',edge=1,start=0,end=1,rigid=True)]
  ref['region_supports']=[dict(id='root_support',region='root',dof_mask=56,reference=True)]
  ref['loads']=[dict(id='couple',target='tip',kind='region_resultant',components=[0,0,0,0,0,-1],pressure_pa=0)]
  ref['panels'][0]['displacement_reference_region']='root';r=run(ref,'rigid_reference_couple');D=1e10*.03**3/12
  assert math.isclose(r['panels'][0]['max_relative_displacement_m'],2/D,rel_tol=1e-6);checks+=1
  assert abs(sum(v['my_origin_nm'] for v in r['reactions'])-1)<1e-6;checks+=1
  for c in r['cells']:
   for point in c['points']:assert abs(point['moment_nm_per_m'][0]-1)<1e-6;checks+=1
  # Edge-normal rotation constraints rotate with the physical model.
  hard=plate(8,8,thickness=.03,support='hard_ss');r=run(hard,'hard_reference');sag=r['panels'][0]['max_displacement_m']
  rot=copy.deepcopy(hard);angle=.37
  for node in rot['nodes']:
   x,y=node['x_m'],node['y_m'];node['x_m']=math.cos(angle)*x-math.sin(angle)*y;node['y_m']=math.sin(angle)*x+math.cos(angle)*y
  for support in rot['region_supports']:support.update(dof_mask=40,edge_basis=True)
  r=run(rot,'rotated_edge_basis');assert math.isclose(r['panels'][0]['max_displacement_m'],sag,rel_tol=1e-6);checks+=1
  clamp=plate(8,8,thickness=.03,support='clamped');r=run(clamp,'clamp_global');sag=r['panels'][0]['max_displacement_m']
  for support in clamp['region_supports']:support['edge_basis']=True
  r=run(clamp,'clamp_edge_basis');assert math.isclose(r['panels'][0]['max_displacement_m'],sag,rel_tol=1e-6);checks+=1
  for node in clamp['nodes']:
   x,y=node['x_m'],node['y_m'];node['x_m']=math.cos(.37)*x-math.sin(.37)*y;node['y_m']=math.sin(.37)*x+math.cos(.37)*y
  r=run(clamp,'rotated_clamp_edge_basis');assert math.isclose(r['panels'][0]['max_displacement_m'],sag,rel_tol=1e-6);checks+=1
  thin=plate(4,4,thickness=1e-8,support='clamped');r=run(thin,'conditioning_refusal',False);assert r['status']=='ill_conditioned';checks+=1
  # Fully restrained, free mechanism, descriptor geometry and dense-budget refusal.
  full=plate(2,2,support='clamped');r=run(full,'clamped_small');assert r['relative_residual']<1e-10;checks+=1
  free=copy.deepcopy(base);free['region_supports']=[];r=run(free,'free',False);assert r['status']=='underconstrained';checks+=1
  cap=plate(40,40);r=run(cap,'dense_budget',False);assert r['status']=='capacity';checks+=1
  # The published physical profile remains separate from material/product certification.
  call('capabilities',{});p.stdin.close();assert p.wait(timeout=10)==0 and not p.stderr.read();checks+=1
 a.output.write_text(json.dumps(dict(checks=checks,mcp_requests=serial,studies=rows),indent=2)+'\n')
if __name__=='__main__':main()
