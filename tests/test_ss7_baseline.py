"""SS7.5–6 native CLI/agent/MCP histories, initialization and damping checks."""
import argparse,copy,hashlib,json,math,subprocess,sys,tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.native import NativeSession,identity
from ss4.contracts import Refusal
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();frozen=json.loads((ROOT/'config/ss7_baseline.json').read_text());checks=0;cases=[]

def check(v,message):
 global checks
 checks+=1;assert v,message

def near(x,y):return abs(x-y)<=1e-9+1e-7*abs(y)
check(identity(a.binary)['core_version']==frozen['core_version'],'Frozen core');check(frozen['limits']['free_coordinates']==768 and frozen['budgets']['selected_low_mode_continuum_relative']==.005,'Frozen limits/budget')
with tempfile.TemporaryDirectory(prefix='ss7-baseline-') as name:
 root=Path(name)
 for fixture in ['cantilever_nodal','membrane_tension','plate_shelf_patch']:
  model=json.loads((ROOT/'examples'/(fixture+'.json')).read_text())
  for panel in model['panels']:panel['divisions_x']=2;panel['divisions_y']=2
  (root/'model.json').write_text(json.dumps(model))
  with NativeSession(a.binary,root) as s:
   static=s.solve(root/'model.json');state=s.call('session_state',{});saved=s.call('read_result',dict(expected_revision=s.revision))
   base=s.call('dynamic_baseline',dict(path='model.json'));cli=json.loads(subprocess.check_output([str(a.binary),'--input-root',str(root),'dynamic-baseline','model.json']));check(base==cli,'CLI/agent exact parity');check(base['physical_time_advance'] is False and base['ss7_qualified'] is False,'No stepping/full qualification');n=base['free_coordinates'];check(len(base['free_order'])==n and len(base['expansion'])==base['coordinates'],'Labeled basis/expansion')
   preload=s.call('dynamic_baseline',dict(path='model.json',initial=dict(kind='preload',time_s=0)));check(preload['kinetic_energy_j']==0,'Preload stationary');check(preload['initial_relative_residual']<=1e-10,'Preload equilibrium');check(math.sqrt(sum(sum(preload['mass'][i*n+j]*preload['a'][j] for j in range(n))**2 for i in range(n))) <= 1e-10*max(math.sqrt(sum(x*x for x in preload['reduced_force'])),1), 'Preload inertial residual relative to forcing');check(preload['strain_energy_j']>0,'Preload elastic energy')
   history=dict(knots=[dict(time_s=0,value=0),dict(time_s=2,value=2)],interpolation='smooth',outside='reject')
   smooth=s.call('dynamic_baseline',dict(path='model.json',history=history,initial=dict(kind='preload',time_s=1)));check(near(smooth['load_factor'],1) and near(smooth['load_factor_rate_per_s'],1.875) and near(smooth['load_factor_acceleration_per_s2'],0),'C2 midpoint value/derivatives');check(smooth['u']==preload['u'],'Same factor same initialized displacement')
   end=s.call('dynamic_baseline',dict(path='model.json',history=history,initial=dict(kind='preload',time_s=2)));check(near(end['load_factor'],2) and end['load_factor_rate_per_s']==0,'C2 endpoint');check(all(near(x,2*y) for x,y in zip(end['u'],preload['u'])),'Load scaling at preload')
   zero=s.call('dynamic_baseline',dict(path='model.json',history=history,initial=dict(kind='zero',time_s=0)));check(not any(zero['a']) and not any(zero['u']),'Zero factor zero state')
   velocity=[x*.001 for x in base['modes'][0]['reduced_vector']];alpha=.2;beta=.00001
   damped=s.call('dynamic_baseline',dict(path='model.json',damping=dict(alpha_m=alpha,beta_k=beta),initial=dict(kind='authored',u=preload['u'],v=velocity,time_s=0)))
   check(damped['damping_power_w']>=0 and damped['kinetic_energy_j']>0,'Passive authored state');check(damped['initial_relative_residual']<=1e-10,'Damped initial balance');c=damped['damping'];m=damped['mass'];k=damped['stiffness'];check(all(near(x,alpha*y+beta*z) for x,y,z in zip(c,m,k)),'Separated Rayleigh matrix')
   vector=base['modes'][0]['reduced_vector'];modal=sum(vector[i]*c[i*n+j]*vector[j] for i in range(n) for j in range(n));eigen=base['modes'][0]['eigenvalue'];check(near(modal,alpha+beta*eigen),'Mass-normalized modal damping');omega=math.sqrt(eigen);zeta=modal/(2*omega);check(zeta>=0 and math.exp(-zeta*omega*1)<=1,'Analytical modal envelope decays; no native trajectory claim')
   invalid=[dict(damping=dict(alpha_m=-1)),dict(damping=dict(beta_k=True)),dict(history=dict(history,knots=[dict(time_s=0,value=0),dict(time_s=0,value=1)])),dict(history=history,initial=dict(kind='zero',time_s=3)),dict(initial=dict(kind='authored',u=[],v=[])),dict(initial=dict(kind='zero',u=[0]*n)),dict(initial=dict(kind='preload',a=[0]*n)),dict(mode_count=0),dict(mode_count=True),dict(mode_count=17),dict(history=dict(history,outside='clamp')),dict(initial=dict(kind='zero',time_s=-1))]
   for args in invalid:
    try:s.call('dynamic_baseline',dict(path='model.json',**args))
    except Refusal:check(True,'Invalid request refused')
    else:raise AssertionError('Invalid request admitted '+str(args))
   check(s.call('session_state',{})==state and s.call('read_result',dict(expected_revision=s.revision))==saved,'All inspection/refusals preserve static owner')
   bad=copy.deepcopy(model)
   if bad['profile']=='frame_2d':bad['support_count']=0;bad['supports']=[]
   else:bad['supports']=[];bad['region_supports']=[]
   bad.pop('support_count',None);(root/'unsupported.json').write_text(json.dumps(bad))
   try:s.call('dynamic_baseline',dict(path='unsupported.json'))
   except Refusal:check(True,'Rigid mechanisms refused')
   else:raise AssertionError('Free-flight admitted')
   check(s.call('dynamic_baseline',dict(path='model.json'))==base,'Valid continuation after refusal')
   if fixture=='cantilever_nodal':
    payload=s.call('dynamic_baseline',dict(path='model.json',masses=[dict(id='payload',node='b',mass_kg=5,inertia_kg_m2=2)]));check(near(payload['mass_kg'],base['mass_kg']+5),'Frame payload mapped to modal system')
   # Native MCP serves the same schema/implementation and copied baseline.
   req=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='SS7',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list'),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='dynamic_baseline',arguments=dict(path='model.json')))]
   result=subprocess.run([str(a.binary),'--input-root',str(root),'mcp-stdio'],input=''.join(json.dumps(x)+'\n' for x in req),capture_output=True,text=True,check=True);replies=[json.loads(x) for x in result.stdout.splitlines()];tool=next(t for t in replies[1]['result']['tools'] if t['name']=='dynamic_baseline');check(tool['annotations']['readOnlyHint'] and not tool['inputSchema']['additionalProperties'],'MCP typed read-only discovery');check(replies[2]['result']['structuredContent']==base,'MCP/agent/CLI parity')
   cases.append(dict(fixture=fixture,free=n,modal_damping_ratio=zeta,initial_residual=damped['initial_relative_residual'],energy_j=preload['strain_energy_j']))
check(identity(a.binary)['core_version']==frozen['core_version'],'Final identity');a.output.parent.mkdir(parents=True,exist_ok=True)
with a.output.open('x') as f:json.dump(dict(status='pass',scope='SS7.4–SS7.6',ss7_qualified=False,physical_time_advance=False,checks=checks,cases=cases,native=identity(a.binary),contract=frozen,contract_sha256=hashlib.sha256((ROOT/'config/ss7_baseline.json').read_bytes()).hexdigest(),test_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()),f,indent=2);f.write('\n')
print('SS7 baseline',checks,'headless/history/damping/MCP checks PASS')
