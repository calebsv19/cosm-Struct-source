"""Usable saved-experiment integration; no production equations in the adapter."""
import argparse,copy,json,math,subprocess,sys
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import Refusal,encode,decode,digest
from ss4.native import NativeSession
import portal_convergence_reference as ref


def main():
 p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);ws=a.output/'workspace';ws.mkdir();app=Workbench(ws,a.binary);checks=0
 def check(ok,label):
  nonlocal checks
  checks+=1
  assert ok,label
 def refused(fn,label):
  try:fn()
  except Refusal:return check(True,label)
  check(False,label)
 scene=decode((ROOT/'examples/elastic_portal_vibration.json').read_bytes());args=dict(path='experiments/portal.json',scene=scene,request_id='portal');receipt=app.execute('author_experiment',args)
 check(receipt['validation']['status']=='validated' and receipt['validation']['physical_time_advance'] is False,'author validates without advancing history');check('samples' not in receipt['validation'],'validation has no time history')
 check(app.execute('author_experiment',args)==receipt,'author retry exact')
 validation=app.execute('validate_experiment',dict(path=args['path']));check(validation['status']=='validated','ordinary validation route')
 solved=app.execute('solve_vibration_experiment',dict(path=args['path']));check(solved['status']=='completed','ordinary solve completes')
 record_args=dict(path=args['path'],request_id='portal')
 with patch.object(app.ws,'sync',side_effect=OSError('directory sync failed')):
  try:app.execute('record_vibration_experiment',record_args)
  except Refusal as error:
   check(error.status=='published_unconfirmed' and error.entity_id=='elastic_vibration_runs/portal.json','Post-link failure names the visible record')
  else:raise AssertionError('Missing late publication diagnostic')
 with patch('ss4.elastic_vibration_experiments.NativeSession',side_effect=AssertionError('duplicate solve')):
  recorded=app.execute('record_vibration_experiment',record_args)
 check({k:v for k,v in recorded.items() if k in solved}==solved,'solve/record native values identical')
 check(recorded['scene']==scene and recorded['scene_sha256']==digest((ws/args['path']).read_bytes()),'exact authored scene provenance')
 check(recorded['native']['binary_sha256'] and recorded['workbench_sha256'],'native and workbench provenance')
 check(recorded['provenance']['physical_calibration'] is False,'assigned model limits explicit')
 check(recorded['final_frame']['geometry']['mass_model'].startswith('Reference-volume diagonal'),'dynamic final-frame inertia meaning')
 check(recorded['final_frame']['balance_scope']=='Dynamic including inertia and damping','dynamic balance meaning')
 check(recorded['final_frame']['force_balance_n']<1e-4 and recorded['final_frame']['moment_balance_nm']<1e-4,'dynamic final force/moment balance')
 with patch('ss4.elastic_vibration_experiments.NativeSession',side_effect=AssertionError('unexpected solve')):
  check(app.execute('record_vibration_experiment',dict(path=args['path'],request_id='portal'))==recorded,'exact record retry performs no solve')
  check(Workbench(ws,a.output/'missing-native').execute('read_elastic_vibration',dict(request_id='portal'))==recorded,'readback does not require native binary/source')
 # Pretty external JSON must preserve its bytes rather than assuming canonical author encoding.
 pretty=json.dumps(scene,indent=3)+'\n';(ws/'experiments/pretty.json').write_text(pretty);pr=app.execute('record_vibration_experiment',dict(path='experiments/pretty.json',request_id='pretty'));check(pr['scene_sha256']==digest(pretty.encode()),'external exact bytes retained');check(app.execute('read_elastic_vibration',dict(request_id='pretty'))==pr,'pretty JSON readback seal')
 variants=[]
 def change(path,value):
  v=copy.deepcopy(scene);target=v
  for key in path[:-1]:target=target[key]
  target[path[-1]]=value;variants.append(v)
 change(['surprise'],True);change(['dynamics','dt_s'],.0013);change(['dynamics','alpha_m_per_s'],-1);change(['dynamics','sample_every_ticks'],1);change(['dynamics','density_kg_m3'],0);change(['excitation','frequency_hz'],200);change(['excitation','force_until_s'],.50001);change(['excitation','nodal_amplitudes',0,'node'],'missing');change(['excitation','nodal_amplitudes',0,'node'],'base-left');change(['frame','controls','load_factor'],.5);change(['excitation','kind'],'arbitrary');change(['excitation','nodal_amplitudes'],[scene['excitation']['nodal_amplitudes'][0]]*2)
 for i,v in enumerate(variants):
  rid=f'invalid-{i}';refused(lambda v=v,rid=rid:app.execute('author_experiment',dict(path=f'experiments/{rid}.json',scene=v,request_id=rid)),rid);check(not (ws/f'experiments/{rid}.json').exists() and not (ws/f'experiment_requests/{rid}.json').exists(),'invalid author publishes neither artifact')
 conflict=copy.deepcopy(scene);conflict['excitation']['frequency_hz']=3
 refused(lambda:app.execute('author_experiment',dict(path=args['path'],scene=conflict,request_id='different')),'occupied author path conflict');check(not (ws/'experiment_requests/different.json').exists(),'author path conflict leaves no orphan receipt')
 (ws/'experiments/changed.json').write_bytes(encode(conflict));refused(lambda:app.execute('record_vibration_experiment',dict(path='experiments/changed.json',request_id='portal')),'record request subject conflict')
 path=ws/'elastic_vibration_runs/portal.json';original=path.read_bytes();bad=decode(original,32*1024*1024);bad['summary']['peak_tick']+=1;path.write_bytes(encode(bad));refused(lambda:app.execute('read_elastic_vibration',dict(request_id='portal')),'tampered result seal');path.write_bytes(original)
 app.cancelled=lambda:True;refused(lambda:app.execute('record_vibration_experiment',dict(path=args['path'],request_id='cancelled')),'cancel before run');check(not (ws/'elastic_vibration_runs/cancelled.json').exists(),'cancel publishes no result');app.cancelled=lambda:False
 # Independent full-coordinate fixed-K/M Newmark for actual simple corner forces.
 counts=[3,2,3];u=ref.equilibrium(counts,300);_,_,K=ref.evaluate(counts,u);M=ref.mass(counts);free=ref.free_indices(counts);dt=scene['dynamics']['dt_s'];alpha=scene['dynamics']['alpha_m_per_s'];ticks=round(scene['dynamics']['duration_s']/dt);omega=2*math.pi*scene['excitation']['frequency_hz'];until=scene['excitation']['force_until_s'];amplitude=[0.]*27;amplitude[9]=amplitude[15]=scene['excitation']['nodal_amplitudes'][0]['fx_n']
 q=[0.]*27;v=q.copy();acc=q.copy();effective=[[M[i][j]*(1+alpha*dt/2)+K[i][j]*dt*dt/4 for j in range(27)] for i in range(27)];L=ref.factor(ref.beam.reduced(effective,free));reference={0:q.copy()};peak=0.;peak_tick=0
 for tick in range(1,ticks+1):
  time=tick*dt;factor=math.sin(omega*time) if time<=until+1e-12 else 0.;qp=[x+dt*y+dt*dt*z/4 for x,y,z in zip(q,v,acc)];vp=[x+dt*y/2 for x,y in zip(v,acc)];rhs=[factor*f-k-alpha*m for f,k,m in zip(amplitude,ref.multiply(K,qp),ref.multiply(M,vp))];acc=[0.]*27
  for i,x in zip(free,ref.backsolve(L,[rhs[i] for i in free])):acc[i]=x
  q=[x+dt*dt*z/4 for x,z in zip(qp,acc)];v=[x+dt*z/2 for x,z in zip(vp,acc)];magnitude=max(math.hypot(q[3*i],q[3*i+1]) for i in range(9))
  if magnitude>peak:peak=magnitude;peak_tick=tick
  if tick%scene['dynamics']['sample_every_ticks']==0 or tick==ticks:reference[tick]=q.copy()
 maximum_error=0.
 for sample in recorded['samples']:
  for actual,want in zip(sample['incremental_displacement'],reference[sample['tick']]):
   error=abs(actual-want);maximum_error=max(maximum_error,error);check(error<=2e-10+.005*peak,'independent full-coordinate Newmark displacement')
 check(abs(recorded['summary']['peak_incremental_nodal_translation_m']-peak)<=2e-10+.005*peak,'all-tick envelope matches independent un-decimated response');check(recorded['summary']['peak_tick']==peak_tick,'all-tick peak tick');check(len(recorded['samples'])==101,'bounded retained samples')
 # A stopped candidate is durable evidence, not a fabricated completed history.
 stopped=copy.deepcopy(scene)
 for load in stopped['excitation']['nodal_amplitudes']:load['fx_n']=1e6
 app.execute('author_experiment',dict(path='experiments/stop.json',scene=stopped,request_id='stop'));stop=app.execute('record_vibration_experiment',dict(path='experiments/stop.json',request_id='stop'));check(stop['status']=='stopped' and stop['completed_ticks']<stop['requested_ticks'],'physical refusal retained');check(stop['stop']['attempted_tick']==stop['completed_ticks']+1 and stop['stop']['message'],'actual failed candidate diagnostic');check(stop['samples'][-1]['tick']==stop['completed_ticks'],'last accepted state retained');check(stop['final_frame']['displacement']==stop['samples'][-1]['displacement'],'final accepted displacement consistent');check(app.execute('read_elastic_vibration',dict(request_id='stop'))==stop,'stopped run readback')
 # Exercise both real MCP catalogs/calls, including solver-free workbench readback.
 def mcp(command,workbench):
  proc=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
  serial=0
  def rpc(method,params):
   nonlocal serial
   serial+=1;proc.stdin.write(json.dumps(dict(jsonrpc='2.0',id=serial,method=method,params=params))+'\n');proc.stdin.flush();return json.loads(proc.stdout.readline())
  rpc('initialize',dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='saved-test',version='1')));proc.stdin.write(json.dumps(dict(jsonrpc='2.0',method='notifications/initialized'))+'\n');proc.stdin.flush();catalog=rpc('tools/list',{})['result']['tools'];check(all(isinstance(x['description'],str) and x['description'] for x in catalog),'MCP descriptions valid')
  tool='read_elastic_vibration' if workbench else 'elastic_vibration_validate';arguments=dict(request_id='portal') if workbench else dict(path=str(ws/'experiments/portal.json'));reply=rpc('tools/call',dict(name=tool,arguments=arguments))['result'];check(not reply['isError'],'MCP route success');payload=reply['structuredContent'];check(payload==recorded if workbench else payload['status']=='validated','MCP/native parity')
  if workbench:
   authored=rpc('tools/call',dict(name='author_experiment',arguments=dict(path='experiments/mcp-portal.json',scene=scene,request_id='mcp-portal')))['result'];check(not authored['isError'] and authored['structuredContent']['validation']['status']=='validated','actual MCP author')
   executed=rpc('tools/call',dict(name='record_vibration_experiment',arguments=dict(path='experiments/mcp-portal.json',request_id='mcp-portal')))['result'];check(not executed['isError'],'actual MCP record/run');payload=executed['structuredContent'];check(payload['samples']==recorded['samples'] and payload['summary']==recorded['summary'],'MCP execution numerical parity')
   replayed=rpc('tools/call',dict(name='read_elastic_vibration',arguments=dict(request_id='mcp-portal')))['result'];check(replayed['structuredContent']==payload,'actual MCP recorded readback')
  else:
   state=rpc('tools/call',dict(name='session_state',arguments={}))['result']['structuredContent'];check(state['revision']==0 and not state['has_model'],'ephemeral validation leaves session untouched')
  proc.stdin.close();proc.wait(timeout=10);check(proc.returncode==0,'MCP clean shutdown');proc.stdout.close();proc.stderr.close()
 mcp([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(ws),'--native',str(a.binary),'mcp-stdio'],True)
 mcp([str(a.binary),'--input-root',str(ws),'mcp-stdio'],False)
 read_cli=subprocess.run([sys.executable,'-B',str(ROOT/'tools/elastic_vibration.py'),'--workspace',str(ws),'--request-id','portal','read'],capture_output=True,text=True,check=True);check(json.loads(read_cli.stdout)['status']=='completed','human CLI solver-free read')
 # Existing bridge-vibration route still uses its previous native owner.
 legacy=decode((ROOT/'examples/bridge_vibration_experiment.json').read_bytes()) if (ROOT/'examples/bridge_vibration_experiment.json').exists() else None
 if legacy:
  result=app.execute('author_experiment',dict(path='experiments/legacy.json',scene=legacy,request_id='legacy'));check(result['validation']['schema']!='structural_sim_elastic_vibration_result_v1','legacy bridge author route retained')
 report=dict(status='passed',checks=checks,independent_maximum_displacement_error_m=maximum_error,independent_peak_translation_m=peak,peak_tick=peak_tick,invalid_cases=len(variants),retained_samples=len(recorded['samples']),stopped_tick=stop['completed_ticks'],scope='Usable CLI/MCP author/validate/solve/record/solver-free readback; native equations unchanged')
 (a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))

if __name__=='__main__':main()
