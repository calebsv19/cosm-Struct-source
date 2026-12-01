"""SS8.16–17 end-to-end examples, strict source identities and transport parity."""
import argparse,copy,json,math,subprocess,sys,time,re
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss8.examples import create
from ss8.viewer import bundle
from ss4.storage import Workspace
from ss4.dispatch import Workbench
from ss4.contracts import encode,decode,Refusal,digest
from ss4.native import identity
from ss4.results import read_case
from ss7.inspection import history
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--workspace',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--sanitized',action='store_true');a=p.parse_args();checks=0

def check(value,why):
 global checks
 checks+=1;assert value,why

def refused(fn):
 try:fn()
 except Refusal:check(True,'refusal');return
 raise AssertionError('Expected refusal')

create(a.workspace,a.binary);ws=Workspace(a.workspace);workbench=Workbench(a.workspace,a.binary);view=bundle(ws,'spatial_examples');frames={x['label']:x for x in view['frames']}
for name,f in frames.items():
 record,_,_=read_case(ws,'spatial_examples',name);check(f['result']==record['result'],'unchanged raw accepted result')
 for point in f['points']:
  if point['kind']=='panels':
   check(math.isclose(sum(x*x for x in point['u']),sum(x*x for x in point['raw']['displacement_m']),rel_tol=1e-9,abs_tol=1e-24),'local-to-world displacement preserves length')
   check(math.isclose(sum(x*y for x,y in zip(point['u'],point['basis'][2])),point['raw']['displacement_m'][2],rel_tol=1e-9,abs_tol=1e-14),'world displacement normal equals native local normal')
  check(len(point['xyz'])==3 and len(point['u'])==3,'world XYZ/vector');check(all(math.isfinite(x) for x in point['fields'].values()),'finite assessed values')
energy=lambda name:frames[name]['result']['strain_energy_j']
check(energy('cabinet_thick')<energy('cabinet')/2,'increased panel thickness reduces compliance');check(energy('cabinet_grain90')>energy('cabinet')*1.2,'weak transverse shelf grain increases compliance');check(math.isclose(energy('cabinet_double_load'),4*energy('cabinet'),rel_tol=1e-9),'load factor energy square');check(energy('joint_soft')>energy('joint'),'softer connection increases compliance')
# Exact force/displacement linear scaling independent of the rendering adapter.
for before,after in zip(frames['cabinet']['result']['nodes'],frames['cabinet_double_load']['result']['nodes']):
 for x,y in zip(before['displacement'],after['displacement']):check(math.isclose(2*x,y,rel_tol=1e-8,abs_tol=1e-12),'linear response')
for name,command,args in [('study','read_spatial_study',dict(request_id='spatial_examples')),('history','read_spatial_history',dict(request_id='spatial_history',attempt_id='initial')),('overlay','read_spatial_overlay',dict(request_id='scene_result'))]:
 expected=workbench.execute(command,args);check(expected['physical_time_advance'] is False,'inspection does not advance physics');(a.output.parent/(name+'-view.json')).write_bytes(encode(expected))
 cli=decode(subprocess.check_output([str(a.binary.parent/'structural_sim_workbench'),'--workspace',str(a.workspace),command,'--arguments',json.dumps(args)]),32*1024*1024);check(cli==expected,'CLI readback parity')
 agent=decode(subprocess.check_output([str(a.binary.parent/'structural_sim_workbench'),'--workspace',str(a.workspace),'agent-stdio'],input=encode(dict(id=1,command=command,arguments=args))),32*1024*1024);check(agent['ok'] and agent['result']==expected,'agent readback parity')
 packets=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='SS8',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name=command,arguments=args))]
 replies=subprocess.check_output([str(a.binary.parent/'structural_sim_workbench'),'--workspace',str(a.workspace),'mcp-stdio'],input=b''.join(encode(x) for x in packets)).splitlines();actual=decode(replies[-1],32*1024*1024)['result'];check(not actual['isError'] and actual['structuredContent']==expected,'MCP parity')
 frozen=decode(subprocess.check_output([sys.executable,'-B',str(ROOT/'tools/spatial_viewer.py'),'--workspace',str(a.workspace),*( ['--request-id','spatial_examples'] if name=='study' else ['--request-id','spatial_history','--attempt-id','initial'] if name=='history' else ['--scene-overlay','scene_result'])]),32*1024*1024);check(frozen==expected,'solver-free viewer ingress parity')
 if name=='history':
  h=history(ws,'spatial_history','initial');check([f['time_s'] for f in expected['frames']]==[f['state']['time_s'] for f in h['frames']],'exact retained time axis');check(all(x['result']==y['inspection'] for x,y in zip(expected['frames'],h['frames'])),'unchanged dynamic raw fields')
 if name=='overlay':check(any(x['source_ids'] for x in expected['frames'][0]['points']),'full source IDs in frozen mapping viewer')
# In-place drift must refuse attachment while frozen mapping stays readable.
selection=decode(ws.read('selection.json'));selection['materials'][0]['density_kg_m3']+=1;(a.workspace/'changed-selection.json').write_bytes(encode(selection));refused(lambda:workbench.execute('check_scene_overlay',dict(request_id='scene_result',path='changed-selection.json')));check(workbench.execute('read_spatial_overlay',dict(request_id='scene_result'))['frames'],'frozen overlay remains readable')
# Actual selected process RSS, wall time and output budgets (frame/shell/mixed).
resources=[]
for name,modelname in [('frame','spatial_cantilever_static'),('shell','spatial_shell_plate_static'),('mixed','spatial_frame_shell_shelf_static')]:
 model=decode((ROOT/'examples'/(modelname+'.json')).read_bytes());raw=encode(model);(a.workspace/'resource-model.json').write_bytes(raw);rid='resource_'+name;spec=dict(schema='structural_sim_dynamic_run_v1',request_id=rid,model_path='resource-model.json',model_sha256=digest(raw),config=dict(spatial=True,period=dict(numerator=1,denominator=100000),steps=64),sample_every=8,segment_steps=8);(a.workspace/'resource.json').write_bytes(encode(spec));start=time.monotonic();proc=subprocess.run(['/usr/bin/time','-l',str(a.binary.parent/'structural_sim_worker'),'--workspace',str(a.workspace),'--dynamic','resource.json'],capture_output=True,timeout=60);elapsed=time.monotonic()-start;check(proc.returncode==0,proc.stderr.decode());rss=int(re.search(rb'(\d+)\s+maximum resident set size',proc.stderr)[1]);size=sum(p.stat().st_size for p in (a.workspace/'dynamic_runs'/rid).rglob('*') if p.is_file());check(rss<(768 if a.sanitized else 512)*1024**2,'selected RSS');check(elapsed<60 and size<64*1024**2,'wall/output');resources.append(dict(name=name,seconds=elapsed,rss_bytes=rss,saved_bytes=size));
 bad=copy.deepcopy(spec);bad['request_id']='oversize';bad['config']['steps']=16385;(a.workspace/'bad-resource.json').write_bytes(encode(bad));refused(lambda:workbench.execute('run_dynamic',dict(path='bad-resource.json')));check(not (a.workspace/'dynamic_runs/oversize/receipt.json').exists(),'capacity refusal before acceptance')
a.output.write_bytes(encode(dict(status='pass',checks=checks,energy_j={name:energy(name) for name in frames},resources=resources,view_sha256=view['content_sha256'],native=identity(a.binary),whole_ss8_qualified=False,scope='SS8.16–17 examples and selected workload bounds; no arbitrary capacity or final SS8 qualification')));print('SS8 workbench',checks,'checks PASS')
