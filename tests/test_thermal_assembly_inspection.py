"""CP4.7 solver-free assembly inspection and real comparison fixtures."""
import argparse,copy,json,subprocess,sys,shutil
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode,decode,digest,Refusal,MAX_RESULT
from ss4.dispatch import Workbench
from ss9.assembly_reader import read
from ss9.inspection import bundle
from ss9.assembly_inspection import inspect
from ss9.fields import compatible
p=argparse.ArgumentParser();p.add_argument('--studies',type=Path,required=True);p.add_argument('--scratch',type=Path,required=True);p.add_argument('--binary',type=Path,required=True);p.add_argument('--thermal-native',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();shutil.copytree(a.studies,a.scratch);ws=a.scratch;app=Workbench(ws,a.binary,a.thermal_native);checks=0

def check(x,msg):
 global checks
 checks+=1;assert x,msg

def refusal(fn,msg):
 try:fn()
 except Refusal:check(True,msg)
 else:raise AssertionError(msg)
saved=read(app.ws,'assembly-entry');folder=ws/'thermal_runs/assembly-entry';spec=decode((folder/'request.json').read_bytes());(ws/spec['model_path']).write_bytes((folder/'template.json').read_bytes())
for source in spec['sources']:(ws/source['result_path']).write_bytes((folder/('source-'+source['id']+'.json')).read_bytes())
spec['request_id']='assembly-compare';spec['load_factor']=2;(ws/'comparison.json').write_bytes(encode(spec));app.execute('run_thermal_history',dict(path='comparison.json'))
view=app.execute('read_thermal_view',dict(request_id='assembly-entry'));check(view['time_identity']=='assembly_case','case identity')
for f,snapshot in zip(view['frames'],saved['snapshots']):
 check(f['result']==snapshot['result'],'physical results unchanged');check(f['thermal_sample']['case_index']==snapshot['case_index'],'global index')
 for pnt in f['points']:
  if pnt['kind']!='members':continue
  raw=next(x for x in f['result']['members'] if x['id']==pnt['id'])
  check(pnt['fields']['elastic_strain']==raw['mean_elastic_axial_strain'],'elastic field')
  check('axial_force_n' in pnt['fields'],'all members mechanical fields')
  if not pnt['thermal_available']:
   for key in ['temperature_k','delta_temperature_k','thermal_strain']:check(key not in pnt['fields'],'unavailable '+key)
   check(pnt['thermal_mode']=='mechanical_only','unheated classification')
  else:
   cell=next(c for c in f['cells'] if c['member']==pnt['id']);check(pnt['source_id']==cell['source_id'] and pnt['parent_member']==cell['parent_member'],'source/parent mapping');check(cell['source_sample']==next(s['sample'] for s in f['thermal_sample']['sources'] if s['source_id']==cell['source_id']),'source-local sample')
 vals=[p['fields']['temperature_k'] for f in view['frames'] for p in f['points'] if 'temperature_k' in p['fields']]
check(view['ranges']['temperature_k']==dict(low=min(vals),high=max(vals),count=len(vals)),'shared scales exclude unavailable');check(min(vals)>0,'no neutral zeroK')
selected=app.execute('read_thermal_assembly_inspection',dict(request_id='assembly-entry',case_index=2));check(selected['frame']==view['frames'][2],'common single-case parity');check(selected['frame']['thermal_sample']['sources'][1]['sample']==80,'case2 differs from source sample80')
refusal(lambda:inspect(app.ws,'assembly-entry',True),'boolean case');refusal(lambda:inspect(app.ws,'assembly-entry',50),'absent case');refusal(lambda:app.execute('read_thermal_inspection',dict(request_id='assembly-entry',sample=2)),'legacy sample selector refused')
comparison=app.execute('read_thermal_comparison',dict(request_id='assembly-entry',comparison_id='assembly-compare'));check('comparison' in comparison,'matched comparison')
for mutate in [lambda x:x['provenance']['source']['binding_sources'][0].update(result_sha256='0'*64),lambda x:x['frames'][0]['assembly']['global_case']['sources'][0].update(sample=1),lambda x:x['frames'][0]['model']['nodes'][0]['xyz_m'].__setitem__(0,1),lambda x:x['frames'][0]['cells'][0].update(expansion_per_k=0)]:
 bad=copy.deepcopy(view);mutate(bad);refusal(lambda:compatible(view,bad),'incompatible comparison')
base=[sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(ws),'--native','/no-solver']
check(decode(subprocess.check_output(base+['read_thermal_assembly_inspection','--arguments','{"request_id":"assembly-entry","case_index":2}']),MAX_RESULT)==selected,'actual CLI read parity')
args=dict(request_id='assembly-entry',case_index=2)
response=decode(subprocess.check_output(base+['agent-stdio'],input=encode(dict(id=1,command='read_thermal_assembly_inspection',arguments=args))),MAX_RESULT);check(response['ok'] and response['result']==selected,'agent case-inspection parity')
messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='cp4-inspect',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='read_thermal_assembly_inspection',arguments=args))]
replies=[decode(x,MAX_RESULT) for x in subprocess.check_output(base+['mcp-stdio'],input=b''.join(encode(x) for x in messages)).splitlines()];check(replies[-1]['result']['structuredContent']==selected,'MCP case-inspection parity')

reader=[sys.executable,'-B',str(ROOT/'tools/spatial_viewer.py'),'--workspace',str(ws),'--thermal-history','assembly-entry']
initial=decode(subprocess.check_output(reader+['--thermal-case','2']),MAX_RESULT);check(initial['initial_case']==2,'explicit native case opening');check(subprocess.run(reader+['--thermal-sample','2'],capture_output=True).returncode==2,'ambiguous sample launch refused')
(a.output.parent/'assembly-view.json').write_bytes(encode(comparison));a.output.write_bytes(encode(dict(status='passed',checks=checks,cases=4,source_bindings=2,solver_used_for_inspection=False,physical_results_unchanged=True)));print('Assembly inspection/fields/comparison PASS',checks)
