"""Stage1 acceptance/refusal against actual native-produced/replayed Thermal data."""
import argparse,copy,json,sys,tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.storage import Workspace
from ss4.contracts import decode,encode,Refusal,digest
from ss9.plastic_examples import create
from ss9.plastic_contract import prepare,specification,derive
p=argparse.ArgumentParser();p.add_argument('--thermal-native',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True);work=a.output/'workspace';work.mkdir();trace=create(work,a.thermal_native);ws=Workspace(work);checks=0
with tempfile.TemporaryDirectory(dir=a.output) as scratch:
 s,source,doc,mapping,samples,files=prepare(ws,a.thermal_native,'free.json',scratch);assert len(samples)==61 and samples[-1]==dict(sample=60,time_num=6000,time_den=1);checks+=1
 assert all(step['temperature_k'][0]==step['temperature_k'][1]==float.fromhex(row[0]) for step,row in zip(doc['steps'],trace['samples']));checks+=1
 before={p.name:p.read_bytes() for p in work.iterdir() if p.is_file()};template=decode(files['template.json'])
 mutations=[lambda x:x.update(axis='through_section'),lambda x:x['steps'][1].update(sample=0),lambda x:x['steps'][1].update(sample=2),lambda x:x['steps'].pop(),lambda x:x['cells'][0].update(end_m=2),lambda x:x.update(engine='0'*64)]
 for mutate in mutations:
  bad=copy.deepcopy(s);mutate(bad)
  try:
   specification(bad)
   # Source identity belongs to native validate; direct derive pins only geometry/time.
   if bad['engine']!=s['engine']:
    ws.publish('bad-identity.json',encode(bad));prepare(ws,a.thermal_native,'bad-identity.json',scratch)
   else:derive(template,trace,bad)
  except Refusal:checks+=1
  else:raise AssertionError('Expected refusal')
 for mutate in [lambda t:t['model']['length_m'].__setitem__(0,2),lambda t:t['model']['fibers'][0].update(area_m2=.002),lambda t:t['thermal']['reference_k'].__setitem__(0,-1),lambda t:t['thermal']['expansion_per_k'].__setitem__(0,1)]:
  t=copy.deepcopy(template);mutate(t)
  try:derive(t,trace,s)
  except Refusal:checks+=1
  else:raise AssertionError('Expected descriptor refusal')
 for mutate in [lambda t:t['spatial'].update(temperature_unit='C'),lambda t:t['samples'][1].__setitem__(0,'300.0'),lambda t:t['scenario'].update(step_den=0)]:
  t=copy.deepcopy(trace);mutate(t)
  try:derive(template,t,s)
  except Refusal:checks+=1
  else:raise AssertionError('Expected source refusal')
 assert all((work/name).read_bytes()==raw for name,raw in before.items());checks+=1
report=dict(status='passed',stage=1,checks=checks,source_engine=source['engine'],source_sha256=source['thermal_sha256'],validator=source['validator'],samples=len(samples),time_policy=source['time_policy']);(a.output/'result.json').write_bytes(encode(report));print(json.dumps(report))
