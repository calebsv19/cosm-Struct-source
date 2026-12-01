"""Actual native study output commit, cancellation and unknown-reply recovery."""
import argparse,copy,json,pathlib,sys
from unittest.mock import patch
r=pathlib.Path(__file__).resolve().parents[1];sys.path.insert(0,str(r/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import encode,Refusal
from ss4.engine import run_study,cancel_run
from ss4.results import read_run
p=argparse.ArgumentParser();p.add_argument('--binary',type=pathlib.Path,required=True);p.add_argument('--output',type=pathlib.Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
checks=0
for boundary in ['cases/one.json','manifest.json','READY']:
 for when in ['before','after']:
  for cancel in [False,True]:
   out=a.output/(boundary.replace('/','-')+'-'+when+'-'+str(cancel));out.mkdir();app=Workbench(out,a.binary.resolve());model=json.loads((r/'examples/cantilever_nodal.json').read_text());auth=app.execute('author_model',dict(path='models/base.json',model=model,request_id='author'));spec=dict(schema='structural_sim_study_v1',request_id='job',failure_policy='stop',cases=[dict(id=k,model_path='models/base.json',model_sha256=auth['model_sha256'],load_factor=i+1) for i,k in enumerate(['one','two'])]);raw=encode(spec);publish=app.ws.publish;fired=False
   def fault(path,data):
    global fired
    match=path=='runs/job/'+boundary
    if match and when=='before':
     fired=True
     if cancel:cancel_run(app.ws,'job')
     raise EOFError('injected unknown commit/reply boundary')
    publish(path,data)
    if match and when=='after':
     fired=True
     if cancel:cancel_run(app.ws,'job')
     raise EOFError('injected unknown reply after commit')
   with patch.object(app.ws,'publish',side_effect=fault):
    try:run_study(app.ws,a.binary.resolve(),raw);raise AssertionError('fault absent')
    except EOFError:pass
   assert fired
   held=read_run(app.ws,'job');prior=copy.deepcopy(held);existing={p:p.read_bytes() for p in (out/'runs/job/cases').glob('*.json')}
   resumed=run_study(app.ws,a.binary.resolve(),raw)
   assert all(p.read_bytes()==v for p,v in existing.items()) and held==prior
   expected='cancelled' if cancel and boundary=='cases/one.json' else 'completed'
   assert resumed['status']==expected,(boundary,when,cancel,resumed)
   replay=run_study(app.ws,a.binary.resolve(),raw);assert replay['replayed'] and replay['status']==expected
   conflict=copy.deepcopy(spec);conflict['cases'][0]['load_factor']=3
   try:run_study(app.ws,a.binary.resolve(),encode(conflict));raise AssertionError('conflict admitted')
   except Refusal as ex:assert ex.status=='conflict'
   checks+=1
print(json.dumps(dict(status='passed',cases=checks,scope='before/after case, terminal manifest and READY publication, cancellation, held reader, same-ID recovery/replay/conflict; actual native solves')))
