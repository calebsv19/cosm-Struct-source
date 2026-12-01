"""SS5.3 solver-free bundles, native snapshot ownership and rejection proof."""
import argparse,copy,json,shutil,subprocess,sys,tempfile
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode,digest,Refusal
from ss4.inspection import inspection_bundle,model_bundle
from ss4.storage import Workspace
from ss4.engine import run_study

def main():
 p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--gui',type=Path,required=True);a=p.parse_args();checks=0
 def check(v):
  nonlocal checks;assert v;checks+=1
 def refuses(fn):
  try:fn()
  except Refusal:check(True);return
  raise AssertionError('expected refusal')
 with tempfile.TemporaryDirectory(prefix='ss5-inspection-') as name:
  root=Path(name);(root/'models').mkdir();ws=Workspace(root)
  for kind,filename in [('frame','cantilever_nodal.json'),('membrane','membrane_two_panel.json'),('plate','plate_2d.json')]:
   raw=(ROOT/'examples'/filename).read_bytes();(root/'models'/filename).write_bytes(raw);spec=dict(schema='structural_sim_study_v1',request_id=kind,failure_policy='stop',cases=[dict(id='one',model_path='models/'+filename,model_sha256=digest(raw),load_factor=1)])
   run_study(ws,a.binary,encode(spec));before={str(p):p.read_bytes() for p in (root/'runs'/kind).rglob('*') if p.is_file()}
   with patch('ss4.native.NativeSession',side_effect=AssertionError('reader invoked solver')):b=inspection_bundle(ws,kind,'one');check(b['profile']==kind+'_2d');check(b['case']['status']=='ok');check(b['model_sha256']==b['case']['model_sha256']);check(b['model']==json.loads((root/'runs'/kind/'inputs/one.json').read_bytes()))
   check(before=={str(p):p.read_bytes() for p in (root/'runs'/kind).rglob('*') if p.is_file()})
   record=root/'runs'/kind/'cases/one.json';saved=record.read_bytes();record.write_bytes(saved+b' ');refuses(lambda:inspection_bundle(ws,kind,'one'));record.write_bytes(saved)
   readback=root/'snapshot.json';r=subprocess.run([str(a.gui),'--workspace',str(root),'--request-id',kind,'--case-id','one','--self-test','--readback',str(readback)],capture_output=True,timeout=20);check(r.returncode==0);check(json.loads(readback.read_bytes())==b)
   with patch('ss4.native.NativeSession.solve',side_effect=AssertionError('model inspection solved')):check(model_bundle(ws,'models/'+filename,a.binary)['case_status']=='model_only')
  free=json.loads((ROOT/'examples/plate_2d.json').read_bytes());free['supports']=[];free['region_supports']=[];(root/'models/free.json').write_bytes(encode(free));spec['request_id']='failed';spec['cases'][0].update(model_path='models/free.json',model_sha256=digest(encode(free)));run_study(ws,a.binary,encode(spec));check(inspection_bundle(ws,'failed','one')['case_status']=='failed')
  spec['request_id']='cancelled';run_study(ws,a.binary,encode(spec),lambda:True);refuses(lambda:inspection_bundle(ws,'cancelled','one'))
  # Empty prefixes are unavailable; existing partial accepted cases are inspectable.
  (root/'runs/plate/READY').unlink();check(inspection_bundle(ws,'plate','one')['run_status']=='interrupted')
 print(json.dumps(dict(checkpoint='SS5.3',assertions=checks)))
if __name__=='__main__':main()
