"""Strain-controlled material history; numerical admission stays in native/core."""
from pathlib import Path
import tempfile
from .contracts import require,identifier,digest,encode
from .native import NativeSession

def execute(app,command,args,raw,scene):
 require(command in ('author_experiment','validate_experiment','run_softening_beam_experiment'),'Use run_softening_beam_experiment for material softening')
 require(not app.cancelled(),'Softening run cancelled','cancelled')
 controls=scene.get('controls');require(isinstance(controls,dict),'Virgin controls required')
 strains=args['history'] if command=='run_softening_beam_experiment' else [controls.get('sag_m')]
 with tempfile.TemporaryDirectory(prefix='.softening-',dir=app.ws.root) as tmp,NativeSession(app.binary,tmp) as native:
  path=Path(tmp)/'coupon.json';path.write_bytes(raw);result=native.call('softening_beam_experiment_run',dict(path=str(path),history=strains))
 if command=='author_experiment':
  identifier(args['request_id']);require(args['path'].startswith('experiments/'),'Author experiments under experiments/');receipt=dict(schema='structural_sim_experiment_receipt_v1',request_id=args['request_id'],path=args['path'],scene_sha256=digest(raw));app.ws.directory('experiments');app.ws.directory('experiment_requests');app.ws.ensure('experiment_requests/'+args['request_id']+'.json',encode(receipt));app.ws.ensure(args['path'],raw);return dict(**receipt,validation=result)
 return dict(scene_sha256=digest(raw),**result)
