"""Bounded frame authoring/replay; all numerical meaning stays in native/core."""
from pathlib import Path
import tempfile,math
from .contracts import require,identifier,digest,encode
from .native import NativeSession

def execute(app,command,args,raw,scene):
 require(command in ('author_experiment','validate_experiment','run_plastic_frame_experiment','run_material_beam_experiment'),'Use run_plastic_frame_experiment for connected plastic history')
 controls=scene.get('controls');require(isinstance(controls,dict),'Frame controls required')
 comparison=scene.get('schema')=='structural_sim_material_beam_experiment_v1'
 if command=='run_material_beam_experiment':require(comparison,'Use a material beam experiment')
 if comparison:
  force,maximum=controls.get('force_n'),controls.get('maximum_force_n');require(type(force) in (int,float) and type(maximum) in (int,float) and math.isfinite(force) and math.isfinite(maximum) and maximum>0 and 0<=force<=maximum,'Invalid material beam force controls')
 factors=args['factors'] if command in ('run_plastic_frame_experiment','run_material_beam_experiment') else [force/maximum if comparison else controls.get('load_factor')]
 require(not app.cancelled(),'Frame run cancelled','cancelled')
 with tempfile.TemporaryDirectory(prefix='.plastic-frame-',dir=app.ws.root) as tmp,NativeSession(app.binary,tmp) as native:
  path=Path(tmp)/'frame.json';path.write_bytes(raw);result=native.call('plastic_frame_experiment_run',dict(path=str(path),factors=factors))
 if command=='author_experiment':
  identifier(args['request_id']);require(args['path'].startswith('experiments/'),'Author experiments under experiments/');receipt=dict(schema='structural_sim_experiment_receipt_v1',request_id=args['request_id'],path=args['path'],scene_sha256=digest(raw));app.ws.directory('experiments');app.ws.directory('experiment_requests');app.ws.ensure('experiment_requests/'+args['request_id']+'.json',encode(receipt));app.ws.ensure(args['path'],raw);return dict(**receipt,validation=result)
 return dict(scene_sha256=digest(raw),**result)
