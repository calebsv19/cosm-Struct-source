"""Shared workbench CLI/MCP/worker command surface."""
import tempfile
import os
from pathlib import Path
from .contracts import closed,require,identifier,decode,encode,digest,KINDS,Refusal
from .storage import Workspace
from .native import NativeSession,identity
from .engine import run_study,validate_study,cancel_run,recover_lock,host_identity
from .results import read_run,read_case
from .study_inspection import study_inspection
from .inspection import inspection_bundle,model_bundle
from .field_regions import field_region

COMMANDS={
 'author_cyclic_frame':('path','scene','request_id'),
 'validate_cyclic_frame':('path',),
 'run_cyclic_frame':('path','request_id','slack_native','gravity_native'),
 'read_cyclic_frame':('request_id',),
 'read_cyclic_frame_sample':('request_id','sample_index'),
 'compare_cyclic_frames':('coarse_request_id','fine_request_id'),
 'read_elastic_vibration':('request_id',),
 'run_softening_beam_experiment':('path','history'),
 'run_softening_experiment':('path','strains'),
 'run_material_beam_experiment':('path','factors'),
 'run_plastic_frame_experiment':('path','factors'),
 'run_plastic_experiment':('path','commands'),
 'read_experiment_sweep':('request_id',),
 'author_thermal_plastic_history':('path','mapping'),'preview_thermal_plastic_history':('path',),'run_thermal_plastic_history':('path',),'read_thermal_plastic_history':('request_id',),
 'solve_vibration_experiment':('path',),'record_vibration_experiment':('path','request_id'),
 'solve_surface_experiment':('path','force_n','x','y'),'surface_sweep_experiment':('path','force_n','points'),'record_surface_sweep':('path','force_n','points','request_id'),
 'record_experiment_sweep':('path','force_n','samples','request_id'),
 'author_experiment':('path','scene','request_id'), 'validate_experiment':('path',), 'solve_experiment':('path','force_n','position'), 'sweep_experiment':('path','force_n','samples'),
 'read_thermal_assembly_inspection':('request_id','case_index'),
 'read_thermal_comparison':('request_id','comparison_id'),'read_thermal_session':('session_id',),'thermal_view_command':('session_id','request_id','expected_revision','content_sha256','command'),
 'read_thermal_view':('request_id',),'read_thermal_inspection':('request_id','sample'),
 'preview_thermal_history':('path',),'run_thermal_history':('path',),'read_thermal_history':('request_id',),
 'read_spatial_study':('request_id',),'read_spatial_history':('request_id','attempt_id'),'read_spatial_overlay':('request_id',),
 'preview_scene':('path',),'import_scene':('path','request_id'),'read_scene_import':('request_id',),'map_scene_result':('path',),'read_scene_overlay':('request_id',),'check_scene_overlay':('request_id','path'),
 'read_dynamic_history':('request_id','attempt_id'),'read_dynamic_inspection':('request_id','attempt_id','tick'),'read_dynamic_region':('request_id','attempt_id','tick','panel_id','quantity','component','bounds'),
 'validate_dynamic':('path',),'run_dynamic':('path',),'read_dynamic':('request_id','attempt_id'),'read_dynamic_segment':('request_id','attempt_id','segment_index'),'cancel_dynamic':('request_id','attempt_id'),'recover_dynamic_lock':('request_id',),'resume_dynamic':('request_id','source_attempt','checkpoint_sha256','attempt_id'),
 'read_field_region':('request_id','case_id','panel_id','quantity','component','bounds'),
 'read_study_inspection':('request_id',), 'inspect_model_bundle':('path',), 'read_inspection':('request_id','case_id'), 'capabilities':(), 'author_model':('path','model','request_id'), 'inspect_entities':('path',),
 'inspect_model':('path',), 'validate_model':('path',), 'solve_model':('path',), 'mesh_inspect':('path',),
 'validate_study':('path',), 'run_study':('path',), 'read_run':('request_id',),
 'read_case':('request_id','case_id'), 'compare_cases':('request_id',),
 'cancel_run':('request_id',), 'recover_run_lock':('request_id',), 'inspect_diagnostic':('request_id','case_id')
}
class Workbench:
 def __init__(self,root,binary,thermal_binary=None):
  self.ws=Workspace(root);self.binary=Path(binary).resolve();self.thermal_binary=thermal_binary;self.cancelled=lambda:False
  expected=os.environ.get('STRUCTURAL_WORKBENCH_SOURCE_SHA256')
  require(expected is None or expected==host_identity(),'Workbench source differs from built launcher','identity_mismatch')
 def execute(self,command,args):
  require(command in COMMANDS,'Unknown workbench command','unsupported');closed(args,COMMANDS[command])
  if command in ('author_cyclic_frame','validate_cyclic_frame','run_cyclic_frame','read_cyclic_frame','read_cyclic_frame_sample','compare_cyclic_frames'):
   from cyclic_frame.lifecycle import execute
   return execute(self,command,args)
  if command=='read_elastic_vibration':
   from .elastic_vibration_experiments import read
   return read(self.ws,args['request_id'])
  if command in ('run_softening_beam_experiment','run_softening_experiment','run_material_beam_experiment','run_plastic_frame_experiment','run_plastic_experiment','solve_vibration_experiment','record_vibration_experiment','author_experiment','validate_experiment','solve_experiment','sweep_experiment','record_experiment_sweep','solve_surface_experiment','surface_sweep_experiment','record_surface_sweep'):
   from .experiments import execute
   return execute(self,command,args)
  if command in ('author_thermal_plastic_history','preview_thermal_plastic_history','run_thermal_plastic_history','read_thermal_plastic_history'):
   from ss9 import plastic_history as plastic
   if command=='author_thermal_plastic_history':return plastic.author(self.ws,self.thermal_binary,args['path'],args['mapping'])
   if command=='read_thermal_plastic_history':return plastic.read(self.ws,args['request_id'])
   if command=='preview_thermal_plastic_history':return plastic.preview(self.ws,self.thermal_binary,args['path'])
   return plastic.run(self.ws,self.binary,self.thermal_binary,args['path'],self.cancelled)
  if command=='read_experiment_sweep':
   from .serviceability import read
   return read(self.ws,args['request_id'])
  if command=='read_thermal_assembly_inspection':
   from ss9.assembly_inspection import inspect
   return inspect(self.ws,args['request_id'],args['case_index'])
  if command=='read_thermal_comparison':
   from ss9.inspection import bundle
   return bundle(self.ws,args['request_id'],args['comparison_id'])
  if command in ('read_thermal_session','thermal_view_command'):
   from ss9.session import read,command as control
   return read(self.ws,**args) if command=='read_thermal_session' else control(self.ws,**args)
  if command in ('read_thermal_view','read_thermal_inspection'):
   from ss9.inspection import bundle,inspect
   return bundle(self.ws,args['request_id']) if command=='read_thermal_view' else inspect(self.ws,args['request_id'],args['sample'])
  if command in ('preview_thermal_history','run_thermal_history','read_thermal_history'):
   from ss9 import history
   if command=='read_thermal_history':return history.read(self.ws,args['request_id'])
   if command=='preview_thermal_history':return history.preview(self.ws,self.binary,self.thermal_binary,args['path'])
   return history.run(self.ws,self.binary,self.thermal_binary,args['path'],self.cancelled)
  if command in ('read_spatial_study','read_spatial_history','read_spatial_overlay'):
   from ss8.viewer import bundle
   return bundle(self.ws,args['request_id'],attempt=args.get('attempt_id'),overlay=args['request_id'] if command=='read_spatial_overlay' else None)
  if command in ('preview_scene','import_scene','read_scene_import','map_scene_result','read_scene_overlay','check_scene_overlay'):
   from ss8 import imports,overlay
   if command=='preview_scene':return imports.preview(self.ws,self.binary,args['path'])
   if command=='import_scene':return imports.publish(self.ws,self.binary,args['path'],args['request_id'])
   if command=='read_scene_import':return imports.read(self.ws,args['request_id'])
   if command=='map_scene_result':return overlay.map_result(self.ws,args['path'])
   if command=='read_scene_overlay':return overlay.read_overlay(self.ws,args['request_id'])
   return overlay.check_current(self.ws,self.binary,args['request_id'],args['path'])
  if command in ('read_dynamic_history','read_dynamic_inspection','read_dynamic_region'):
   from ss7.inspection import history,inspect,region
   if command=='read_dynamic_history':return history(self.ws,args['request_id'],args['attempt_id'])
   if command=='read_dynamic_inspection':return inspect(self.ws,args['request_id'],args['attempt_id'],args['tick'])
   return region(self.ws,args['request_id'],args['attempt_id'],args['tick'],args['panel_id'],args['quantity'],args['component'],args['bounds'])
  if command in ('validate_dynamic','run_dynamic','read_dynamic','read_dynamic_segment','cancel_dynamic','recover_dynamic_lock','resume_dynamic'):
   from ss7 import engine as dynamic
   from ss7.reader import read_attempt,read_segment
   if command=='validate_dynamic':return dynamic.validate(self.ws,self.binary,self.ws.read(args['path']))
   if command=='run_dynamic':return dynamic.run(self.ws,self.binary,self.ws.read(args['path']),self.cancelled)
   if command=='read_dynamic':return read_attempt(self.ws,args['request_id'],args['attempt_id'])
   if command=='read_dynamic_segment':return read_segment(self.ws,args['request_id'],args['attempt_id'],args['segment_index'])
   if command=='cancel_dynamic':return dynamic.cancel(self.ws,args['request_id'],args['attempt_id'])
   if command=='recover_dynamic_lock':return dynamic.recover(self.ws,args['request_id'])
   return dynamic.resume(self.ws,self.binary,args['request_id'],args['source_attempt'],args['checkpoint_sha256'],args['attempt_id'],self.cancelled)
  if command=='capabilities':
   return dict(schema='structural_sim_workbench_capabilities_v1',phase='SS4.9',final_qualification=True,commands=list(COMMANDS),native=identity(self.binary),host_sha256=host_identity(),case_limit=64,parameter_edit_limit=64,study_output_limit_bytes=128*1024*1024,cancellation='between static cases; dynamic accepted ticks',physical_time_advance=True,static_studies_advance_time=False,worker='local sequential executable; no remote service',dynamic_runs=True,spatial_dynamics=True,scene_mapping=True,thermal_history_mapping=True,thermal_history_samples=64,scene_mapping_adapter='sculpt_structural_baked_world_v1',spatial_qualification=False,dynamic_ss7_qualified=False,dynamic_worker_steps=16384,dynamic_cancellation='accepted tick; one native solve may finish',core_sim_version='0.8.1')
  if command in ('inspect_model','validate_model','solve_model','mesh_inspect','inspect_entities','author_model'):
   data=encode(args['model']) if command=='author_model' else self.ws.read(args['path']);model=decode(data)
   with tempfile.TemporaryDirectory(prefix='.model-',dir=self.ws.root) as name,NativeSession(self.binary,name) as session:
    file=Path(name)/'model.json';file.write_bytes(data)
    if command=='solve_model':return session.solve(file)
    mapped={'inspect_model':'inspect','validate_model':'validate','mesh_inspect':'mesh_inspect'}.get(command,'validate')
    if model.get('profile') in ('frame_3d','shell_3d','assembly_3d'):
     require(command!='mesh_inspect','Spatial meshes are explicit authored cells; inspect entities/bases','unsupported');mapped='spatial_inspect' if command=='inspect_model' else 'spatial_validate'
    inspected=session.call(mapped,dict(path=str(file)))
   if command=='inspect_entities':return dict(schema='structural_sim_entities_v1',model_sha256=digest(data),profile=model['profile'],entities={kind:[dict(id=v['id'],descriptor=v) for v in model.get(kind,[])] for kind in KINDS},scope='authored entities; numerical result locations are read separately')
   if command=='author_model':
    identifier(args['request_id']);self.ws.directory('models');require(args['path'].startswith('models/'),'Authored models belong under models/')
    # Request identity is bound to path and exact canonical bytes; replay never overwrites.
    self.ws.directory('author_requests');receipt=dict(request_id=args['request_id'],path=args['path'],model_sha256=digest(data));receipt_path='author_requests/'+args['request_id']+'.json'
    self.ws.ensure(receipt_path,encode(receipt));self.ws.ensure(args['path'],data);return dict(schema='structural_sim_author_receipt_v1',**receipt,validation=inspected)
   return inspected
  if command=='validate_study':return validate_study(self.ws,self.binary,self.ws.read(args['path']))
  if command=='run_study':return run_study(self.ws,self.binary,self.ws.read(args['path']),self.cancelled)
  if command=='inspect_model_bundle':return model_bundle(self.ws,args['path'],self.binary)
  if command=='read_inspection':return inspection_bundle(self.ws,args['request_id'],args['case_id'])
  if command=='read_study_inspection':return study_inspection(self.ws,args['request_id'])
  if command=='read_field_region':return field_region(self.ws,**args)
  if command=='read_run':return read_run(self.ws,args['request_id'])
  if command=='cancel_run':return cancel_run(self.ws,args['request_id'])
  if command=='recover_run_lock':return recover_lock(self.ws,args['request_id'])
  if command in ('read_case','inspect_diagnostic'):
   record,_,_=read_case(self.ws,args['request_id'],args['case_id'])
   if command=='inspect_diagnostic':return dict(request_id=args['request_id'],case_id=args['case_id'],status=record['status'],diagnostic=record.get('diagnostic'),metrics=record.get('result',{}).get('diagnostics', {k:v for k,v in record.get('result',{}).items() if k in ('strain_energy_j','external_work_j','attachment_energy_j','limits_exceeded','relative_residual','minimum_scaled_pivot','force_balance_n','moment_balance_nm','scratch_bytes','free_coordinates','geometric_rank','redundant_constraints')}),summary=record.get('summary'))
   return record
  run=read_run(self.ws,args['request_id']);cases=[v for v in run['completed_cases'] if v['status']=='ok'];require(cases,'No accepted cases to compare','result_unavailable');profiles={v['summary']['profile'] for v in cases};require(len(profiles)==1,'Comparison requires one numerical profile','unsupported');base=cases[0]['summary'];out=[]
  for case in cases:
   summary=case['summary'];out.append(dict(id=case['id'],summary=summary,displacement_ratio=summary['max_displacement_m']/base['max_displacement_m'] if base['max_displacement_m'] else None,energy_ratio=summary['strain_energy_j']/base['strain_energy_j'] if base['strain_energy_j'] else None))
  return dict(schema='structural_sim_comparison_v1',request_id=args['request_id'],baseline_case=cases[0]['id'],cases=out,scope='scalar authored governing quantities; no arbitrary mesh convergence claim')
