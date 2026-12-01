"""Agent-first saved experiments; numerical admission and solve share native/UI C."""
import tempfile
from pathlib import Path
from .contracts import closed,require,identifier,encode,decode,digest
from .native import NativeSession
from .serviceability import attach,envelope,seal

def execute(app,command,args):
 ws=app.ws
 raw=encode(args['scene']) if command=='author_experiment' else ws.read(args['path'])
 scene=decode(raw);require(isinstance(scene,dict),'Experiment must be an object')
 if scene.get('schema')=='structural_sim_elastic_vibration_experiment_v1':
  from .elastic_vibration_experiments import execute as elastic_execute
  return elastic_execute(app,command,args,raw,scene)
 if command in ('solve_vibration_experiment','record_vibration_experiment'):require(scene.get('schema')=='structural_sim_vibration_experiment_v1','Use a vibration experiment')
 if scene.get('schema') in ('structural_sim_plastic_frame_experiment_v1','structural_sim_material_beam_experiment_v1'):
  from .plastic_frame_experiments import execute as frame_execute
  return frame_execute(app,command,args,raw,scene)
 if command in ('run_plastic_frame_experiment','run_material_beam_experiment'):require(False,'Use a plastic frame experiment')
 if scene.get('schema')=='structural_sim_softening_beam_experiment_v1':
  from .softening_beam_experiments import execute as beam_execute
  return beam_execute(app,command,args,raw,scene)
 if command=='run_softening_beam_experiment':require(False,'Use a controlled softening beam experiment')
 if scene.get('schema')=='structural_sim_softening_experiment_v1':
  from .softening_experiments import execute as softening_execute
  return softening_execute(app,command,args,raw,scene)
 if command=='run_softening_experiment':require(False,'Use a softening experiment')
 controls=scene.get('controls');require(isinstance(controls,dict),'Experiment controls required')
 with tempfile.TemporaryDirectory(prefix='.experiment-',dir=ws.root) as tmp,NativeSession(app.binary,tmp) as native:
  path=Path(tmp)/'scene.json';path.write_bytes(raw)
  def solve(force,position):return native.call('experiment_solve',dict(path=str(path),force_n=force,position=position))
  plastic=scene.get('schema')=='structural_sim_plastic_experiment_v1'
  if command=='run_plastic_experiment':require(plastic,'Use a plastic experiment')
  if scene.get('schema')=='structural_sim_vibration_experiment_v1':
   require(command in ('author_experiment','validate_experiment','solve_vibration_experiment','record_vibration_experiment'),'Use solve_vibration_experiment for physical-time response');result=native.call('vibration_experiment_run',dict(path=str(path)))
   if command=='record_vibration_experiment':
    identifier(args['request_id']);result.update(scene_sha256=digest(raw),request_id=args['request_id'],native=native.identity);ws.directory('vibration_runs');ws.ensure('vibration_runs/'+args['request_id']+'.json',encode(result));return result
   if command!='author_experiment':return dict(scene_sha256=digest(raw),**result)
  else:result=None
  surface=scene.get('schema')=='structural_sim_surface_experiment_v1'
  if command in ('surface_sweep_experiment','record_surface_sweep'):
   require(surface,'Use a surface experiment');from .surface_experiments import sweep
   return sweep(app,native,path,raw,args)
  if command=='solve_surface_experiment':
   require(surface,'Use a surface experiment');from .surface_experiments import solve as surface_solve
   return dict(scene_sha256=digest(raw),**surface_solve(native,path,args['force_n'],args['x'],args['y']))
  if command in ('sweep_experiment','record_experiment_sweep'):
   require(not surface,'Use surface_sweep_experiment for X/Y sampling');count=args['samples'];require(type(count) is int and 2<=count<=101,'Sweep needs2..101 samples');rows=[]
   for i in range(count):
    require(not app.cancelled(),'Sweep cancelled between equilibria','cancelled');v=solve(args['force_n'],i/(count-1));rows.append(attach(dict(position=v['position'],max_normal_stress_pa=v['max_normal_stress_pa'],max_nodal_displacement_m=v['max_nodal_displacement_m'],governing_member=v['governing_member'],limits_exceeded=v['limits_exceeded']),v))
   stress=max(rows,key=lambda x:x['max_normal_stress_pa']);deflection=max(rows,key=lambda x:x['max_nodal_displacement_m']);result=dict(schema='structural_sim_experiment_sweep_v1',scene_sha256=digest(raw),physical_time_advance=False,force_n=args['force_n'],samples=rows,peak_stress=stress,peak_nodal_displacement=deflection,scope='Discrete sampled envelope, not an exact continuous-path maximum')
   envelope(result,rows)
   if command=='record_experiment_sweep':
    identifier(args['request_id']);result.update(request_id=args['request_id'],native=native.identity);result=seal(result);ws.directory('experiment_sweeps');ws.ensure('experiment_sweeps/'+args['request_id']+'.json',encode(result))
   return result
  plastic=scene.get('schema')=='structural_sim_plastic_experiment_v1'
  if plastic:
   require(command in ('author_experiment','validate_experiment','run_plastic_experiment'),'Use run_plastic_experiment for ordered beam history')
   commands=args['commands'] if command=='run_plastic_experiment' else [controls]
   result=native.call('plastic_experiment_run',dict(path=str(path),commands=commands))
   if command!='author_experiment':return dict(scene_sha256=digest(raw),**result)
  if plastic or scene.get('schema')=='structural_sim_vibration_experiment_v1':pass
  elif surface:
   require(command!='solve_experiment','Use solve_surface_experiment');from .surface_experiments import solve as surface_solve
   result=surface_solve(native,path,controls.get('force_n'),controls.get('x'),controls.get('y'))
  else:result=solve(args['force_n'],args['position']) if command=='solve_experiment' else solve(controls.get('force_n'),controls.get('position'))
 if command=='author_experiment':
  identifier(args['request_id']);require(args['path'].startswith('experiments/'),'Author experiments under experiments/');ws.directory('experiments');ws.directory('experiment_requests');receipt=dict(schema='structural_sim_experiment_receipt_v1',request_id=args['request_id'],path=args['path'],scene_sha256=digest(raw));ws.ensure('experiment_requests/'+args['request_id']+'.json',encode(receipt));ws.ensure(args['path'],raw);return dict(**receipt,validation=result)
 return dict(scene_sha256=digest(raw),**result)
