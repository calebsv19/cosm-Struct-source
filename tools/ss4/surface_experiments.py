"""Finite-footprint surface solves/samples through the native scene adapter."""
from .serviceability import attach,envelope,seal
from .contracts import require,identifier,encode,digest

def solve(native,path,force,x,y):
 return native.call('surface_experiment_solve',dict(path=str(path),force_n=force,x=x,y=y))
def sweep(app,native,path,raw,args):
 points=args['points'];require(isinstance(points,list) and 1<=len(points)<=101,'Surface sweep needs1..101 X/Y points');rows=[]
 for point in points:
  require(isinstance(point,dict) and set(point)=={'x','y'},'Expected closed X/Y point');require(not app.cancelled(),'Surface sweep cancelled','cancelled');r=solve(native,path,args['force_n'],point['x'],point['y']);rows.append(attach({k:r[k] for k in ['x','y','max_normal_stress_pa','max_nodal_displacement_m','governing_cell','limits_exceeded']},r))
 result=dict(schema='structural_sim_surface_sweep_v1',scene_sha256=digest(raw),physical_time_advance=False,force_n=args['force_n'],samples=rows,peak_stress=max(rows,key=lambda v:v['max_normal_stress_pa']),peak_nodal_displacement=max(rows,key=lambda v:v['max_nodal_displacement_m']),scope='Sampled finite-footprint surface equilibria, not an exact surface maximum')
 envelope(result,rows)
 if 'request_id' in args:

  identifier(args['request_id']);result.update(request_id=args['request_id'],native=native.identity);result=seal(result);app.ws.directory('experiment_sweeps');app.ws.ensure('experiment_sweeps/'+args['request_id']+'.json',encode(result))
 return result
