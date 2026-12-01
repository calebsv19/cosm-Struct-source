"""Validate serialized accepted-state accounts; never recompute mechanics."""
import math,sys
from .contracts import require

def validate_account(payload):
 account=payload.get('energy_account',{})
 expected={'schema':'structural_sim_dynamic_energy_account_v1','reference':'accepted_initial_internal_work','balance':'internal_work_j-initial_internal_work_j+kinetic_j+damping_work_j-external_work_j','external_work':'trapezoidal total endpoint loads including held load','scope':'Accepted states only; material internal work differs from instantaneous elastic storage; residual is not dissipation'}
 require(account==expected,'Unsupported dynamic energy-account meaning','corrupt_result')
 fields=('internal_work_j','initial_internal_work_j','kinetic_j','damping_work_j','external_work_j','energy_balance_j')
 initial_state=payload.get('held_equilibrium');samples=payload.get('samples');dt=payload.get('dt_s');completed=payload.get('completed_ticks')
 require(isinstance(initial_state,dict) and isinstance(samples,list) and bool(samples),'Missing dynamic accepted states','corrupt_result')
 require(type(dt) in (int,float) and math.isfinite(dt) and dt>0 and type(completed) in (int,float) and math.isfinite(completed) and completed>=0 and completed==int(completed),'Invalid dynamic clock','corrupt_result')
 initial=initial_state.get('initial_internal_work_j');previous=-1
 for index,row in enumerate([initial_state,*samples]):
  require(isinstance(row,dict),'Invalid dynamic state','corrupt_result')
  tick=row.get('tick');time=row.get('time_s')
  require(type(tick) in (int,float) and math.isfinite(tick) and tick>=0 and tick==int(tick) and type(time) in (int,float) and math.isfinite(time) and abs(time-tick*dt)<=64*sys.float_info.epsilon*max(abs(time),abs(tick*dt),sys.float_info.min),'Dynamic tick/time differs','corrupt_result')
  require((index<=1 and tick==0) or (index>1 and tick>previous),'Dynamic energy tick order differs','corrupt_result')
  values=[row.get(k) for k in fields]
  require(all(type(x) in (int,float) and math.isfinite(x) for x in values),'Missing/nonfinite dynamic energy term','corrupt_result')
  current,reference,kinetic,damping,external,balance=values
  require(reference==initial,'Dynamic energy reference changed','corrupt_result')
  recomputed=current-reference+kinetic+damping-external
  tolerance=64*sys.float_info.epsilon*max(sum(abs(x) for x in values),sys.float_info.min)
  require(abs(balance-recomputed)<=tolerance,'Dynamic energy-account reconstruction differs','corrupt_result')
  previous=tick
 require(payload['samples'][-1]['tick']==payload['completed_ticks'] and payload['summary'].get('energy_account_accepted_states')==payload['completed_ticks']+1,'Dynamic accepted-prefix count differs','corrupt_result')
