"""Bounded every-integration-tick extrema; no physical recovery or interpolation."""
import math,copy
from ss4.contracts import require
VECTORS={'u':0,'v':0,'a':0,'constraint':0,'stress_pa':(1,2),'material_stress_pa':2,'strain':2,'moment':(1,2),'average_transverse_shear_pa':2,'joint_force':3}
ENERGY=('full_strain_energy_j','full_kinetic_energy_j','applied_work_j','support_work_j','full_dissipated_work_j','support_quadrature_defect_j','full_energy_balance_j','relative_residual')

def observations(state,inspection):
 for key in ENERGY:yield key,state[key],dict(kind='diagnostic',id=key,index=0)
 if inspection.get('spatial'):
  from .spatial_fields import observations as spatial_observations
  yield from spatial_observations(inspection);return
 for p in inspection['points']:
  where={k:p[k] for k in ('kind','id','panel_id','index','x_m','y_m')}
  for key,kind in VECTORS.items():
   if p['kind'] not in (kind if isinstance(kind,tuple) else (kind,)):continue
   if key=='joint_force' and not p['force_assessed']:continue
   for j,value in enumerate(p[key]):
    if p['kind']==0 and j>=p['components']:continue
    yield key+'_'+str(j),value,where
  if p['kind'] in (0,1):yield 'deflection_m',p['deflection_m'],where
  if p['stress_assessed']:yield 'utilization',p['utilization'],where
  if p['deflection_assessed']:yield 'deflection_utilization',p['deflection_utilization'],where

def extend(envelope,state,inspection):
 result=copy.deepcopy(envelope)
 for key,value,where in observations(state,inspection):
  require(type(value) in (int,float) and math.isfinite(value),'Nonfinite inspected field','corrupt_result');entry=dict(value=value,tick=state['tick'],time_s=state['time_s'],**where)
  if key not in result:result[key]=dict(minimum=entry,maximum=entry)
  else:
   if value<result[key]['minimum']['value']:result[key]['minimum']=entry
   if value>result[key]['maximum']['value']:result[key]['maximum']=entry
 return result

def check_fields(value):
 if isinstance(value,dict) and value.get('spatial'):
  from .spatial_fields import check
  return check(value)
 require(isinstance(value,dict) and value.get('schema')=='structural_sim_dynamic_fields_v1' and isinstance(value.get('points'),list) and len(value['points'])<=4096,'Invalid dynamic field schema/count','corrupt_result')
 for p in value['points']:
  require(type(p.get('kind')) is int and p['kind'] in range(4) and isinstance(p.get('id'),str) and 0<len(p['id'])<=95 and type(p.get('index')) is int and 0<=p['index']<=3,'Invalid dynamic field location','corrupt_result')
  require(isinstance(p.get('panel_id'),str) and len(p['panel_id'])<=47 and type(p.get('components')) is int and 0<=p['components']<=3 and (p['kind']!=0 or p['components'] in (2,3)),'Invalid dynamic field coordinate metadata','corrupt_result')
  for key in ('x_m','y_m','utilization','deflection_m','deflection_utilization'):require(type(p.get(key)) in (int,float) and math.isfinite(p[key]),'Invalid inspected scalar','corrupt_result')
  for key in VECTORS:
   n=2 if key=='average_transverse_shear_pa' else 3;require(isinstance(p.get(key),list) and len(p[key])==n and all(type(x) in (int,float) and math.isfinite(x) for x in p[key]),'Invalid inspected vector','corrupt_result')
  for key in ('stress_assessed','deflection_assessed','force_assessed'):require(type(p.get(key)) is bool,'Invalid assessment flag','corrupt_result')

def check_envelope(value,through,period):
 require(isinstance(value,dict) and 0<len(value)<=64,'Invalid bounded governing envelope','corrupt_result')
 for key,entry in value.items():
  require(isinstance(entry,dict) and set(entry)=={'minimum','maximum'},'Invalid extrema record','corrupt_result')
  for extremum in entry.values():
   tick=extremum.get('tick');require(type(tick) is int and 0<=tick<=through and extremum.get('time_s')==tick*period['numerator']/period['denominator'] and type(extremum.get('value')) in (int,float) and math.isfinite(extremum['value']),'Invalid governing value/time','corrupt_result')
  require(entry['minimum']['value']<=entry['maximum']['value'],'Reversed governing extrema','corrupt_result')
