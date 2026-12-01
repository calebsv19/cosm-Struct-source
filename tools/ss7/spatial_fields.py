"""Read-only spatial history validation and extrema; no solver or coordinate conversion."""
import math
from ss4.contracts import require
SCHEMA='structural_sim_spatial_dynamic_fields_v1'
def finite(value):return type(value) in (int,float) and math.isfinite(value)
def vector(value,n):return isinstance(value,list) and len(value)==n and all(finite(x) for x in value)
def check(value):
 require(value.get('schema')==SCHEMA and value.get('spatial') is True,'Invalid spatial field schema','corrupt_result')
 for key,limit in [('nodes',81),('members',128),('panels',64),('connections',64)]:
  require(isinstance(value.get(key,[]),list) and len(value.get(key,[]))<=limit,'Invalid spatial field count','corrupt_result')
  for p in value.get(key,[]):require(isinstance(p.get('id'),str) and 0<len(p['id'])<48,'Invalid spatial field identity','corrupt_result')
 for p in value['nodes']:
  for key in ('displacement','applied','reaction'):require(vector(p.get(key),6),'Invalid six-component nodal field','corrupt_result')
 for p in value['members']:
  for key in ('local_displacement','end_forces'):require(vector(p.get(key),12),'Invalid spatial member vector','corrupt_result')
  for key in ('maximum_tension_pa','maximum_compression_pa','shear_stress_bound_pa','chord_deflection_bound_m','stress_utilization','deflection_utilization'):require(finite(p.get(key)),'Invalid spatial member scalar','corrupt_result')
  for key in ('stress_limits_assessed','deflection_limit_assessed'):require(type(p.get(key)) is bool,'Invalid spatial member assessment','corrupt_result')
 for p in value.get('panels',[]):
  require(isinstance(p.get('points'),list) and len(p['points'])==4 and type(p.get('stress_limits_assessed')) is bool and type(p.get('deflection_limit_assessed')) is bool,'Invalid raw shell samples/assessment','corrupt_result')
  require(vector(p.get('local_displacement'),24) and finite(p.get('deflection_utilization')) and finite(p.get('maximum_sampled_normal_displacement_m')),'Invalid shell displacement','corrupt_result')
  for point in p['points']:
   for key in ('xyz_m','displacement_m','membrane_strain','curvature_per_m','membrane_n_per_m','moment_nm_per_m','top_stress_pa','bottom_stress_pa','material_top_stress_pa','material_bottom_stress_pa'):require(vector(point.get(key),3),'Invalid raw shell field','corrupt_result')
   require(vector(point.get('material_average_shear_pa'),2) and finite(point.get('utilization')),'Invalid shell shear/limit','corrupt_result')
 for p in value['connections']:
  require(vector(p.get('relative_displacement'),6) and vector(p.get('force_on_a_local'),6) and finite(p.get('utilization')) and type(p.get('force_assessed')) is bool and type(p.get('limits_assessed')) is bool,'Invalid spatial connection field','corrupt_result')
def observations(value):
 check(value)
 def location(kind,p,index=0,xyz=None):return dict(kind=kind,id=p['id'],panel_id=p['id'] if kind=='spatial_panel' else '',index=index,xyz_m=xyz or [0,0,0])
 for p in value['nodes']:
  for name in ('displacement','reaction'):
   for j,x in enumerate(p[name]):yield 'spatial_'+name+'_'+str(j),x,location('spatial_node',p)
 for p in value['members']:
  for key in ('maximum_tension_pa','maximum_compression_pa','shear_stress_bound_pa','chord_deflection_bound_m'):yield key,p[key],location('spatial_member',p)
  if p['stress_limits_assessed']:yield 'spatial_stress_utilization',p['stress_utilization'],location('spatial_member',p)
  if p['deflection_limit_assessed']:yield 'spatial_deflection_utilization',p['deflection_utilization'],location('spatial_member',p)
 for p in value.get('panels',[]):
  for i,point in enumerate(p['points']):
   for key in ('material_top_stress_pa','material_bottom_stress_pa','moment_nm_per_m'):
    for j,x in enumerate(point[key]):yield key+'_'+str(j),x,location('spatial_panel',p,i,point['xyz_m'])
   if p['stress_limits_assessed']:yield 'spatial_stress_utilization',point['utilization'],location('spatial_panel',p,i,point['xyz_m'])
  yield 'sampled_normal_displacement_m',p['maximum_sampled_normal_displacement_m'],location('spatial_panel',p)
  if p['deflection_limit_assessed']:yield 'spatial_deflection_utilization',p['deflection_utilization'],location('spatial_panel',p)
 for p in value['connections']:
  if p['limits_assessed']:yield 'spatial_connection_utilization',p['utilization'],location('spatial_connection',p)
