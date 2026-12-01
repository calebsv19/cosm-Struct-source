"""Read-only spatial presentation adapter. Raw accepted fields remain authoritative.
No integration, solve, smoothing, extrapolation or source mutation occurs here.
"""
import math
from ss4.contracts import require,encode,digest,MAX_RESULT
from ss4.inspection import inspection_bundle
from ss4.study_inspection import study_inspection
from ss7.inspection import history
from .imports import read as read_import
from .overlay import read_overlay
from .geometry import add,scale,dot,cross

# key, label, SI units, signed scale; values absent when physically unassessed.
QUANTITIES=[('uz','World Uz','m',True),('ux','World Ux','m',True),('uy','World Uy','m',True),('rx','World Rx','rad',True),('ry','World Ry','rad',True),('rz','World Rz','rad',True)]
for face in ('top','bottom'):
 for i,c in enumerate(('xx','yy','xy')):QUANTITIES.append((face+'_'+c,face+' local '+c,'Pa',True))
for key,label,unit in [('nx','local Nx','N/m'),('ny','local Ny','N/m'),('nxy','local Nxy','N/m'),('mx','local Mx','N m/m'),('my','local My','N m/m'),('mxy','local Mxy','N m/m'),('qx','local Qx','N/m'),('qy','local Qy','N/m'),('tension','member tension bound','Pa'),('compression','member compression bound','Pa'),('shear','member shear bound','Pa'),('stress_utilization','assessed stress utilization','ratio'),('deflection_utilization','assessed deflection utilization','ratio')]:QUANTITIES.append((key,label,unit,key not in ('stress_utilization','deflection_utilization','tension','compression','shear')))
for i,key in enumerate(('fx','fy','fz','mx','my','mz')):QUANTITIES.append(('joint_'+key,'assessed joint local '+key,'N' if i<3 else 'N m',True))

def unit(v):
 n=math.sqrt(dot(v,v));require(n>1e-12,'Degenerate presentation basis');return scale(v,1/n)
def member_basis(a,b,hint):
 x=unit(add(b,scale(a,-1)));y=unit(add(hint,scale(x,-dot(x,hint))));return [x,y,cross(x,y)]
def values(row,keys,raw):
 for key,v in zip(keys,raw):row[key]=v

def frame(model,result,label,state=None,source=None):
 require(model['profile'] in ('frame_3d','shell_3d','assembly_3d'),'Spatial viewer requires spatial model','unsupported')
 require(result.get('schema') in ('structural_sim_spatial_static_v1','structural_sim_spatial_dynamic_fields_v1'),'Spatial accepted fields required','unsupported')
 nodes={n['id']:n['xyz_m'] for n in model['nodes']};points=[];lines=[];axes=[]
 inverse={(x['kind'],x['analysis_id']):x['source_object_ids'] for x in source.get('entities',[])} if source else {}
 def point(kind,id_,index,xyz,u,raw,fields,basis=None):
  points.append(dict(kind=kind,id=id_,index=index,xyz=xyz,u=u,raw=raw,fields=fields,basis=basis or [],source_ids=inverse.get((kind.rstrip('s'),id_),[])))
 for n in result['nodes']:
  fields={};values(fields,['ux','uy','uz','rx','ry','rz'],n['displacement']);point('nodes',n['id'],0,nodes[n['id']],n['displacement'][:3],n,fields)
 for member in model['members']:
  r=next(x for x in result['members'] if x['id']==member['id']);a,b=nodes[member['node_a']],nodes[member['node_b']];basis=member_basis(a,b,member['local_y_hint']);fields={}
  for key,field,assessed in [('tension','maximum_tension_pa','normal_stress_assessed'),('compression','maximum_compression_pa','normal_stress_assessed'),('shear','shear_stress_bound_pa','shear_stress_assessed'),('stress_utilization','stress_utilization','stress_limits_assessed'),('deflection_utilization','deflection_utilization','deflection_limit_assessed')]:
   if r[assessed]:fields[key]=r[field]
  for j in range(17):
   t=j/16;xyz=add(scale(a,1-t),scale(b,t));local=[sum(c*t**k for k,c in enumerate(coeff)) for coeff in r['displacement_coefficients']];u=[sum(local[k]*basis[k][c] for k in range(3)) for c in range(3)];point('members',r['id'],j,xyz,u,r,dict(fields),basis)
   if j:lines.append([len(points)-2,len(points)-1])
  axes.append(dict(xyz=scale(add(a,b),.5),basis=basis,id=member['id']))
 for panel in model['panels']:
  r=next(x for x in result['panels'] if x['id']==panel['id']);basis=r['axes_local_to_world'];axes.append(dict(xyz=r['origin_m'],basis=basis,id=panel['id']))
  for index,q in enumerate(r['points']):
   fields={}
   for face in ('top','bottom'):values(fields,[face+'_'+c for c in ('xx','yy','xy')],q[face+'_stress_pa'])
   values(fields,['nx','ny','nxy'],q['membrane_n_per_m']);values(fields,['mx','my','mxy'],q['moment_nm_per_m']);values(fields,['qx','qy'],q['shear_n_per_m'])
   if r['stress_limits_assessed']:fields['stress_utilization']=q['utilization']
   if r['deflection_limit_assessed']:fields['deflection_utilization']=r['deflection_utilization']
   world_u=[sum(q['displacement_m'][k]*basis[k][c] for k in range(3)) for c in range(3)];point('panels',r['id'],index,q['xyz_m'],world_u,q,fields,basis)
 for joint in model['connections']:
  r=next(x for x in result['connections'] if x['id']==joint['id']);xyz=add(nodes[joint['node_a']],joint['offset_a_m']);fields={}
  if r['force_assessed']:values(fields,['joint_'+key for key in ('fx','fy','fz','mx','my','mz')],r['force_on_a_local'])
  point('connections',r['id'],0,xyz,[0,0,0],r,fields)
 for support in model['supports']:
  point('supports',support['id'],0,nodes[support['node']],[0,0,0],support,{})
 for load in model['loads']:
  target=load['target'];xyz=nodes.get(target)
  if xyz is None:
   group=next((x for x in model['members']+model['panels'] if x['id']==target),None)
   if group:
    ids=group.get('nodes',[group.get('node_a'),group.get('node_b')]);xyz=[sum(nodes[id_][c] for id_ in ids)/len(ids) for c in range(3)]
  if xyz is not None:point('loads',load['id'],0,xyz,[0,0,0],load,{})
 require(len(points)<=4096,'Spatial presentation point bound','capacity')
 return dict(label=label,state=state,tick=state.get('tick') if state else None,time_s=state.get('time_s') if state else None,model=model,result=result,points=points,member_lines=lines,axes=axes)

def bundle(ws,rid,case_id=None,attempt=None,overlay=None):
 source=None;provenance={};frames=[]
 if overlay:
  view=read_overlay(ws,overlay);imported=read_import(ws,view['import_id']);source=imported['mapping'];model=imported['model'];result=dict(schema='structural_sim_spatial_static_v1' if view['case_time']['tick'] is None else 'structural_sim_spatial_dynamic_fields_v1',**{kind:[r['raw'] for r in view['records'] if r['kind']==kind[:-1]] for kind in ('nodes','members','panels','connections')});state=dict(tick=view['case_time']['tick'],time_s=view['case_time']['time_s']);frames=[frame(model,result,'Frozen source overlay '+overlay,state,source)];provenance=dict(overlay=view,import_receipt=imported['receipt'])
 elif attempt:
  h=history(ws,rid,attempt);frames=[frame(h['model'],f['inspection'],'tick '+str(f['state']['tick']),f['state']) for f in h['frames']];provenance=h.copy();provenance.pop('frames');
 else:
  bundles=[inspection_bundle(ws,rid,case_id)] if case_id else study_inspection(ws,rid)['bundles'];require(bundles,'No accepted spatial cases','result_unavailable')
  for b in bundles:
   require(b['case_status']=='ok','Spatial viewer requires accepted cases','result_unavailable');frames.append(frame(b['model'],b['case']['result'],b['case_id']));
  provenance=dict(request_id=rid,model_sha256=[b['model_sha256'] for b in bundles])
 quantities=[dict(key=k,label=l,units=u,signed=s) for k,l,u,s in QUANTITIES];ranges={}
 for q in quantities:
  available=[p['fields'][q['key']] for f in frames for p in f['points'] if q['key'] in p['fields']];ranges[q['key']]=dict(low=min(available) if available else None,high=max(available) if available else None,count=len(available))
 out=dict(schema='structural_sim_spatial_view_v1',frames=frames,quantities=quantities,ranges=ranges,provenance=provenance,source=source,physical_time_advance=False,interpolation='nearest retained sample only; no temporal interpolation; raw shell Gauss fields and member displacement polynomial',visibility='orthographic X-ray wireframe; depth-ranked anchors, no solid surface occlusion',whole_ss8_qualified=False)
 require(len(encode(out))<=MAX_RESULT,'Spatial viewer bundle exceeds32MiB','capacity');out['content_sha256']=digest(encode(out));return out
