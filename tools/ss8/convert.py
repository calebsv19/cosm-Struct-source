"""Deterministic explicit selected-object authoring of a native spatial model."""
from ss4.contracts import closed,require,encode,digest,identifier
from .geometry import number,vector,primitive,scene_objects,ancestors,add,scale
VERSION='sculpt_structural_baked_world_v1'

def convert(scene,selection,source):
 closed(selection,('schema','package_path','expected_bundle_sha256','geometry_convention','gravity_m_s2','materials','objects','supports','loads','connections'))
 require(selection['schema']=='structural_sim_scene_selection_v1' and selection['geometry_convention']==VERSION,'Unsupported selection/convention','unsupported')
 lookup,parents,world=scene_objects(scene);assignments=selection['objects'];require(isinstance(assignments,list) and 1<=len(assignments)<=64,'Selection count exceeds64','capacity');selected={};aliases={};used={};entries=[];references=[];metadata=[]
 def alias(kind,key):
  full=kind+':'+key;value=kind+'_'+digest(full.encode())[:24];require(value not in used or used[value]==full,'Generated alias collision','conflict');used[value]=full;aliases[value]=dict(kind=kind,source_key=key);return value
 model=dict(schema='structural_sim_spatial_model_v1',profile='frame_3d',coordinate_system='right_handed_z_up_meters',length_unit='m',gravity_m_s2=vector(selection['gravity_m_s2']),nodes=[],materials=selection['materials'],sections=[],members=[],panels=[],supports=[],loads=[],connections=[])
 require(isinstance(model['materials'],list) and len(model['materials'])<=16,'Material bound exceeded','capacity')
 def record(kind,id_,objects,**extra):entries.append(dict(kind=kind,analysis_id=id_,source_object_ids=objects,**extra))
 for assignment in assignments:
  require(isinstance(assignment,dict),'Invalid assignment');id_=assignment.get('object_id');require(isinstance(id_,str) and id_ in lookup and id_ not in selected,'Unknown/duplicate selected object');selected[id_]=assignment
 for id_,a in sorted(selected.items()):
  role=a.get('role');obj=lookup[id_]
  if role=='reference':closed(a,('object_id','role'));references.append(id_);continue
  require(role in ('beam','panel'),'Unknown physical role');common=('object_id','role','material','deflection_limit_m')
  closed(a,common+('torsion_j_m4',) if role=='beam' else common+('thickness_m','divisions','material_angle_rad'),('shear_area_y_m2','shear_area_z_m2','torsion_modulus_m3') if role=='beam' else ())
  lineage=ancestors(id_,lookup,parents);origin,axes,dimensions=primitive(obj,world);material=a['material'];require(isinstance(material,str),'Explicit physical material ID required');limit=number(a['deflection_limit_m']);require(limit>=0,'Invalid deflection limit');local={}
  def node(token,point):
   nid=alias('node',id_+':'+token);model['nodes'].append(dict(id=nid,xyz_m=point));local[token]=nid;record('node',nid,[id_],xyz_m=point,source_node=token);return nid
  metadata.append(dict(source_object_id=id_,geometry_ref=obj.get('geometry_ref'),role=role,ancestors=lineage,origin_m=origin,axes_local_to_world=axes,dimensions_m=dimensions,material=material))
  if role=='beam':
   require(len(dimensions)==3,'Beam visual envelope must be a rectangular prism','unsupported');L,h,t=dimensions;aa=node('a',add(origin,scale(axes[0],-L/2)));bb=node('b',add(origin,scale(axes[0],L/2)));sid=alias('section',id_);mid=alias('member',id_);section=dict(id=sid,area_m2=h*t,iy_m4=h*t**3/12,iz_m4=t*h**3/12,torsion_j_m4=number(a['torsion_j_m4']),extreme_y_m=h/2,extreme_z_m=t/2)
   for key in ('shear_area_y_m2','shear_area_z_m2','torsion_modulus_m3'):
    if key in a:section[key]=number(a[key])
   model['sections'].append(section);model['members'].append(dict(id=mid,node_a=aa,node_b=bb,material=material,section=sid,local_y_hint=axes[1],deflection_limit_m=limit));record('member',mid,[id_],endpoints_m=[model['nodes'][-2]['xyz_m'],model['nodes'][-1]['xyz_m']],basis=axes);a=dict(a,node_ids=local,member_id=mid)
  else:
   thickness=number(a['thickness_m']);require(thickness>0,'Panel thickness must be explicit positive meters')
   if len(dimensions)==3:require(abs(thickness-dimensions[2])<=1e-6*max(thickness,dimensions[2]),'Assigned thickness disagrees with prism envelope','invalid_model')
   divisions=a['divisions'];require(isinstance(divisions,list) and len(divisions)==2 and all(type(x) is int and 1<=x<=8 for x in divisions),'Panel divisions must be1..8');nx,ny=divisions;W,H=dimensions[:2];angle=number(a['material_angle_rad']);cells=[]
   for j in range(ny+1):
    for i in range(nx+1):node(f'{i}:{j}',add(origin,add(scale(axes[0],W*(i/nx-.5)),scale(axes[1],H*(j/ny-.5)))))
   for j in range(ny):
    for i in range(nx):
     pid=alias('panel',id_+f':{i}:{j}');ids=[local[f'{i}:{j}'],local[f'{i+1}:{j}'],local[f'{i+1}:{j+1}'],local[f'{i}:{j+1}']];model['panels'].append(dict(id=pid,nodes=ids,material=material,thickness_m=thickness,material_angle_rad=angle,deflection_limit_m=limit));record('panel',pid,[id_],source_cell=[i,j],source_uv_bounds=[i/nx,j/ny,(i+1)/nx,(j+1)/ny],basis=axes,normal=axes[2]);cells.append(pid)
   a=dict(a,node_ids=local,panel_ids=cells)
  selected[id_]=a
 def target(v):
  closed(v,('object_id','node'));o=selected.get(v['object_id']);require(o and 'node_ids' in o and v['node'] in o['node_ids'],'Target references excluded/missing physical object/node');return o['node_ids'][v['node']]
 for support in selection['supports']:
  closed(support,('id','target','dof_mask'));identifier(support['id']);sid=alias('support',support['id']);model['supports'].append(dict(id=sid,node=target(support['target']),dof_mask=support['dof_mask']));record('support',sid,[support['target']['object_id']])
 for load in selection['loads']:
  closed(load,('id','object_id','kind','local','values'),('node',));identifier(load['id']);a=selected.get(load['object_id']);require(a and 'node_ids' in a,'Load references unselected/reference object');kind=load['kind'];require(type(kind) is int and kind in (0,1,2),'Only explicit nodal/member/area loads are admitted');require(type(load['local']) is bool,'Load basis must be explicit boolean');values=load['values'];require(isinstance(values,list) and len(values)==6,'Six load components required');values=[number(x) for x in values]
  targets=[target(dict(object_id=load['object_id'],node=load.get('node')))] if kind==0 else [a['member_id']] if kind==1 and 'member_id' in a else a.get('panel_ids',[]) if kind==2 else [];require(targets,'Load kind does not match selected role');require(kind==0 or 'node' not in load,'Distributed load must not name a node')
  for index,t in enumerate(targets):
   lid=alias('load',load['id']+':'+str(index));model['loads'].append(dict(id=lid,target=t,kind=kind,local=int(load['local']),values=values));record('load',lid,[load['object_id']])
 for joint in selection['connections']:
  closed(joint,('id','a','b','kind','dof_mask','axis_x','local_y_hint','offset_a_m','offset_b_m','stiffness'),('force_limits',));identifier(joint['id']);cid=alias('joint',joint['id']);item={k:v for k,v in joint.items() if k not in ('a','b')};item.update(id=cid,node_a=target(joint['a']),node_b=target(joint['b']));model['connections'].append(item);record('connection',cid,sorted({joint['a']['object_id'],joint['b']['object_id']}))
 require(model['members'] or model['panels'],'No selected physical geometry');model['profile']='assembly_3d' if model['members'] and model['panels'] else 'frame_3d' if model['members'] else 'shell_3d'
 require(len(model['nodes'])<=81 and len(model['panels'])<=64 and len(model['members'])<=128 and len(model['loads'])<=128 and len(model['supports'])<=81 and len(model['connections'])<=64,'Derived spatial model exceeds native bounds','capacity')
 mapping=dict(schema='structural_sim_scene_analysis_map_v1',adapter=VERSION,source=source,model_sha256=digest(encode(model)),objects=metadata,references=references,excluded_object_ids=sorted(set(lookup)-set(selected)),aliases=aliases,entities=sorted(entries,key=lambda x:(x['kind'],x['analysis_id'])),units='m,rad,N,N m,Pa; raw shell N/m and N m/m; SI section properties',coordinate_system='right_handed_z_up_meters',geometry_policy='baked world frames; no transform reapplication, hierarchy inheritance or auto welding')
 return model,mapping
