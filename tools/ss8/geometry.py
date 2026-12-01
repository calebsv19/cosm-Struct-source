"""Strict baked-world primitive geometry. Producer frames are already evaluated.
Source: Layout_Object3D_ComputePlaneCorners/ComputeRectPrismCorners.
Stored transforms and organizational hierarchy must not be applied a second time.
"""
import math
from ss4.contracts import require,closed

def number(x):require(type(x) in (int,float) and math.isfinite(x),'Expected finite scalar');return float(x)
def vector(x):
 require(isinstance(x,list) and len(x)==3,'Expected three components');return [number(v) for v in x]
def xyz(x):closed(x,('x','y','z'));return vector([x[k] for k in ('x','y','z')])
def add(a,b):return [x+y for x,y in zip(a,b)]
def scale(a,x):return [v*x for v in a]
def dot(a,b):return sum(x*y for x,y in zip(a,b))
def cross(a,b):return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
def frame(p):
 closed(p,('origin','axis_u','axis_v','normal'));o=xyz(p['origin']);axes=[xyz(p[k]) for k in ('axis_u','axis_v','normal')]
 require(all(abs(dot(x,x)-1)<1e-6 for x in axes) and all(abs(dot(axes[i],axes[j]))<1e-6 for i in range(3) for j in range(i)) and dot(cross(axes[0],axes[1]),axes[2])>1-1e-6,'Primitive frame must be proper orthonormal; shear/reflection refused','unsupported')
 # Normalize float producer roundoff without accepting skew geometry.
 u=scale(axes[0],1/math.sqrt(dot(axes[0],axes[0])));v=add(axes[1],scale(u,-dot(u,axes[1])));v=scale(v,1/math.sqrt(dot(v,v)));return o,[u,v,cross(u,v)]

def primitive(obj,world_scale):
 require(obj.get('object_type') in ('plane_primitive','rect_prism_primitive'),'Selected physical object is not a supported primitive; mesh/cutout/bounds substitution refused','unsupported');p=obj.get('primitive');require(isinstance(p,dict) and p.get('kind')==obj['object_type'],'Missing/mismatched canonical primitive')
 closed(p,('kind','width','height','frame','lock_to_construction_plane','lock_to_bounds')+ (('depth',) if obj['object_type']=='rect_prism_primitive' else ()));require('opening' not in obj.get('extensions',{}).get('line_drawing',{}),'Cutout primitives require explicit mesh semantics and cannot become filled panels','unsupported');o,axes=frame(p['frame']);dims=[number(p['width']),number(p['height'])];
 if obj['object_type']=='rect_prism_primitive':dims.append(number(p['depth']))
 require(all(x>0 for x in dims),'Primitive dimensions must be positive');t=obj['transform'];closed(t,('position','rotation','scale'));pos=xyz(t['position']);xyz(t['rotation']);s=xyz(t['scale']);require(all(abs(x-1)<1e-12 for x in s),'Baked sCulpt primitives require unit remaining scale; nonuniform/ambiguous scaling refused','unsupported');require(math.dist(pos,o)<1e-6*max(1,*dims),'Primitive frame and stored origin disagree','unsupported')
 return scale(o,world_scale),axes,[x*world_scale for x in dims]

def scene_objects(scene):
 require(scene.get('schema_family')=='codework_scene' and scene.get('schema_variant')=='scene_runtime_v1' and scene.get('schema_version')==1,'Unsupported runtime scene schema')
 require(scene.get('unit_system')=='meters','Only producer meters/world_scale semantics admitted; unknown units refuse','unsupported');world=number(scene.get('world_scale'));require(world>0,'Invalid world scale');require(scene.get('space_mode_default')=='3d','Spatial import requires3d scene')
 objects=scene.get('objects');require(isinstance(objects,list) and len(objects)<=4096,'Scene object bound exceeded','capacity');lookup={}
 for obj in objects:
  id_=obj.get('object_id');require(isinstance(id_,str) and 0<len(id_)<=512 and id_ not in lookup,'Invalid/duplicate source object identity');lookup[id_]=obj
 parents={}
 for relation in scene.get('hierarchy',[]):
  closed(relation,('parent_object_id','child_object_id'));a,b=relation['parent_object_id'],relation['child_object_id'];require(a in lookup and b in lookup and b not in parents and a!=b,'Unknown/duplicate hierarchy relation');parents[b]=a
 for id_ in lookup:
  seen=set();node=id_
  while node in parents:
   require(node not in seen,'Cyclic hierarchy');seen.add(node);node=parents[node]
 return lookup,parents,world

def ancestors(id_,lookup,parents):
 result=[]
 while id_ in parents:
  id_=parents[id_];obj=lookup[id_];t=obj['transform'];pos=xyz(t['position']);rot=xyz(t['rotation']);s=xyz(t['scale']);require(max(map(abs,pos+rot))<1e-12 and all(abs(x-1)<1e-12 for x in s),'Nonidentity ancestor semantics are not admitted for baked-world sCulpt primitives','unsupported');result.append(id_)
 return result
