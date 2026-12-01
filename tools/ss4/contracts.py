"""Bounded closed schemas and exact-byte identities. No numerical solver here."""
import hashlib
import json
import math
import re

MAX_INPUT = 1024 * 1024
MAX_RESULT = 32 * 1024 * 1024
ID = re.compile(r'^[A-Za-z0-9_-]{1,47}$')
HASH = re.compile(r'^[0-9a-f]{64}$')
KINDS = ('nodes','materials','sections','members','panels','supports','connections','loads','regions','region_supports','attachments')
FIELDS = {
 'nodes': {'x_m','y_m'}, 'materials': {'youngs_modulus_pa','poisson_ratio','density_kg_m3','allowable_tension_pa','allowable_compression_pa','allowable_shear_pa','orthotropic.ex_pa','orthotropic.ey_pa','orthotropic.gxy_pa','orthotropic.nu_xy','orthotropic.gxz_pa','orthotropic.gyz_pa'},
 'sections': {'width_m','height_m'}, 'members': {'deflection_limit_m'},
 'panels': {'thickness_m','divisions_x','divisions_y','material_angle_rad','displacement_limit_m'}
}
class Refusal(Exception):
 def __init__(self,status,message,entity_id=''):
  self.status=status;self.message=message;self.entity_id=entity_id
  super().__init__(message)
 def json(self): return dict(status=self.status,message=self.message,entity_id=self.entity_id)

def require(test,message,status='invalid_argument'):
 if not test: raise Refusal(status,message)

def digest(data): return hashlib.sha256(data).hexdigest()
def encode(value): return (json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False)+'\n').encode()
def decode(data,limit=MAX_INPUT):
 require(0<len(data)<=limit,'Document exceeds input bound','capacity')
 def pairs(items):
  out={}
  for k,v in items:
   require(k not in out,'Duplicate JSON key','invalid_model');out[k]=v
  return out
 def constant(value): raise Refusal('invalid_model','Nonfinite JSON constant')
 try:
  value=json.loads(data.decode('utf-8'),object_pairs_hook=pairs,parse_constant=constant)
  def walk(v,depth=0):
   require(depth<=16,'JSON nesting exceeds bound','capacity')
   if isinstance(v,str):require('\x00' not in v,'NUL in JSON','invalid_model');v.encode('utf-8')
   elif isinstance(v,float):require(math.isfinite(v),'Nonfinite JSON number','invalid_model')
   elif isinstance(v,dict):
    for k,x in v.items():walk(k,depth+1);walk(x,depth+1)
   elif isinstance(v,list):
    for x in v:walk(x,depth+1)
  walk(value);return value
 except (UnicodeError,ValueError,RecursionError) as e:raise Refusal('invalid_model','Invalid strict JSON') from e

def closed(v,required,optional=()):
 require(isinstance(v,dict) and set(required)<=v.keys() and v.keys()<=set(required)|set(optional),'Missing or unknown object fields','invalid_model')
def identifier(value): require(isinstance(value,str) and ID.fullmatch(value),'Invalid stable ID','invalid_model');return value

def study(value):
 closed(value,('schema','request_id','cases','failure_policy'))
 require(value['schema']=='structural_sim_study_v1','Unknown study schema','unsupported');identifier(value['request_id'])
 require(value['failure_policy'] in ('stop','continue'),'Invalid failure policy','invalid_model')
 require(isinstance(value['cases'],list) and 1<=len(value['cases'])<=64,'Study case bound exceeded','capacity')
 ids=set()
 for case in value['cases']:
  closed(case,('id','model_path','model_sha256','load_factor'),('edits',));identifier(case['id']);require(case['id'] not in ids,'Duplicate case ID','invalid_model');ids.add(case['id'])
  require(isinstance(case['model_sha256'],str) and HASH.fullmatch(case['model_sha256']),'Invalid model digest','invalid_model')
  factor=case['load_factor'];require(type(factor) in (int,float) and math.isfinite(factor) and 0<=factor<=1e6,'Invalid linear load factor','invalid_model')
  edits=case.get('edits',[]);require(isinstance(edits,list) and len(edits)<=64,'Parameter edit bound exceeded','capacity');seen=set()
  for edit in edits:
   closed(edit,('kind','id','field','value'));identifier(edit['id']);key=(edit['kind'],edit['id'],edit['field']);require(key not in seen,'Duplicate parameter edit','invalid_model');seen.add(key)
   require(edit['kind'] in FIELDS and edit['field'] in FIELDS[edit['kind']],'Unsupported parameter field','unsupported')
   require(type(edit['value']) in (int,float) and math.isfinite(edit['value']),'Parameter must be a finite number','invalid_model')
 return value

def derive(model,case):
 # Editing and scaling are authoring operations. Native validation/solve is authoritative.
 value=decode(encode(model))
 for edit in case.get('edits',[]):
  matches=[v for v in value.get(edit['kind'],[]) if v.get('id')==edit['id']];require(len(matches)==1,'Unknown parameter entity','invalid_model');target=matches[0];parts=edit['field'].split('.')
  for part in parts[:-1]:require(part in target and isinstance(target[part],dict),'Missing parameter law','invalid_model');target=target[part]
  require(parts[-1] in target or parts[-1] in ('divisions_x','divisions_y','displacement_limit_m','deflection_limit_m','material_angle_rad'),'Unknown parameter field','invalid_model');target[parts[-1]]=edit['value']
 f=case['load_factor']
 value['gravity_m_s2']=[x*f for x in value['gravity_m_s2']]
 for load in value['loads']:
  if value['profile'] in ('frame_3d','shell_3d','assembly_3d'):load['values']=[x*f for x in load['values']]
  else:load['components']=[x*f for x in load['components']];load['pressure_pa']*=f
 return value
