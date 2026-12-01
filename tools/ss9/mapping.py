"""Explicit 1D cell-to-straight-member geometry authoring, never thermal interpolation."""
import math
import re
from fractions import Fraction
from ss4.contracts import closed, require, identifier, encode, decode, HASH

SCHEMA = 'structural_sim_ts9_member_history_v1'

def number(x):
 require(type(x) in (int, float) and math.isfinite(x), 'Finite mechanical number required')
 return x

def specification(s):
 closed(s, ('schema','request_id','model_path','model_sha256','result_path','result_sha256',
            'engine','scenario_digest_fnv1a64','assembly_id','axis','cells','layers','samples','load_factor'))
 require(s['schema'] == SCHEMA, 'Unsupported thermal mapping schema', 'unsupported')
 identifier(s['request_id'])
 for name in ('model_sha256','result_sha256','engine'):
  require(isinstance(s[name], str) and HASH.fullmatch(s[name]), 'Expected SHA256 required')
 h = s['scenario_digest_fnv1a64']
 require(isinstance(h,str) and len(h)==16 and all(c in '0123456789abcdef' for c in h), 'Expected scenario digest required')
 require(s['axis'] == 'along_member', 'Only explicit along_member mapping admitted', 'unsupported')
 require(isinstance(s['assembly_id'],str) and s['assembly_id'], 'Assembly identity required')
 samples=s['samples']
 require(isinstance(samples,list) and 1<=len(samples)<=64 and all(type(n) is int and 0<=n<=1000 for n in samples), 'Select1..64 exact sample indices', 'capacity')
 require(samples == sorted(set(samples)), 'Sample indices must be unique and increasing')
 require(abs(number(s['load_factor']))<=1e6, 'Mechanical load-factor bound')
 require(isinstance(s['cells'],list) and 1<=len(s['cells'])<=64, 'Cell mapping bound', 'capacity')
 require(isinstance(s['layers'],list) and 1<=len(s['layers'])<=4, 'Layer mapping bound', 'capacity')
 for row in s['layers']:
  closed(row,('layer_id','material','section','stress_free_temperature_k','expansion_per_k'))
  for key in ('layer_id','material','section'): identifier(row[key])
  require(number(row['stress_free_temperature_k'])>=0, 'Explicit nonnegative mechanical stress-free K required')
  number(row['expansion_per_k'])
 return s

def derive(model, trace, spec):
 spatial=trace['spatial']; scenario=trace['scenario']; cells=spatial['cells']
 require(spatial['assembly_id']==spec['assembly_id'] and spatial['axis']==spec['axis'] and
         spatial['coordinate_unit']=='m' and spatial['temperature_unit']=='K', 'Assembly/axis/unit mismatch')
 # Equality pins layer, ordinal, physical bounds, range and material provenance, not just IDs.
 require(cells == spec['cells'], 'Cell coverage/bounds/material provenance differ from mapping', 'input_changed')
 require(len({c['cell_id'] for c in cells})==len(cells), 'Duplicate thermal cell')
 require(model.get('schema')=='structural_sim_spatial_model_v1' and model.get('profile')=='frame_3d' and
         model.get('coordinate_system')=='right_handed_z_up_meters' and model.get('length_unit')=='m' and
         len(model.get('members',[]))==1 and not model.get('panels'),
         'Mapping requires one straight spatial frame template', 'unsupported')
 source=model['members'][0]
 require(not source.get('release_a',0) and not source.get('release_b',0), 'Released template ends require separate qualification', 'unsupported')
 nodes={n['id']:n for n in model['nodes']}; a=nodes[source['node_a']]['xyz_m']; b=nodes[source['node_b']]['xyz_m']
 delta=[number(y)-number(x) for x,y in zip(a,b)]; length=math.hypot(*delta)
 require(len(a)==len(b)==3 and math.isfinite(length) and length>0, 'Nonzero straight structural span required')
 end=number(cells[-1]['end_m'])
 require(abs(length-end)<=1e-12+1e-10*length, 'Thermal length differs from structural span')
 layers={r['layer_id']:r for r in spec['layers']}
 require(len(layers)==len(spec['layers']) and set(layers)=={r['id'] for r in scenario['layers']}, 'Complete unique layer assignment required')
 materials={r['id']:r for r in model['materials']}; sections={r['id']:r for r in model['sections']}
 require(all(load['kind']==0 and load['target'] in nodes for load in model.get('loads',[])),
         'Initial bridge admits authored nodal mechanical loads only', 'unsupported')
 value=decode(encode(model)); value['members']=[]; rows=[]; previous=source['node_a']; old_end=0
 for i,c in enumerate(cells):
  closed(c,('cell_id','layer_id','ordinal','begin_m','end_m','material_source','min_k','max_k'))
  begin=number(c['begin_m']); finish=number(c['end_m'])
  require(begin==old_end and finish>begin, 'Thermal cells must cover contiguous increasing metres from zero')
  old_end=finish; layer=layers[c['layer_id']]
  require(layer['material'] in materials and layer['section'] in sections, 'Unknown mechanical material/section')
  area=number(sections[layer['section']]['area_m2']); thermal_area=number(scenario['area_m2'])
  require(area>0 and abs(area-thermal_area)<=1e-14+1e-10*area, 'Thermal/structural cross-sectional area mismatch')
  mid='ts9_member_'+str(i); next_node=source['node_b'] if i==len(cells)-1 else 'ts9_node_'+str(i+1)
  require(mid!=source['id'] and all(mid!=r['id'] for r in model['members']), 'Generated member ID collision')
  if i<len(cells)-1:
   require(next_node not in nodes, 'Generated node ID collision')
   value['nodes'].append(dict(id=next_node,xyz_m=[x+v*(finish/end) for x,v in zip(a,delta)]))
  value['members'].append(dict(source,id=mid,node_a=previous,node_b=next_node,material=layer['material'],section=layer['section']))
  rows.append(dict(cell_id=c['cell_id'],layer_id=c['layer_id'],begin_m=begin,end_m=finish,
                   member=mid,node_a=previous,node_b=next_node,material=layer['material'],section=layer['section'],
                   stress_free_temperature_k=layer['stress_free_temperature_k'],expansion_per_k=layer['expansion_per_k']))
  previous=next_node
 require(len(value['nodes'])<=128, 'Derived node capacity', 'capacity')
 output=[]
 require(type(scenario['step_num']) is int and type(scenario['step_den']) is int and scenario['step_num']>0 and scenario['step_den']>0, 'Exact positive rational grid required')
 for n in spec['samples']:
  require(n<len(trace['samples']), 'Requested sample is outside stored history')
  encoded=trace['samples'][n][:len(cells)]
  require(all(isinstance(x,str) and re.fullmatch(r'0x[0-9a-f]+(?:\.[0-9a-f]*)?p[+-]?[0-9]+',x) for x in encoded), 'Native hexadecimal Kelvin samples required')
  temperatures=[float.fromhex(x) for x in encoded]
  side=[]
  for c,row,t in zip(cells,rows,temperatures):
   eps=row['expansion_per_k']*(t-row['stress_free_temperature_k'])
   require(math.isfinite(t) and t>=0 and c['min_k']<=t<=c['max_k'] and math.isfinite(eps) and abs(eps)<=.01, 'Mapped thermal strain/temperature outside admission')
   side.append(dict(member=row['member'],temperature_k=t,stress_free_temperature_k=row['stress_free_temperature_k'],expansion_per_k=row['expansion_per_k']))
  exact=Fraction(n*scenario['step_num'],scenario['step_den'])
  output.append(dict(sample=n,time_num=exact.numerator,time_den=exact.denominator,
                     thermal=dict(schema='structural_sim_prescribed_member_temperature_v1',members=side)))
 return value, rows, output
