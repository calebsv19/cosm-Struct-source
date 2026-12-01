"""TS9 to bounded fiber-beam mapping: exact stored samples, no interpolation."""
import math
import re
from fractions import Fraction
from ss4.contracts import closed, require, identifier, encode, decode, digest, HASH
from .mapping import number
from .thermal_source import validate, THERMAL_LIMIT

SCHEMA = 'structural_sim_ts9_plastic_beam_v1'
HEX = re.compile(r'0x[0-9a-f]+(?:\.[0-9a-f]*)?p[+-]?[0-9]+')

def specification(s):
 closed(s, ('schema','request_id','model_path','model_sha256','result_path','result_sha256',
            'engine','scenario_digest_fnv1a64','assembly_id','axis','cells','steps'))
 require(s['schema']==SCHEMA,'Unsupported plastic thermal mapping','unsupported');identifier(s['request_id'])
 for k in ('model_sha256','result_sha256','engine'):
  require(isinstance(s[k],str) and HASH.fullmatch(s[k]),'Explicit SHA256 required')
 require(isinstance(s['scenario_digest_fnv1a64'],str) and re.fullmatch('[0-9a-f]{16}',s['scenario_digest_fnv1a64']),'Scenario digest required')
 identifier(s['assembly_id']);require(s['axis']=='along_member','Only section-uniform along_member mapping is supported','unsupported')
 require(isinstance(s['cells'],list) and 1<=len(s['cells'])<=8,'One thermal cell per element, at most8','capacity')
 require(isinstance(s['steps'],list) and 1<=len(s['steps'])<=64,'One mechanical step per stored sample, at most64','capacity')
 for i,step in enumerate(s['steps']):
  closed(step,('sample','label','load','displacement'))
  require(type(step['sample']) is int and step['sample']==i,'Use every stored sample once in increasing order from zero; no gaps or repeated times')
  require(isinstance(step['label'],str) and 1<=len(step['label'])<80 and all(32<=ord(c)<=126 for c in step['label']),'Printable bounded step label required')
 return s

def derive(template,trace,spec):
 closed(template,('schema','title','model','thermal','steps'))
 require(template['schema']=='structural_sim_beam_history_v1' and template['steps']==[], 'Use an empty thermal beam history template')
 require(isinstance(template['title'],str) and 1<=len(template['title'])<80 and all(32<=ord(c)<=126 for c in template['title']),'Printable bounded title required')
 m=template['model'];closed(m,('length_m','fibers','fixed'));law=template['thermal'];closed(law,('reference_k','expansion_per_k'))
 lengths=m['length_m'];fibers=m['fibers'];cells=trace['spatial']['cells'];scenario=trace['scenario'];spatial=trace['spatial']
 require(isinstance(lengths,list) and len(lengths)==len(cells)==len(spec['cells'])<=8 and len(cells)>0,'Cell/element coverage mismatch')
 require(spatial['assembly_id']==spec['assembly_id'] and spatial['axis']==spec['axis'] and spatial['coordinate_unit']=='m' and spatial['temperature_unit']=='K','Assembly, axis or SI/Kelvin units differ')
 require(cells==spec['cells'],'Cell identity/bounds/material provenance changed','input_changed')
 require(len({c['cell_id'] for c in cells})==len(cells),'Duplicate thermal cell')
 require(isinstance(fibers,list) and 2<=len(fibers)<=16,'Discrete fiber count bound','capacity');nf=len(fibers);dofs=3*(len(lengths)+1)
 require(isinstance(m['fixed'],list) and len(m['fixed'])==dofs and all(type(x) is bool for x in m['fixed']),'Complete fixed-coordinate booleans required')
 for f in fibers:
  closed(f,('y_m','area_m2','E_pa','yield_pa','hardening_pa'))
  for v in f.values():number(v)
  require(f['area_m2']>0 and f['E_pa']>0 and f['yield_pa']>0 and f['hardening_pa']>0,'Positive beam material/area required')
 for key in law:
  require(isinstance(law[key],list) and len(law[key])==nf,'Complete per-fiber thermal law required')
  for x in law[key]:number(x)
 require(all(t>=0 for t in law['reference_k']),'Stress-free Kelvin must be nonnegative')
 area=sum(f['area_m2'] for f in fibers);a=number(scenario['area_m2'])
 require(abs(area-a)<=1e-14+1e-10*a,'Thermal area differs from summed fiber area')
 end=0.;mapping=[]
 for i,(c,length) in enumerate(zip(cells,lengths)):
  closed(c,('cell_id','layer_id','ordinal','begin_m','end_m','material_source','min_k','max_k'))
  require(number(c['begin_m'])==end and number(c['end_m'])>end,'Contiguous cell metres from zero required')
  length=number(length);require(length>0 and math.isclose(length,c['end_m']-end,rel_tol=1e-10,abs_tol=1e-12),'Element length differs from mapped cell')
  end=c['end_m'];mapping.append(dict(element=i,**c))
 rows=trace['samples'];require(len(rows)==len(spec['steps']),'Mechanical commands must cover every stored Thermal sample; no truncation or extrapolation')
 num,den=scenario['step_num'],scenario['step_den'];require(type(num) is int and type(den) is int and num>0 and den>0,'Positive exact rational source grid required')
 doc=decode(encode(template));samples=[]
 for step,row in zip(spec['steps'],rows):
  for k in ('load','displacement'):
   require(isinstance(step[k],list) and len(step[k])==dofs,'Complete nodal load/displacement arrays required')
   for v in step[k]:number(v)
  require(all(fixed or x==0 for fixed,x in zip(m['fixed'],step['displacement'])),'Free coordinates cannot prescribe displacement')
  require(isinstance(row,list) and len(row)>=len(cells),'Incomplete source sample')
  temperatures=[]
  for c,x in zip(cells,row):
   require(isinstance(x,str) and HEX.fullmatch(x),'Native hexadecimal Kelvin samples required')
   t=float.fromhex(x);require(math.isfinite(t) and t>=0 and c['min_k']<=t<=c['max_k'],'Source Kelvin outside mapped range')
   for ref,alpha in zip(law['reference_k'],law['expansion_per_k']):
    require(math.isfinite(alpha*(t-ref)) and abs(alpha*(t-ref))<=.01,'Mapped thermal strain exceeds beam bounds')
   temperatures.extend([t]*nf)
  exact=Fraction(step['sample']*num,den);require(exact.numerator<=2**53-1 and exact.denominator<=2**53-1,'Exact time exceeds native inspection integer bound','capacity');samples.append(dict(sample=step['sample'],time_num=exact.numerator,time_den=exact.denominator))
  doc['steps'].append(dict(label=step['label'],load=step['load'],displacement=step['displacement'],temperature_k=temperatures))
 require(len(encode(doc))<=2*1024*1024,'Derived beam input exceeds bound','capacity')
 return doc,mapping,samples

def prepare(ws,thermal_binary,path,root):
 raw=ws.read(path)
 result=prepare_raw(ws,thermal_binary,raw,root)
 require(ws.read(path)==raw,'Request changed during preparation','input_changed')
 return result

def prepare_raw(ws,thermal_binary,raw,root):
 spec=specification(decode(raw));model=ws.read(spec['model_path']);thermal=ws.read(spec['result_path'],THERMAL_LIMIT)
 require(digest(model)==spec['model_sha256'] and digest(thermal)==spec['result_sha256'],'Pinned template or Thermal bytes changed','input_changed')
 trace,validator=validate(thermal,thermal_binary,root,spec)
 doc,mapping,samples=derive(decode(model),trace,spec)
 source=dict(request_sha256=digest(raw),template_sha256=digest(model),thermal_sha256=digest(thermal),engine=trace['engine'],scenario_digest_fnv1a64=trace['scenario_digest_fnv1a64'],assembly_id=spec['assembly_id'],axis=spec['axis'],validator=validator,temperature_mapping='section_uniform_one_cell_per_element',time_policy='every_stored_sample_once_no_interpolation',stress_free_temperature_k=doc['thermal']['reference_k'],expansion_per_k=doc['thermal']['expansion_per_k'])
 files={'request.json':raw,'template.json':model,'thermal-source.json':thermal,'document.json':encode(doc),'map.json':encode(mapping),'samples.json':encode(samples)}
 recheck(ws,None,spec,files)
 return spec,source,doc,mapping,samples,files

def recheck(ws,path,spec,files):
 require((path is None or ws.read(path)==files['request.json']) and ws.read(spec['model_path'])==files['template.json'] and ws.read(spec['result_path'],THERMAL_LIMIT)==files['thermal-source.json'],'Input changed during integration','input_changed')
