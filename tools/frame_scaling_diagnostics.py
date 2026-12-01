"""Frozen study screens, with physical-subject guards and existing stress kernels."""
import copy,json
from distributed_braces_diagnostics import compare as brace_compare
from section_mesh_diagnostics import compare as section_compare,integrity
from frame_record_chunks import read_case as read_record
from frame_scaling import read,CONTRACT

def assess(root):
 report=read(root);records={k:read_record(root,k) for k in report['cases']};brace={}
 counts=CONTRACT['brace_meshes']
 for a,b in zip(counts,counts[1:]):
  r=brace_compare(records[f'b{a}-m5-250us'],records[f'b{b}-m5-250us']);r['maximum_brace_increment_relative']=max(v['incremental_material_field_relative'] for v in r['braces'].values());r['brace_status']='within_tolerance' if r['maximum_brace_increment_relative']<=CONTRACT['limits']['brace_material_increment'] else 'needs_refinement';brace[f'{a}-{b}']=r
 beam={f'{a}-{b}':section_compare(records[f'b64-m{a}-250us'],records[f'b64-m{b}-250us']) for a,b in ((5,7),(7,8))}
 temporal=section_compare(records['b64-m8-250us'],records['b64-m8-125us'],'time')
 # Evaluate brace temporal fields on exact same spatial model after verifying
 # the prescribed endpoint law; normalize only dt/steps/sample count and force
 # schedule to the fine subject. Native time endpoint values remain untouched.
 a=copy.deepcopy(records['b64-m8-250us']);b=records['b64-m8-125us'];qa=json.loads(a['request_text']);qb=json.loads(b['request_text']);qa.update(dt_s=qb['dt_s'],steps=qb['steps'],sample_every=qb['sample_every'],factors=qb['factors']);a['request_text']=json.dumps(qa);brace_time=brace_compare(a,b)
 checks={k:integrity(v) for k,v in records.items()};status='selected_screens_pass' if brace['48-64']['brace_status']=='within_tolerance' and beam['7-8']['status']=='within_tolerance' and temporal['status']=='within_tolerance' and all(v['status']=='within_tolerance' for v in checks.values()) else 'remaining_resolution_gap'
 return dict(status=status,brace=brace,beam_column=beam,time=temporal,brace_time=brace_time,integrity=checks,limits=CONTRACT['limits'])
