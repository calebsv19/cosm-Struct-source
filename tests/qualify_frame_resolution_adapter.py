"""Replay the declared16-fiber matrix through current JSON/CLI and one MCP call.
Step/generation counters can differ because the adapter commits an initial zero;
physical states at the same labeled loading/unloading waypoints must agree.
"""
import argparse,hashlib,json,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import encode,decode,MAX_RESULT
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--matrix',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);c=json.loads((ROOT/'tests/frame_resolution_contract.json').read_text());v=c['physical_problem'];d=c['tolerances']['discrete_reference'];app=Workbench(a.output,a.binary);checks=0;reports=[]

def check(test,label):
 global checks
 checks+=1;assert test,label

def near(x,y,absolute,label):check(abs(x-y)<=absolute+d['relative']*abs(y),f'{label}: {x} != {y}')

def scene(case,n):
 profile=dict(id='diagnostic-steel',name='Diagnostic isotropic hardening',source='tests/frame_resolution_contract.json',notes='Mathematical qualification fixture, not a calibrated material grade',law='uniaxial_isotropic_hardening',properties=dict(youngs_modulus_pa=v['youngs_modulus_pa'],yield_stress_pa=v['yield_stress_pa'],hardening_modulus_pa=v['hardening_modulus_pa'],reference_temperature_k=293.15,expansion_per_k=0))
 s=dict(schema='structural_sim_plastic_frame_experiment_v1',title=f'{case} qualification n{n}',nodes=[dict(id=f'n{i}',x_m=v['length_m']*i/n,y_m=0,fixed=[i==0]*3) for i in range(n+1)],members=[dict(id=f'm{i}',node_a=f'n{i}',node_b=f'n{i+1}',width_m=v['width_m'],height_m=v['height_m']) for i in range(n)],material_profiles=[profile],material_assignments=[dict(target=f'm{i}',profile='diagnostic-steel') for i in range(n)],loads=[dict(node=f'n{n}',fx_n=0,fy_n=v['elastic_peak_tip_force_n'] if case=='elastic_force' else 0,mz_nm=v['plastic_peak_tip_couple_nm'] if case=='plastic_couple' else 0)],controls=dict(load_factor=0,maximum_load_factor=1))
 if case=='plastic_couple':s['geometry']=dict(formulation='corotational',maximum_chord_rotation_rad=v['corotational_chord_bound_rad'])
 return s

levels=c['loading_path']['waypoint_factors'];factors=[0]
for start,end in zip(levels,levels[1:]):factors.extend(start+(end-start)*i/8 for i in range(1,9))
for case in c['matrix']['cases']:
 for n in c['matrix']['members']:
  path=f'experiments/{case}-n{n}.json';app.execute('author_experiment',dict(path=path,scene=scene(case,n),request_id=f'resolution-{case}-n{n}'));result=app.execute('run_plastic_frame_experiment',dict(path=path,factors=factors));core=json.loads((a.matrix/f'{case}-n{n}-f16-i8.json').read_text());check(not result['physical_time_advance'],'quasistatic adapter');check(len(result['frames'])==33,'same physical path')
  for phase,reference in enumerate(core['frames']):
   frame=result['frames'][phase*8];near(frame['load_factor'],reference['factor'],0,'matching load/branch')
   for location,node in [('tip',n),('mid',n//2)]:
    for j in range(3):near(frame['displacement'][3*node+j],reference[location][j],d['rotation_absolute_rad'] if j==2 else d['displacement_absolute_m'],'adapter '+location)
   for j in range(3):near(frame['reaction'][j],reference['support'][j],d['reaction_moment_absolute_nm'] if j==2 else d['reaction_force_absolute_n'],'adapter support')
   for key,native in [('elastic_j','elastic_energy_j'),('hardening_j','hardening_energy_j'),('dissipation_j','dissipation_j'),('internal_work_j','internal_work_j')]:near(frame[native],reference[key],d['energy_absolute_j'],'adapter '+key)
   for e,member in enumerate(frame['members']):
    for g in range(2):near(member['moment_nm'][g],reference['sections'][2*e+g]['moment_nm'],d['section_moment_absolute_nm'],'adapter section moment')
    for j in range(6):near(member['local_end_forces_n_nm'][j],reference['end_forces'][e][j],d['reaction_moment_absolute_nm'] if j%3==2 else d['reaction_force_absolute_n'],'adapter member end')
    for p,point in enumerate(member['material_points']):
     expected=reference['points'][32*e+p]
     for j,key in enumerate(['strain','plastic_strain','accumulated_plastic_strain','stress_pa']):near(point[key],expected[j],d['material_stress_absolute_pa'] if j==3 else d['material_strain_absolute'],'adapter material')
  reports.append(dict(case=case,members=n,scene_sha256=result['scene_sha256'],result_sha256=hashlib.sha256(encode(result)).hexdigest()))
  if case=='plastic_couple' and n==8:
   messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='resolution',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='run_plastic_frame_experiment',arguments=dict(path=path,factors=factors)))];proc=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(x) for x in messages),capture_output=True,timeout=30);check(proc.returncode==0,'MCP process');check(decode(proc.stdout.splitlines()[-1],limit=MAX_RESULT)['result']['structuredContent']==result,'MCP result parity')
report=dict(status='passed',checks=checks,json_cases=6,mcp_cases=1,fibers=16,increments_per_leg=8,initial_zero_commit='Counter-only difference; physical waypoint states compared',cases=reports);(a.output/'qualification.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
