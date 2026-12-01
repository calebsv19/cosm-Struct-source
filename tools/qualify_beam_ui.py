#!/usr/bin/env python3
"""Contained document/control qualification with independent numerical readback."""
import argparse,hashlib,json,math,subprocess,os
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--build-dir',type=Path,required=True);p.add_argument('--core-archive',type=Path);p.add_argument('--sanitize',action='store_true');a=p.parse_args()
r=Path(__file__).resolve().parents[1];shared=r.parents[1]/'shared';out=a.build_dir.resolve();out.mkdir(parents=True,exist_ok=True)
flags=['-std=c11','-Wall','-Wextra','-Wpedantic','-Werror','-Wno-deprecated-declarations','-O2','-g']
if a.sanitize:flags+=['-O1','-fsanitize=address,undefined','-fno-omit-frame-pointer']
archive=a.core_archive.resolve() if a.core_archive else out/'core/libcore_structural.a'
if not a.core_archive:subprocess.run(['make','-C',str(shared/'core/core_structural'),'build','BUILD_DIR='+str(out/'core'),'CFLAGS='+' '.join(f for f in flags if f!='-Wno-deprecated-declarations')],check=True)
includes=[shared/'core/core_structural/include',shared/'shape/external/cjson',*[r/f'build/gui-inputs/{x}' for x in ['kit/kit_render/include','core/core_base/include','core/core_font/include','core/core_theme/include','core/core_viewport2d/include','kit/kit_ui/include']]]
common=[r/f'src/beam_view/{x}.c' for x in ['history','io','view','frozen']]+[r/'src/inspection/snapshot.c',shared/'shape/external/cjson/cJSON.c']
for name in ['test','probe']:
 subprocess.run(['/usr/bin/clang',*flags,*['-I'+str(i) for i in includes],*subprocess.check_output(['pkg-config','--cflags','sdl2'],text=True).split(),str(r/f'tests/beam_history_{name}.c'),*[str(x) for x in common],str(archive),'-lm','-o',str(out/name)],check=True)
examples=[r/f'examples/{x}.json' for x in ['beam_plastic_springback','beam_thermal_springback','beam_restrained_heat_cool']]
direct=subprocess.check_output([str(out/'test'),*map(str,examples)],text=True);print(direct.strip())
checks=0;tip={}
def near(actual,expected,floor=1e-9):
 global checks
 checks+=1
 assert abs(actual-expected)<=floor+2e-7*abs(expected),(actual,expected)
def states(k,thermal,old,fibers):
 moment=0.;result=[]
 for f,t,(p,q) in zip(fibers,thermal,old):
  y,A,E,Y,H=[f[x] for x in ['y_m','area_m2','E_pa','yield_pa','hardening_pa']]
  strain=-y*k-t;radius=Y+H*q
  if abs(strain-p)<=radius/E:s=E*(strain-p);pn,qn=p,q
  else:
   s=math.copysign((abs(strain-p)+radius/H)/(1/E+1/H) if H else Y,strain-p)
   pn=strain-s/E;qn=q+abs(pn-p)
  moment-=y*A*s;result.append((strain,s,pn,qn))
 return moment,result
for example in examples:
 source=json.loads(example.read_text());rows=json.loads(subprocess.check_output([str(out/'probe'),str(example)],text=True))
 assert len(rows)==len(source['steps']);fibers=source['model']['fibers'];nf=len(fibers);n=len(source['model']['length_m']);L=sum(source['model']['length_m']);old=[(0.,0.) for f in fibers]
 sha=hashlib.sha256(example.read_bytes()).hexdigest()
 for i,(row,step) in enumerate(zip(rows,source['steps'])):
  assert row['source_sha256']==sha and row['accepted_step']==i+1 and row['label']==step['label']
  thermal=[source['thermal']['expansion_per_k'][f]*(step['temperature_k'][f]-source['thermal']['reference_k'][f]) if 'thermal' in source else 0. for f in range(nf)]
  if 'restrained' in example.stem:
   ref=[]
   for f,t,(p,q) in zip(fibers,thermal,old):
    E,Y,H=[f[x] for x in ['E_pa','yield_pa','hardening_pa']];lo,hi=-1e10,1e10
    for _ in range(90):
     s=(lo+hi)/2;dq=max(0,(abs(s)-Y-H*q)/H);pn=p+math.copysign(dq,s)
     if s/E+pn < -t:lo=s
     else:hi=s
    s=(lo+hi)/2;dq=max(0,(abs(s)-Y-H*q)/H);ref.append((-t,s,p+math.copysign(dq,s),q+dq))
   k=0
  else:
   moment=step['load'][-1];lo,hi=-.5,.5
   for _ in range(85):
    k=(lo+hi)/2
    if states(k,thermal,old,fibers)[0]<moment:lo=k
    else:hi=k
   k=(lo+hi)/2;_,ref=states(k,thermal,old,fibers)
  old=[(x[2],x[3]) for x in ref]
  for point in row['points']:
   f=point['fiber'];strain,stress,plastic,q=ref[f]
   for actual,expected,floor in zip([point['mechanical_strain'],point['stress_pa'],point['plastic_strain'],point['accumulated_plastic_strain'],point['thermal_strain']],[strain,stress,plastic,q,thermal[f]],[1e-10,.2,1e-10,1e-10,1e-12]):near(actual,expected,floor)
   if 'thermal' in source:near(point['temperature_k'],step['temperature_k'][f])
   else:assert point['temperature_k'] is None
  near(row['displacement'][-2],k*L*L/2);near(row['displacement'][-1],k*L)
  for actual in row['curvature_per_m']:near(actual,k)
  energy=[0.,0.,0.]
  for f,(_,s,_,q) in zip(fibers,ref):
   A,E,Y,H=[f[x] for x in ['area_m2','E_pa','yield_pa','hardening_pa']];energy[0]+=A*L*s*s/(2*E);energy[1]+=A*L*H*q*q/2;energy[2]+=A*L*Y*q
  for key,expected in zip(['elastic_energy_j','hardening_energy_j','dissipation_j','constitutive_work_j'],[*energy,sum(energy)]):near(row[key],expected,1e-6)
 tip[example.stem]=rows[-1]['displacement'][-2]
 (out/(example.stem+'-frames.json')).write_text(json.dumps(rows,separators=(',',':'))+'\n')
# File admission must refuse nonregular inputs without blocking.
for kind in ['fifo','symlink','oversize']:
 path=out/('refused-'+kind)
 if kind=='fifo':os.mkfifo(path)
 elif kind=='symlink':path.symlink_to(examples[0])
 else:
  with path.open('wb') as stream:stream.truncate(2*1024*1024+1)
 refused=subprocess.run([str(out/'probe'),str(path)],capture_output=True,text=True,timeout=3)
 assert refused.returncode==3,(kind,refused)
 path.unlink()
report={'status':'passed','sanitize':a.sanitize,'direct':direct.strip(),'independent_comparisons':checks,'examples':3,'accepted_increments':30,'residual_tip_m':tip,'reference':'statically determined pure moment and inverse-compliance section bisection; fully restrained scalar compliance inversion; no global assembly or Newton reuse'}
(out/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
