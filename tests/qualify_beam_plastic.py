"""Independent statics/flexibility and inverse-fiber-compliance reference."""
import argparse,json,math,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--core-archive',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--sanitize',action='store_true');a=p.parse_args();r=Path(__file__).resolve().parents[1];shared=r.parents[1]/'shared';a.output.mkdir(parents=True,exist_ok=False)
flags=['-std=c11','-Wall','-Wextra','-Wpedantic','-Werror','-Wno-deprecated-declarations','-O2','-g','-DSS_GUI_SOURCE_ROOT="'+str(r)+'"']
if a.sanitize:flags+=['-O1','-fsanitize=address,undefined','-fno-omit-frame-pointer']
includes=[shared/'core/core_units/include',shared/'core/core_base/include',shared/'core/core_structural/include',shared/'shape/external/cjson',*[r/f'build/gui-inputs/{x}' for x in ['kit/kit_render/include','core/core_base/include','core/core_font/include','core/core_theme/include','core/core_viewport2d/include']]]
sources=[*[r/f'src/scene_lab/{x}.c' for x in ['scene','result','surface','surface_result','vibration','vibration_result','vibration_control','worker','control']],*[r/f'src/document/{x}.c' for x in ['model_json','json_fields','json_records','json_membrane','json_inertia','json_lexical']],shared/'core/core_units/src/core_units.c',r/'tests/beam_plastic_test.c',*[r/f'src/beam_lab/{x}.c' for x in ['model','plastic','worker','controller','presets']],*[r/f'src/beam_view/{x}.c' for x in ['history','io','view']],r/'src/inspection/snapshot.c',shared/'shape/external/cjson/cJSON.c']
exe=a.output/'test';subprocess.run(['/usr/bin/clang',*flags,*['-I'+str(i) for i in includes],*subprocess.check_output(['pkg-config','--cflags','sdl2'],text=True).split(),*map(str,sources),str(a.core_archive.resolve()),*subprocess.check_output(['pkg-config','--libs','sdl2'],text=True).split(),'-lm','-o',str(exe)],check=True)
run=subprocess.run([str(exe)],capture_output=True,text=True,timeout=30);(a.output/'direct.log').write_text(run.stdout+run.stderr);assert run.returncode==0,run.stderr
probe=subprocess.run([str(exe),'--probe'],capture_output=True,text=True,timeout=30);assert probe.returncode==0,probe.stderr;rows=[json.loads(x) for x in probe.stdout.splitlines()];assert len(rows)==30
E,Y,H,A=2e11,2.5e8,5e9,.005/16;ys=[.1*((f+.5)/16-.5) for f in range(16)];xg=[.5-1/math.sqrt(12),.5+1/math.sqrt(12)];old=[[(0.,0.) for _ in ys] for _ in range(4)];checks=0;residuals=[]
def close(x,y,tol=1e-9):
 global checks
 checks+=1;assert math.isfinite(x) and abs(x-y)<=tol+2e-7*abs(y),(x,y,tol)
for i,row in enumerate(rows):
 tick=i%15;load=(tick if tick<=7 else 14-tick)*(32000./7);curvatures=[];energies=[0.,0.,0.]
 for section in range(4):
  moment=-load*(1-xg[section]) if section<2 else 0.
  def states(k):
   result=[]
   for y,(plastic,q) in zip(ys,old[section]):
    strain=-y*k;trial=E*(strain-plastic);dq=max(0.,(abs(trial)-Y-H*q)/(E+H));sign=math.copysign(1,trial);pn=plastic+sign*dq;qn=q+dq;stress=trial-sign*E*dq;result.append((strain,stress,pn,qn))
   return sum(-y*A*s[1] for y,s in zip(ys,result)),result
  lo,hi=-1.,1.
  for _ in range(90):
   k=(lo+hi)/2
   if states(k)[0]<moment:lo=k
   else:hi=k
  k=(lo+hi)/2;_,reference=states(k);curvatures.append(k);old[section]=[(v[2],v[3]) for v in reference];close(row['curvature_per_m'][section],k,1e-10)
  for fiber,state in enumerate(reference):
   point=row['points'][section*16+fiber]
   for key,value,tol in zip(['mechanical_strain','stress_pa','plastic_strain','accumulated_plastic_strain'],state,[1e-10,.1,1e-10,1e-10]):close(point[key],value,tol)
   energies[0]+=.5*A*state[1]**2/(2*E);energies[1]+=.5*A*H*state[3]**2/2;energies[2]+=.5*A*Y*state[3]
 v=sum(.5*(1-x)*k for x,k in zip(xg,curvatures));theta=sum(.5*k for k in curvatures[:2]);close(row['displacement'][4],v);close(row['displacement'][7],v+theta)
 for key,value in zip(['elastic_energy_j','hardening_energy_j','dissipation_j'],energies):close(row[key],value,1e-5)
 if tick==14:residuals.append(v)
assert all(v< -1e-5 for v in residuals);(a.output/'frames.json').write_text(json.dumps(rows,separators=(',',':'))+'\n');report=dict(status='passed',sanitize=a.sanitize,direct=run.stdout.strip(),independent_checks=checks,ordered_equilibria=len(rows),residual_load_node_m=residuals,reference='Cantilever statics, independent fiber return/compliance bisection and Gauss flexibility integration; no global stiffness/Newton reuse');(a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
