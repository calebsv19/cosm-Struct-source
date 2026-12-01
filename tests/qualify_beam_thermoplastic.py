"""Independent statics/flexibility and inverse-fiber-compliance reference."""
import argparse,json,math,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--core-archive',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--sanitize',action='store_true');a=p.parse_args();r=Path(__file__).resolve().parents[1];shared=r.parents[1]/'shared';a.output.mkdir(parents=True,exist_ok=False)
flags=['-std=c11','-Wall','-Wextra','-Wpedantic','-Werror','-Wno-deprecated-declarations','-O2','-g','-DSS_GUI_SOURCE_ROOT="'+str(r)+'"']
if a.sanitize:flags+=['-O1','-fsanitize=address,undefined','-fno-omit-frame-pointer']
includes=[shared/'core/core_units/include',shared/'core/core_base/include',shared/'core/core_structural/include',shared/'shape/external/cjson',*[r/f'build/gui-inputs/{x}' for x in ['kit/kit_render/include','core/core_base/include','core/core_font/include','core/core_theme/include','core/core_viewport2d/include']]]
sources=[*[r/f'src/scene_lab/{x}.c' for x in ['scene','result','surface','surface_result','vibration','vibration_result','vibration_control','worker','control']],*[r/f'src/document/{x}.c' for x in ['model_json','json_fields','json_records','json_membrane','json_inertia','json_lexical']],shared/'core/core_units/src/core_units.c',r/'tests/beam_thermoplastic_test.c',*[r/f'src/beam_lab/{x}.c' for x in ['model','plastic','worker','controller','presets']],*[r/f'src/beam_view/{x}.c' for x in ['history','io','view']],r/'src/inspection/snapshot.c',shared/'shape/external/cjson/cJSON.c']
exe=a.output/'test';subprocess.run(['/usr/bin/clang',*flags,*['-I'+str(i) for i in includes],*subprocess.check_output(['pkg-config','--cflags','sdl2'],text=True).split(),*map(str,sources),str(a.core_archive.resolve()),*subprocess.check_output(['pkg-config','--libs','sdl2'],text=True).split(),'-lm','-o',str(exe)],check=True)

run=subprocess.run([str(exe)],capture_output=True,text=True,timeout=120);(a.output/"direct.log").write_text(run.stdout+run.stderr);assert run.returncode==0,run.stdout+run.stderr
report=dict(status="passed",sanitize=a.sanitize,result=run.stdout.strip());(a.output/"qualification.json").write_text(json.dumps(report,indent=2)+"\n");print(json.dumps(report))
