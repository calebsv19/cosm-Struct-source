"""SS5 final cross-feature qualification; generated fixtures remain in the owned output root."""
import argparse,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--binary',type=Path,required=True);p.add_argument('--studies',type=Path,required=True);a=p.parse_args();root=Path(__file__).resolve().parents[1];dep=root/'build/gui-inputs';out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
sources=[root/'tests/workbench_qualification_test.c',root/'src/desktop/display_state.c',root/'src/desktop/async_process.c',root/'src/desktop/study_controller.c',root/'src/desktop/study_presentation.c',root/'src/viewport/view.c',root/'src/inspection/entities.c',root/'src/inspection/snapshot.c',root/'src/render/geometry.c',root/'src/results/fields.c',root/'src/results/study.c',root/'src/render/physical.c',root/'src/input/navigation.c',root/'src/ui/shell.c',root/'../../shared/shape/external/cjson/cJSON.c',*[dep/f'core/{n}/src/{n}.c' for n in ['core_base','core_font','core_theme','core_viewport2d']],*[dep/'kit/kit_render/src'/n for n in ['kit_render.c','kit_render_command_validation.c','kit_render_backend_null.c','kit_render_backend_vk.c']],dep/'kit/kit_ui/src/kit_ui.c']
includes=[root/'../../shared/shape/external/cjson',*[dep/f'core/{n}/include' for n in ['core_base','core_font','core_theme','core_viewport2d']],dep/'kit/kit_render/include',dep/'kit/kit_ui/include']
flags=['-std=c11','-Wall','-Wextra','-Werror','-Wno-deprecated-declarations','-DKIT_RENDER_ENABLE_VK_BACKEND=0',*['-I'+str(v) for v in includes],*subprocess.check_output(['pkg-config','--cflags','sdl2'],text=True).split()];libs=subprocess.check_output(['pkg-config','--libs','sdl2'],text=True).split()
import json,copy,sys
sys.path.insert(0,str(root/'tools'))
from ss4.contracts import encode,digest
from ss4.storage import Workspace
from ss4.engine import run_study
from ss4.dispatch import Workbench
from unittest.mock import patch
work=out/'workspace';(work/'models').mkdir(parents=True,exist_ok=True);ws=Workspace(work)
for name in ['frames','panels','mixed','pending']:
 request='ui_cancel_strict' if name=='pending' else name
 raw=subprocess.check_output([sys.executable,'-B',str(root/'tools/gui_study.py'),'--workspace',str((a.studies/'workspace').resolve()),'--native',str(a.binary.resolve()),'--operation','read','--subject',request]);(out/(name+'.json')).write_bytes(raw)
# Copy the accepted frame run for the real asynchronous F5 test; all paths stay task-owned.
__import__('shutil').copytree(a.studies/'workspace/runs/frames',work/'runs/frames',dirs_exist_ok=True)
model=json.loads((root/'examples/uniform_supported_span.json').read_bytes())
translated=copy.deepcopy(model)
for n in translated['nodes']:n['x_m']+=1000;n['y_m']-=2000
(work/'models/translated.json').write_bytes(encode(translated))
unassessed=copy.deepcopy(model)
for m in unassessed['materials']:
 for key in ['allowable_tension_pa','allowable_compression_pa','allowable_shear_pa']:m.pop(key,None)
for m in unassessed['members']:m.pop('deflection_limit_m',None)
plate=json.loads((root/'examples/plate_shelf_patch.json').read_bytes());failed=copy.deepcopy(plate);failed['supports']=[];failed['region_supports']=[]
rotated=copy.deepcopy(plate)
for n in rotated['nodes']:n['x_m'],n['y_m']=-n['y_m'],n['x_m']
distorted=copy.deepcopy(plate);distorted['nodes'][2]['x_m']+=.4
for name,model in [('unassessed',unassessed),('failed',failed),('rotated',rotated),('distorted',distorted)]:
 raw=encode(model);(work/'models'/(name+'.json')).write_bytes(raw);spec=dict(schema='structural_sim_study_v1',request_id=name,failure_policy='continue',cases=[dict(id='one',model_path='models/'+name+'.json',model_sha256=digest(raw),load_factor=1)]);run_study(ws,a.binary.resolve(),encode(spec))
 with patch('ss4.native.NativeSession',side_effect=AssertionError('inspection solved')):result=Workbench(work,a.binary.resolve()).execute('read_study_inspection',dict(request_id=name))
 (out/(name+'.json')).write_bytes(encode(result))
for name,extra in [('strict',[]),('sanitizer',['-fsanitize=address,undefined','-fno-omit-frame-pointer'])]:
 binary=out/name;subprocess.run(['/usr/bin/clang',*flags,*extra,*map(str,sources),*libs,'-lm','-o',str(binary)],check=True);subprocess.run([str(binary),str(out),str(a.binary.resolve()),str(root/'tools/gui_study.py')],check=True)
