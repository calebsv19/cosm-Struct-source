"""SS5.8-9 study/comparison/process/controller proof in contained output.
Numerical work always uses SS4, never a test-specific solver.
"""
import argparse,copy,json,subprocess,sys,signal,time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode,digest,Refusal
from ss4.storage import Workspace
from ss4.engine import run_study
from ss4.dispatch import Workbench

def main():
 p=argparse.ArgumentParser();p.add_argument('--shared-root',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--binary',type=Path,required=True);a=p.parse_args();out=a.output.resolve();out.mkdir(parents=True,exist_ok=True);work=out/'workspace';(work/'models').mkdir(parents=True,exist_ok=True);(work/'studies').mkdir(exist_ok=True);ws=Workspace(work);dep=ROOT/'build/gui-inputs';checks=0
 def check(v):
  nonlocal checks;assert v;checks+=1
 files=['uniform_supported_span','membrane_tension','plate_shelf_patch']
 models={}
 for name in files:
  raw=(ROOT/'examples'/(name+'.json')).read_bytes();(work/'models'/(name+'.json')).write_bytes(raw);models[name]=raw
 def case(id,name,factor=1,edits=None):
  c=dict(id=id,model_path='models/'+name+'.json',model_sha256=digest(models[name]),load_factor=factor)
  if edits:c['edits']=edits
  return c
 specs={
 'frames':dict(schema='structural_sim_study_v1',request_id='frames',failure_policy='continue',cases=[case('base','uniform_supported_span'),case('double','uniform_supported_span',2),case('thick','uniform_supported_span',1,[dict(kind='sections',id='rect',field='height_m',value=.3)])]),
 'zero':dict(schema='structural_sim_study_v1',request_id='zero',failure_policy='stop',cases=[case('zero','uniform_supported_span',0),case('loaded','uniform_supported_span')]),
 'panels':dict(schema='structural_sim_study_v1',request_id='panels',failure_policy='stop',cases=[case('base','membrane_tension'),case('double','membrane_tension',2),case('mesh','membrane_tension',1,[dict(kind='panels',id='panel',field='divisions_x',value=3)]),case('axes','membrane_tension',1,[dict(kind='panels',id='panel',field='material_angle_rad',value=.3)])]),
 'mixed':dict(schema='structural_sim_study_v1',request_id='mixed',failure_policy='continue',cases=[case('frame','uniform_supported_span'),case('plate','plate_shelf_patch')])}
 for name,spec in specs.items():
  (work/'studies'/(name+'.json')).write_bytes(encode(spec));run_study(ws,a.binary,encode(spec));app=Workbench(work,a.binary)
  with patch('ss4.native.NativeSession',side_effect=AssertionError('reader solved')):view=app.execute('read_study_inspection',dict(request_id=name))
  check(len(view['bundles'])==len(spec['cases']));check(view['request']==spec);(out/(name+'.json')).write_bytes(encode(view))
 # A real terminal attempt with no completed case must retain the accepted drawer.
 empty = dict(specs['frames'], request_id='l5_empty')
 terminal = run_study(ws, a.binary, encode(empty), cancelled=lambda: True)
 check(terminal['status'] == 'cancelled' and not terminal['completed_cases'])
 view = app.execute('read_study_inspection', dict(request_id='l5_empty'))
 check(not view['bundles'] and view['run']['status'] == 'cancelled')
 (out/'empty.json').write_bytes(encode(view))
 # GUI helper validates/fixes exact bytes; repeat run reuses a single terminal request.
 helper=ROOT/'tools/gui_study.py'
 def call(op,subject,sha='',ok=True):
  q=subprocess.run([sys.executable,'-B',str(helper),'--workspace',str(work),'--native',str(a.binary),'--operation',op,'--subject',subject,'--sha256',sha],capture_output=True,timeout=30)
  check((q.returncode==0)==ok);return q
 val=json.loads(call('validate','studies/frames.json').stdout);check(val['study_sha256']==digest(encode(specs['frames'])))
 before={str(p):p.read_bytes() for p in (work/'runs/frames').rglob('*') if p.is_file()}
 replay=call('run','studies/frames.json',val['study_sha256']);check(json.loads(replay.stdout.splitlines()[-1])['replayed']);check(before=={str(p):p.read_bytes() for p in (work/'runs/frames').rglob('*') if p.is_file()})
 saved=(work/'studies/frames.json').read_bytes();(work/'studies/frames.json').write_bytes(saved+b' ');q=call('run','studies/frames.json',val['study_sha256'],False);check(json.loads(q.stderr)['status']=='input_changed');(work/'studies/frames.json').write_bytes(saved)
 check(json.loads(call('read','frames').stdout)==json.loads((out/'frames.json').read_bytes()))
 # Two GUI-owned attempts for real completion and cooperative case-boundary cancel.
 for name in ['ui_run_strict','ui_cancel_strict','ui_run_sanitizer','ui_cancel_sanitizer']:
  spec=dict(schema='structural_sim_study_v1',request_id=name,failure_policy='stop',cases=[case('case'+str(i),'plate_shelf_patch') for i in range(32)])
  (work/'studies'/(name+'.json')).write_bytes(encode(spec))
 # Real delayed completion fixture: known bytes, ignored SIGTERM; controller must discard epoch1.
 (out/'delayed.py').write_text('import sys,time,signal,pathlib\nsignal.signal(signal.SIGTERM,lambda *_:None)\nargs=sys.argv;subject=args[args.index("--subject")+1];time.sleep(.15)\nsys.stdout.write((pathlib.Path(__file__).parent/(subject+".json")).read_text())\n')
 sources=[ROOT/'tests/study_controls_test.c',*[ROOT/('src/'+n) for n in ['viewport/view.c','inspection/entities.c','inspection/snapshot.c','render/geometry.c','render/physical.c','results/fields.c','results/study.c','desktop/async_process.c','desktop/study_controller.c','desktop/study_presentation.c','input/navigation.c','ui/shell.c']],(a.shared_root or ROOT/'../../shared')/'shape/external/cjson/cJSON.c',*[dep/f'core/{n}/src/{n}.c' for n in ['core_base','core_font','core_theme','core_viewport2d']],*[dep/'kit/kit_render/src'/n for n in ['kit_render.c','kit_render_command_validation.c','kit_render_backend_null.c','kit_render_backend_vk.c']],dep/'kit/kit_ui/src/kit_ui.c']
 sources += [ROOT/'src'/name for name in ['ui/controls.c','results/history.c','render/history.c','desktop/history_controls.c','beam_lab/ordinary_input.c','beam_lab/ordinary_paint.c','beam_lab/presets.c']]
 sources += [dep/'kit/kit_ui/src'/name for name in ['kit_ui_button.c','kit_ui_interaction.c','kit_ui_interaction_sdl.c','kit_ui_window_sdl.c']]
 includes=[(a.shared_root or ROOT/'../../shared')/'shape/external/cjson',*[dep/f'core/{n}/include' for n in ['core_base','core_font','core_theme','core_viewport2d']],dep/'kit/kit_render/include',dep/'kit/kit_ui/include'];flags=['-I'+str((a.shared_root or ROOT/'../../shared')/'core/core_structural/include'),'-std=c11','-Wall','-Wextra','-Werror','-Wno-deprecated-declarations','-DKIT_RENDER_ENABLE_VK_BACKEND=0',*['-I'+str(v) for v in includes],*subprocess.check_output(['pkg-config','--cflags','sdl2'],text=True).split()];libs=subprocess.check_output(['pkg-config','--libs','sdl2'],text=True).split()
 for name,extra in [('strict',[]),('sanitizer',['-fsanitize=address,undefined','-fno-omit-frame-pointer'])]:
  binary=out/name;subprocess.run(['/usr/bin/clang',*flags,*extra,*map(str,sources),*libs,'-Wl,-dead_strip','-lm','-o',str(binary)],check=True);subprocess.run([str(binary),str(out),str(a.binary.resolve()),str(helper),name],check=True)
 print(json.dumps(dict(checkpoint='SS5.8-9',host_checks=checks)))
if __name__=='__main__':main()
