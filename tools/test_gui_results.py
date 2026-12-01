"""Contained SS5.6-7 accepted-field fixtures and actual strict/sanitizer UI modules.
Generated study inputs/results stay under --output; reader proof never runs a solver.
"""
import argparse,copy,json,subprocess,sys
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode,digest
from ss4.engine import run_study
from ss4.storage import Workspace
from ss4.inspection import inspection_bundle

def main():
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--binary',type=Path,required=True);a=p.parse_args();out=a.output.resolve();out.mkdir(parents=True,exist_ok=True);dep=ROOT/'build/gui-inputs';work=out/'workspace';(work/'models').mkdir(parents=True,exist_ok=True);ws=Workspace(work)
 names=['cantilever_nodal','uniform_supported_span','elastic_gravity_frame','membrane_tension','membrane_shear','membrane_orthotropic','membrane_two_panel','plate_2d','plate_shelf_patch','plate_orthotropic']
 fixtures={name:json.loads((ROOT/'examples'/(name+'.json')).read_bytes()) for name in names}
 pair=copy.deepcopy(fixtures['plate_2d']);pair['gravity_m_s2']=[0,0,0];pair['nodes']=[dict(id=id_,x_m=x,y_m=y) for id_,x,y in [('a',0,0),('b',1,0),('c',1,1),('d',0,1),('e',1,0),('f',2,0),('g',2,1),('h',1,1)]]
 pair['panels'][0].update(id='left',nodes=['a','b','c','d'],divisions_x=3,divisions_y=4);p2=copy.deepcopy(pair['panels'][0]);p2.update(id='right',nodes=['e','f','g','h']);pair['panels'].append(p2)
 pair['regions']=[dict(id='root',panel='left',edge=3,start=0,end=1),dict(id='left_join',panel='left',edge=1,start=0,end=1),dict(id='right_join',panel='right',edge=3,start=0,end=1)];pair['region_supports']=[dict(id='root_support',region='root',dof_mask=56)];pair['loads']=[dict(id='pressure_left',target='left',kind='pressure',components=[0]*6,pressure_pa=-100),dict(id='pressure_right',target='right',kind='pressure',components=[0]*6,pressure_pa=-100)];pair['attachments']=[dict(id='join',region_a='left_join',region_b='right_join',kind='rigid',dof_mask=56,stiffness=[0]*3)]
 fixtures['plate_rigid_attachment']=copy.deepcopy(pair);pair['attachments'][0].update(kind='elastic',stiffness=[1e6,1e4,1e4],force_limits=[10,10,10]);fixtures['plate_elastic_attachment']=copy.deepcopy(pair)
 ref=copy.deepcopy(fixtures['plate_rigid_attachment']);ref['region_supports'][0]['reference']=True
 for region in ref['regions']:region['rigid']=True
 ref['loads']=[dict(id='tip',target='right_join',kind='region_resultant',components=[0,0,0,-100,0,50],pressure_pa=0)];ref['panels'][1]['displacement_reference_region']='right_join';fixtures['plate_reference_attachment']=ref;names=list(fixtures)
 for name in names:
  raw=encode(fixtures[name]);(work/'models'/ (name+'.json')).write_bytes(raw);spec=dict(schema='structural_sim_study_v1',request_id=name,failure_policy='stop',cases=[dict(id='one',model_path='models/'+name+'.json',model_sha256=digest(raw),load_factor=1)])
  if not (work/"runs"/name/"READY").exists():run_study(ws,a.binary.resolve(),encode(spec))
  with patch('ss4.native.NativeSession',side_effect=AssertionError('reader invoked solver')):bundle=inspection_bundle(ws,name,'one')
  assert bundle['case_status']=='ok';(out/(name+'.inspection.json')).write_bytes(encode(bundle))
 sources=[ROOT/'tests/results_view_test.c',*[ROOT/('src/'+n) for n in ['viewport/view.c','inspection/entities.c','inspection/snapshot.c','render/geometry.c','render/physical.c','results/fields.c','results/study.c','input/navigation.c','ui/shell.c']],ROOT/'../../shared/shape/external/cjson/cJSON.c',*[dep/f'core/{n}/src/{n}.c' for n in ['core_base','core_font','core_theme','core_viewport2d']],*[dep/'kit/kit_render/src'/n for n in ['kit_render.c','kit_render_command_validation.c','kit_render_backend_null.c','kit_render_backend_vk.c']],dep/'kit/kit_ui/src/kit_ui.c']
 includes=[ROOT/'../../shared/shape/external/cjson',*[dep/f'core/{n}/include' for n in ['core_base','core_font','core_theme','core_viewport2d']],dep/'kit/kit_render/include',dep/'kit/kit_ui/include'];flags=['-std=c11','-Wall','-Wextra','-Werror','-Wno-deprecated-declarations','-DKIT_RENDER_ENABLE_VK_BACKEND=0',*['-I'+str(v) for v in includes],*subprocess.check_output(['pkg-config','--cflags','sdl2'],text=True).split()];libs=subprocess.check_output(['pkg-config','--libs','sdl2'],text=True).split()
 for name,extra in [('strict',[]),('sanitizer',['-fsanitize=address,undefined','-fno-omit-frame-pointer'])]:
  binary=out/name;subprocess.run(['/usr/bin/clang',*flags,*extra,*map(str,sources),*libs,'-lm','-o',str(binary)],check=True);subprocess.run([str(binary),str(out)],check=True)
 print(json.dumps(dict(checkpoint='SS5.6-7',frozen_cases=len(names),reader_solver_disabled=True)))
if __name__=='__main__':main()
