"""Agent-authored end-to-end examples using existing command and scene owners.
This explicit demo writes only its selected workspace. It never edits source scenes.
"""
import copy,shutil
from pathlib import Path
from ss4.contracts import encode,decode,digest,require
from ss4.dispatch import Workbench

def create(root,binary):
 root=Path(root);root.mkdir(parents=True,exist_ok=False);app=Path(__file__).resolve().parents[2];ws=Workbench(root,binary);cases=[]
 def model(name,m):
  raw=encode(m);(root/(name+'.json')).write_bytes(raw);cases.append(dict(id=name,model_path=name+'.json',model_sha256=digest(raw),load_factor=1));return raw
 frame=decode((app/'examples/spatial_cantilever_static.json').read_bytes());model('frame',frame)
 cabinet=decode((app/'examples/spatial_three_panel_cabinet_static.json').read_bytes());model('cabinet',cabinet)
 thick=copy.deepcopy(cabinet)
 for p in thick['panels']:p['thickness_m']*=1.5
 model('cabinet_thick',thick);grain=copy.deepcopy(cabinet)
 for p in grain['panels']:
  if p['id'].startswith('shelf'):p['material_angle_rad']=1.5707963267948966
 model('cabinet_grain90',grain);double=copy.deepcopy(cabinet)
 for load in double['loads']:load['values']=[2*x for x in load['values']]
 model('cabinet_double_load',double)
 joint=decode((app/'examples/spatial_elastic_joint_static.json').read_bytes());model('joint',joint);soft=copy.deepcopy(joint)
 for c in soft['connections']:c['stiffness']=[x/10 for x in c['stiffness']]
 model('joint_soft',soft)
 mixed=decode((app/'examples/spatial_frame_shell_shelf_static.json').read_bytes());model('mixed',mixed)
 fixture=app/'tests/fixtures/ss8_scene';shutil.copytree(fixture/'package',root/'scene');selection=decode((fixture/'selection.json').read_bytes());selection['package_path']='scene';(root/'selection.json').write_bytes(encode(selection));imported=ws.execute('import_scene',dict(path='selection.json',request_id='scene'));cases.append(dict(id='scene',model_path=imported['model_path'],model_sha256=imported['receipt']['model_sha256'],load_factor=1))
 study=dict(schema='structural_sim_study_v1',request_id='spatial_examples',failure_policy='stop',cases=cases);(root/'study.json').write_bytes(encode(study));result=ws.execute('run_study',dict(path='study.json'));require(result['status']=='completed','Spatial examples did not all solve')
 overlay=dict(schema='structural_sim_scene_overlay_request_v1',request_id='scene_result',import_id='scene',kind='static',run_id='spatial_examples',case_id='scene',magnification=100);(root/'overlay.json').write_bytes(encode(overlay));ws.execute('map_scene_result',dict(path='overlay.json'))
 # Existing spatial mixed dynamics model is deliberately small and already admitted.
 dynamic_model=decode((app/'examples/spatial_cantilever_static.json').read_bytes());raw=encode(dynamic_model);(root/'dynamic-model.json').write_bytes(raw);dynamic=dict(schema='structural_sim_dynamic_run_v1',request_id='spatial_history',model_path='dynamic-model.json',model_sha256=digest(raw),config=dict(spatial=True,period=dict(numerator=1,denominator=10000),steps=128,history=dict(knots=[dict(time_s=0,value=0),dict(time_s=.01,value=1)],interpolation='smooth',outside='hold'),damping=dict(alpha_m=.1,beta_k=1e-6)),sample_every=8,segment_steps=8);(root/'dynamic.json').write_bytes(encode(dynamic));require(ws.execute('run_dynamic',dict(path='dynamic.json'))['status']=='completed','Spatial history failed');return dict(study='spatial_examples',history='spatial_history',overlay='scene_result',workspace=str(root))
