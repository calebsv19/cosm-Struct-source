"""Actual native windows, scripted SDL input, raw worker/reader parity and restart.
Requires the documented spatial_examples workspace; no solving in playback.
"""
import json,subprocess,os,hashlib,sys,argparse
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--gui-dir',type=Path,required=True);p.add_argument('--workspace',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();r=a.output;r.mkdir(parents=True,exist_ok=False);(r/'logs').mkdir();gui=a.gui_dir;app=Path(__file__).resolve().parents[1];record=json.loads((gui/'gui_identity.json').read_bytes());assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==sha for p,sha in record['inputs'].items());env=dict(os.environ,VK_RENDERER_SHADER_ROOT=str(app/'build/gui-inputs/vk_renderer'));rows=[]
for name,options in [('frame',['--request-id','spatial_examples','--case-id','frame']),('cabinet',['--request-id','spatial_examples','--case-id','cabinet','--field','6']),('mixed',['--request-id','spatial_examples','--case-id','mixed','--field','12']),('history',['--request-id','spatial_history','--attempt-id','initial']),('overlay',['--scene-overlay','scene_result']),('cases',['--request-id','spatial_examples'])]:
 cmd=[str(gui/'structural_sim_gui'),'--spatial','--workspace',str(a.workspace),*options,'--frames','24','--spatial-proof','--readback',str(r/('native-'+name+'.json')),'--capture',str(r/('native-'+name+'.ppm'))]
 if name=='cabinet':cmd+=['--state-root',str(r/'camera-state')]
 with (r/'logs'/('native-'+name+'.log')).open('w') as log:subprocess.run(cmd,env=env,stdout=log,stderr=log,check=True,timeout=60)
 proof=json.loads((r/('native-'+name+'.json')).read_bytes());assert proof['orbit_events']>0 and proof['pan_events']>0 and proof['zoom_events']>0 and proof['pick_events']>0;assert proof['physical_time_advance'] is False
 args=[sys.executable,'-B',str(app/'tools/spatial_viewer.py'),'--workspace',str(a.workspace),*([x for x in options if x not in ['--field','6','12']])];bundle=json.loads(subprocess.check_output(args));expected=bundle['frames'][int(proof['frame_index'])];assert proof['frame']==expected,(name,'raw frame mismatch');assert proof['content_sha256']==bundle['content_sha256'];assert proof['provenance']==bundle['provenance']
 if proof.get('selected'):assert proof['selected'] in expected['points']
 if name=='history':assert proof['frame']['tick']==120 and proof['frame_events']>=3
 rows.append(dict(name=name,frame_index=proof['frame_index'],physical_time_advance=False,window_input=True,exact_raw_parity=True,bundle_sha256=bundle['content_sha256']))
 if name=='cabinet':
  cmd=[str(gui/'structural_sim_gui'),'--spatial','--workspace',str(a.workspace),'--request-id','spatial_examples','--case-id','cabinet','--frames','4','--state-root',str(r/'camera-state'),'--readback',str(r/'camera-restart.json')];subprocess.run(cmd,env=env,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,check=True,timeout=60);restart=json.loads((r/'camera-restart.json').read_bytes());assert all(restart[k]==proof[k] for k in ['target','scale','azimuth','elevation','selected']);rows.append(dict(name='camera_selection_restart',status='pass'))
(r/'native-proof.json').write_text(json.dumps(dict(status='pass',cases=rows,gui_binary_sha256=record['binary_sha256']),indent=2)+'\n');print('Native spatial windows/input/exact parity/restart PASS')
