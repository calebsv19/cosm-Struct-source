"""Create bounded real-worker frame/membrane/plate saved playback fixtures."""
import argparse,json,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode
from ss4.storage import Workspace
from ss7.inspection import history
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--workspace',type=Path,required=True);a=p.parse_args();a.workspace.mkdir(parents=True,exist_ok=False);(a.workspace/'examples').mkdir();ws=Workspace(a.workspace)
for kind,example in [('frame','dynamic_cantilever_nodal_base.json'),('membrane','dynamic_membrane_tension_base.json'),('plate','dynamic_plate_shelf_patch_base.json')]:
 request=json.loads((ROOT/'examples'/example).read_bytes());request['request_id']='playback_'+kind;request['config']['steps']=80;request['sample_every']=4;request['segment_steps']=16;model=ROOT/request['model_path'];(a.workspace/request['model_path']).write_bytes(model.read_bytes());path=kind+'.json';(a.workspace/path).write_bytes(encode(request));subprocess.run([str(a.binary.parent/'structural_sim_worker'),'--workspace',str(a.workspace),'--dynamic',path],stdout=subprocess.DEVNULL,check=True);(a.workspace/(kind+'-history.json')).write_bytes(encode(history(ws,request['request_id'],'initial')));print('Playback fixture',kind,'PASS',flush=True)
