"""Exact physical differential against an independently captured pre-change binary."""
import argparse,json,subprocess,hashlib
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--baseline',required=True);p.add_argument('--binary',required=True);p.add_argument('--output',required=True);a=p.parse_args();root=Path(__file__).resolve().parents[1]
def command(binary,name,path):return json.loads(subprocess.check_output([binary,'--input-root',str(root),name,'examples/'+path]))
def strip(value):
 if isinstance(value,dict):return {k:strip(v) for k,v in value.items() if k not in ('core_version','scratch_bytes','scratch_estimate_bytes')}
 if isinstance(value,list):return [strip(x) for x in value]
 return value
static=['cantilever_nodal.json','elastic_gravity_frame.json','uniform_supported_span.json','membrane_tension.json','membrane_two_panel.json','plate_cantilever.json']
static=[x for x in static if (root/'examples'/x).exists()];rows=[]
for path in static+['spatial_cantilever_static.json','spatial_shell_plate_static.json','spatial_shell_corner_static.json','spatial_frame_shell_shelf_static.json']:
 name='spatial-solve' if path.startswith('spatial') else 'solve-static';old=strip(command(a.baseline,name,path));new=strip(command(a.binary,name,path));assert old==new,path;rows.append(path)
def trajectory(binary,path):
 packets=[dict(id=1,command='dynamic_open',arguments=dict(path='examples/'+path,expected_tick=0,period=dict(numerator=1,denominator=10000),steps=64)),dict(id=2,command='dynamic_advance',arguments=dict(expected_tick=0,ticks=64)),dict(id=3,command='dynamic_read',arguments=dict(expected_tick=64,forces=True,inspection=True))];out=subprocess.check_output([binary,'--input-root',str(root),'agent-stdio'],input=''.join(json.dumps(x)+'\n' for x in packets).encode());replies=[json.loads(x) for x in out.splitlines()];assert all(x['ok'] for x in replies),replies;return strip(replies[-1]['result'])
for path in ['cantilever_nodal.json','membrane_tension.json','dynamic_plate_model.json']:
 assert trajectory(a.baseline,path)==trajectory(a.binary,path),path;rows.append('trajectory:'+path)
Path(a.output).write_text(json.dumps(dict(status='pass',cases=rows,baseline_sha256=hashlib.sha256(Path(a.baseline).read_bytes()).hexdigest(),binary_sha256=hashlib.sha256(Path(a.binary).read_bytes()).hexdigest()),indent=2)+'\n');print('Exact prior physical parity:',len(rows),'cases PASS')
