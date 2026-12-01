"""Native/MCP section-cut parity, immutable authoring and malformed admission."""
import argparse,copy,json,sys,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import Refusal,encode,decode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);checks=0

def check(v):
 global checks
 checks+=1;assert v
scene=json.loads((ROOT/'examples/beam_separation.json').read_text());path='experiments/cut.json'
app.execute('author_experiment',dict(path=path,scene=scene,request_id='cut'))
def run(history):return app.execute('run_softening_beam_experiment',dict(path=path,history=history))['frames']
rows=run([0,.0005,.001,0,'release']);cut=rows[2];check(cut['separated'] and cut['connected_components']==2 and cut['moment_nm']==0);check(cut==rows[3]==rows[4]);check(len(cut['components'])==2);check(cut['separation_source']==scene['separation']['source']);check(abs(cut['peak_damage']-.9)<1e-12);check(cut['separation_dissipation_j']>0)
check(abs(cut['internal_work_j']-sum(cut[k] for k in ['elastic_energy_j','hardening_energy_j','plastic_dissipation_j','damage_dissipation_j','separation_dissipation_j']))<1e-10)
single=run([.001])[0];check(abs(single['separation_sag_m']-cut['separation_sag_m'])<1e-15);check(abs(single['separation_dissipation_j']-cut['separation_dissipation_j'])<1e-10)
for bad in [dict(critical_damage=0),dict(critical_damage=1),dict(location_fraction=.4),dict(source=''),dict(notes=''),dict(extra=1)]:
 s=copy.deepcopy(scene);s['separation'].update(bad)
 try:app.execute('author_experiment',dict(path='experiments/bad.json',scene=s,request_id='bad'));raise AssertionError('accepted malformed cut')
 except Refusal:checks+=1
check(not(a.output/'experiments/bad.json').exists())
args=dict(path=path,history=[0,.0005,.001,0,'release']);expected=app.execute('run_softening_beam_experiment',args)
messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='cut',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/call',params=dict(name='run_softening_beam_experiment',arguments=args))]
p=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(p.returncode==0);responses=[decode(x) for x in p.stdout.splitlines()];check(responses[-1]['result']['structuredContent']==expected)
report=dict(status='passed',checks=checks,event=cut);(a.output/'qualification.json').write_text(json.dumps(report,indent=2));print('PASS separation JSON/MCP',checks)
