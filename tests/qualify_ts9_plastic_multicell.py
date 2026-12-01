"""Two distinct native-produced cell temperatures map to two free beam elements."""
import argparse,sys,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import decode,encode,digest
from ss4.storage import Workspace
from ss9.thermal_source import ThermalValidator,THERMAL_LIMIT
from ss9.plastic_contract import SCHEMA
from ss9.plastic_history import run
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--thermal-native',type=Path,required=True);p.add_argument('--seed',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True);scenario=decode((a.seed/'thermal-scenario.json').read_bytes());scenario['layers'][0]['thickness_m']=.5;other=dict(scenario['layers'][0],id='second',initial_k=310);scenario['layers'].append(other)
for phase in scenario['power_schedule']:phase['power_w'].append(0)
owner=ThermalValidator(a.thermal_native)
try:
 owner.call('inspect',{});owner.call('replace',dict(scenario=scenario));owner.call('step',dict(steps=60));owner.call('result_export',dict(path=str(a.output.resolve()/'thermal.json')))
finally:owner.close()
thermal=(a.output/'thermal.json').read_bytes();trace=decode(thermal,THERMAL_LIMIT)['payload']['trace'];assert trace['samples'][0][0]!=trace['samples'][0][1]
template=decode((a.seed/'free-template.json').read_bytes());template['model']['length_m']=[.5,.5];template['model']['fixed']=[True]*3+[False]*6;raw=encode(template);(a.output/'template.json').write_bytes(raw)
spec=decode((a.seed/'free.json').read_bytes());spec.update(request_id='two-cells',model_path='template.json',model_sha256=digest(raw),result_path='thermal.json',result_sha256=digest(thermal),engine=trace['engine'],scenario_digest_fnv1a64=trace['scenario_digest_fnv1a64'],cells=trace['spatial']['cells'])
for step in spec['steps']:step.update(load=[0]*9,displacement=[0]*9)
(a.output/'mapping.json').write_bytes(encode(spec));result=run(Workspace(a.output),a.binary,a.thermal_native,'mapping.json');checks=0
for i,frame in enumerate(result['frames']):
 temperatures=[float.fromhex(x) for x in trace['samples'][i][:2]];expected=12e-6*sum(t-293.15 for t in temperatures)/2;assert abs(frame['displacement'][-3]-expected)<1e-10;checks+=1
 for p in frame['points']:
  assert p['temperature_k']==temperatures[p['section']//2] and abs(p['stress_pa'])<.2 and p['accumulated_plastic_strain']==0;checks+=1
report=dict(status='passed',checks=checks,elements=2,source_sha256=digest(thermal),scope='Distinct along-member temperatures; both Gauss sections and all fibers match each mapped cell; independent total free expansion');(a.output/'result.json').write_bytes(encode(report));print(json.dumps(report))
