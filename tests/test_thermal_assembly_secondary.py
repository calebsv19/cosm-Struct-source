"""CP4.11 independently inspect frozen bindings; no solvers or source mutation."""
import argparse,copy,hashlib,json,sys,math
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import Refusal,encode,decode
from ss4.storage import Workspace
from ss9.assembly_reader import read
from ss9.assembly_contract import specification
p=argparse.ArgumentParser();p.add_argument('--studies',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();ws=Workspace(a.studies);checks=0;studies=[];max_echo_ulp=0;max_echo_k=0
def check(v,why):
 global checks
 checks+=1;assert v,why
before={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in a.studies.rglob('*') if p.is_file()}
for folder in sorted((a.studies/'thermal_runs').iterdir()):
 if not folder.is_dir():continue
 saved=read(ws,folder.name);model=decode((a.studies/saved['model_path']).read_bytes());ids={m['id'] for m in model['members']};node_ids={n['id'] for n in model['nodes']};spec=decode((folder/'request.json').read_bytes());classes={r['member']:r for r in saved['member_classification']};check(set(classes)=={m['id'] for m in decode((folder/'template.json').read_bytes())['members']},'parent identity')
 mapping={x['member']:x for x in saved['mapping']};traces={s['id']:decode((folder/('source-'+s['id']+'.json')).read_bytes(),16*1024*1024)['payload']['trace'] for s in spec['sources']}
 for snapshot,entry in zip(saved['snapshots'],saved['receipt']['cases']):
  check(snapshot['physical_time_advance'] is False,'no physical clock');check({n['id'] for n in snapshot['result']['nodes']}==node_ids,'complete node identities');check(len(snapshot['result']['nodes'])==len(node_ids),'unique result nodes')
  thermal={x['member']:x for x in decode((folder/entry['thermal_path']).read_bytes())['members']};check(set(thermal)==ids,'complete native codec')
  local={x['source_id']:x['sample'] for x in snapshot['sources']}
  for member in snapshot['result']['members']:
   id_=member['id'];row=mapping.get(id_)
   if row:
    t=float.fromhex(traces[row['source_id']]['samples'][local[row['source_id']]][row['source_cell_index']]);check(thermal[id_]['temperature_k']==t,'bit-exact source-to-native-input Kelvin');error=abs(member['temperature_k']-t);ulp=error/math.ulp(t);max_echo_ulp=max(max_echo_ulp,ulp);max_echo_k=max(max_echo_k,error);check(ulp<=2,'native JSON echo within cJSON binary64 formatting bound')
    check(member['stress_free_temperature_k']==row['stress_free_temperature_k'],'explicit Tref');check(member['expansion_per_k']==row['expansion_per_k'],'explicit alpha');e=row['expansion_per_k']*(t-row['stress_free_temperature_k']);check(abs(member['thermal_strain']-e)<=1e-15,'native eigenstrain binding')
   else:
    check(member['thermal_strain']==0,'neutral eigenstrain');check(all(k not in member for k in ['temperature_k','stress_free_temperature_k','expansion_per_k']),'no fabricated neutral observation')
  check(all(abs(x)<1e-3 for x in snapshot['result']['force_balance_n']),'bounded retained force balance')
 studies.append(dict(request_id=folder.name,cases=len(saved['snapshots']),members=len(ids)))
 # Direct backend schema must refuse unhashable/empty/typed source selectors.
 for source in [[],{},None,False,0,'']:
  bad=copy.deepcopy(spec);next(x for x in bad['members'] if x['mode']=='mapped')['source']=source
  try:specification(bad)
  except Refusal:check(True,'structured malformed source refusal')
  else:raise AssertionError('malformed source accepted')
check(all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in before.items()),'all frozen input files preserved')
a.output.write_bytes(encode(dict(status='passed',checks=checks,studies=studies,max_native_json_temperature_echo_ulp=max_echo_ulp,max_native_json_temperature_echo_error_k=max_echo_k,source_to_input_bit_exact=True,executables_used=False,scope='Independent retained identity/time/temperature/neutral-codec assertions and structured schema refusal; numerical formulation is covered by the matched physical corpus')));print('CP4.11 frozen semantic audit PASS',checks)
