"""SS7.1–3 headless/MCP operator identity, payload and refusal qualification."""
import argparse,copy,json,math,subprocess,sys,tempfile,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.native import NativeSession,identity
from ss4.contracts import Refusal
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();frozen=json.loads((ROOT/'config/ss7_foundation.json').read_text());checks=0

def check(value,message):
 global checks
 checks+=1;assert value,message

def solve(k,f):
 n=len(f);k=[list(k[i*n:(i+1)*n]) for i in range(n)];b=f.copy()
 for i in range(n):
  for j in range(i+1,n):
   r=k[j][i]/k[i][i]
   for s in range(i,n):k[j][s]-=r*k[i][s]
   b[j]-=r*b[i]
 u=[0]*n
 for i in range(n-1,-1,-1):u[i]=(b[i]-sum(k[i][j]*u[j] for j in range(i+1,n)))/k[i][i]
 return u

check(frozen['schema']=='structural_sim_ss7_foundation_contract_v1' and frozen['contract_id']=='SS7_frame_operator_foundation_v1','Frozen contract schema');check(frozen['coordinates']['maximum']==896 and frozen['budgets']['scaled_operator_minimum_pivot']==1e-10,'Frozen coordinate/pivot limits');check(identity(a.binary)['core_version']==frozen['core_version'],'Frozen core identity');check(frozen['physical_time_advance'] is False and frozen['ss7_qualified'] is False,'Foundation only')
with tempfile.TemporaryDirectory(prefix='ss7-inspection-') as name:
 root=Path(name);model=json.loads((ROOT/'examples/cantilever_nodal.json').read_text());(root/'model.json').write_text(json.dumps(model))
 cli=json.loads(subprocess.check_output([str(a.binary),'--input-root',str(root),'frame-operators','model.json']))
 with NativeSession(a.binary,root) as s:
  before=s.call('session_state',{});base=s.call('frame_operators',dict(path='model.json'));check(cli==base,'CLI/native dispatcher exact parity');check(s.call('session_state',{})==before,'Inspection preserves empty session')
  raw=s.solve(root/'model.json');state=s.call('session_state',{});saved=s.call('read_result',dict(expected_revision=s.revision))
  payload=[dict(id='payload',node='b',mass_kg=5,inertia_kg_m2=2)]
  loaded=s.call('frame_operators',dict(path='model.json',masses=payload));check(loaded['attached_mass_kg']==5,'Explicit payload kg');check(math.isclose(loaded['reduced_mass'][0]-base['reduced_mass'][0],5),'Payload translational M');check(math.isclose(loaded['reduced_mass'][8]-base['reduced_mass'][8],2),'Payload rotary I')
  check(s.call('session_state',{})==state and s.call('read_result',dict(expected_revision=s.revision))==saved,'Accepted static state/result unchanged')
  for bad in [[dict(payload[0],mass_kg=-1)],[dict(payload[0],node='missing')],[payload[0],payload[0]],[dict(payload[0],inertia_kg_m2=True)],[dict(payload[0],surprise=1)],{},[dict(payload[0],mass_kg=0,inertia_kg_m2=0)]]:
   try:s.call('frame_operators',dict(path='model.json',masses=bad))
   except Refusal:check(True,'Invalid inertia refused')
   else:raise AssertionError('Invalid inertia admitted')
  check(s.call('read_result',dict(expected_revision=s.revision))==saved,'Refusals preserve static state')
  huge=copy.deepcopy(model);huge['nodes']=[dict(id='node%03d'%i,x_m=i,y_m=0) for i in range(128)];huge['supports']=[dict(id='support%03d'%i,node='node%03d'%i,dof_mask=3) for i in range(128)];huge['loads']=[];huge['members']=[dict(model['members'][0],id='member%03d'%i,node_a='node000',node_b='node001',release_a=True,release_b=True) for i in range(256)]
  (root/'huge.json').write_text(json.dumps(huge));big=s.call('frame_operators',dict(path='huge.json'));check(big['coordinates']==896 and big['released_coordinates']==512,'Maximum coordinate fixture');check(not big['matrices_included'] and 'mass' not in big and len(big['order'])==896,'Bounded summary above96 coordinates');check(big['scratch_estimate_bytes']<=frozen['budgets']['estimated_peak_operator_bytes'],'Operator budget')
  # Compare uncondensed dynamic static equilibrium to accepted static recovery.
  release=copy.deepcopy(model);release['members'][0]['release_b']=True;(root/'release.json').write_text(json.dumps(release));op=s.call('frame_operators',dict(path='release.json'));ref=s.solve(root/'release.json');u=solve(op['reduced_stiffness'],op['reduced_force']);full=[u[v['free_index']] if v['free_index']>=0 else 0 for v in op['order']]
  check(op['released_coordinates']==1 and op['coordinates']==7,'Independent released coordinate')
  check(math.isclose(full[4],ref['nodes'][1]['uy_m'],rel_tol=1e-8,abs_tol=1e-12),'Released equilibrium static parity')
  reordered=copy.deepcopy(release);reordered['nodes'].reverse();(root/'reorder.json').write_text(json.dumps(reordered));check(s.call('frame_operators',dict(path='reorder.json'))==op,'Stable order under authored permutation')
 # Actual native MCP discovery/call uses the same C dispatcher.
 requests=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='SS7',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list'),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='frame_operators',arguments=dict(path='model.json',masses=payload)))]
 r=subprocess.run([str(a.binary),'--input-root',str(root),'mcp-stdio'],input=''.join(json.dumps(x)+'\n' for x in requests),capture_output=True,text=True,check=True);replies=[json.loads(x) for x in r.stdout.splitlines()];tool=next(x for x in replies[1]['result']['tools'] if x['name']=='frame_operators');check(tool['annotations']['readOnlyHint'],'Read-only MCP discovery');check(replies[2]['result']['structuredContent']==loaded,'MCP exact copied operator parity')
 for fixture in ['membrane_tension.json','plate_shelf_patch.json']:
  (root/'panel.json').write_bytes((ROOT/'examples'/fixture).read_bytes());r=subprocess.run([str(a.binary),'--input-root',str(root),'frame-operators','panel.json'],capture_output=True,text=True);check(r.returncode!=0 and json.loads(r.stderr)['status']=='unsupported','Panel dynamics unavailable')
check(identity(a.binary)['core_version']==frozen['core_version'],'Final identity');a.output.parent.mkdir(parents=True,exist_ok=True)
with a.output.open('x') as f:json.dump(dict(scope='SS7.1–SS7.3',status='pass',checks=checks,ss7_qualified=False,physical_time_advance=False,native=identity(a.binary),contract=frozen,contract_sha256=hashlib.sha256((ROOT/'config/ss7_foundation.json').read_bytes()).hexdigest(),test_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()),f,indent=2);f.write('\n')
print('SS7 foundation: ',checks,'headless/MCP checks pass')
