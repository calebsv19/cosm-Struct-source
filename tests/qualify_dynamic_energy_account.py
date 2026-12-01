from pathlib import Path
import argparse,json,hashlib,subprocess,os,sys,math
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser(description='Independent accepted-tick dynamic energy account and matched-object parity')
p.add_argument('--probes',type=Path,required=True,help='JSON map: baseline/adopted/base/units/physical to explicit native probe paths')
p.add_argument('--out',type=Path,required=True)
a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False);probes=json.loads(a.probes.read_text());assert set(probes)=={'baseline','adopted','base','units','physical'}
S=ROOT;R=a.out;env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}
import portal_convergence_reference as ref
contract=json.loads((S/'tests/portal_forcing_contract.json').read_text());t=contract['tolerances'];counts=[3,2,3];u=ref.equilibrium(counts,300);_,_,K=ref.evaluate(counts,u);M=ref.mass(counts);omega,phi,_=ref.first_mode(K,M,ref.free_indices(counts));amplitude=[x*2e-7 if i in ref.free_indices(counts) else 0 for i,x in enumerate(ref.multiply(K,phi))];data=' '.join(map(str,amplitude));results=[]
# The original16 gate already covers forcing frequencies/refinement. This
# complementary account observer adds six full-tick regimes and exact variants.
configs=[('forced',.0005,8,omega,.5,0),('forced-fine',.00025,8,omega,.5,0),('forced-coarse',.001,8,omega,.5,0),('undamped',.0005,0,omega,.5,0),('free',.0005,0,0,0,1),('decay',.0005,8,0,0,1),('tiny',.0005,8,omega,.5,0)]
for name,dt,alpha,w,cut,release in configs:
 amp=[x*(.001 if name=='tiny' else 1) for x in amplitude];payload=' '.join(map(str,amp));variants={};baseline=None;maximum={'kinetic':0.,'damping':0.,'external':0.,'reconstruction':0.};checks=0
 for label in ['baseline','adopted','base','units','physical']:
  probe=Path(probes[label]);cmd=[probe,dt,alpha,round(1/dt),w,cut,release];q=subprocess.run(list(map(str,cmd)),input=payload,capture_output=True,text=True,env=env,timeout=180);assert q.returncode==0,(name,label,q.stderr[-500:]);frames=json.loads(q.stdout);digest=hashlib.sha256(q.stdout.encode()).hexdigest();variants[label]=digest
  if baseline is None:baseline=digest
  else:assert digest==baseline,(name,label,'exact all-tick account drift')
  if label!='physical':continue
  rows=frames['frames'];initial=rows[0]['initial_internal_work_j'];D=W=0.;previous=None
  for entry in rows:
   f=entry['mechanical'];v=f['velocity'];kinetic=ref.quadratic(M,v)/2
   if previous:
    p=previous['mechanical'];mid=[(a+b)/2 for a,b in zip(p['velocity'],v)];D+=dt*alpha*ref.quadratic(M,mid);W+=sum(.5*(a+b)*(x-y) for a,b,x,y in zip(p['applied'],f['applied'],f['displacement'],p['displacement']))
   for key,x,y in [('kinetic',f['kinetic_j'],kinetic),('damping',f['damping_work_j'],D),('external',f['external_work_j'],W)]:
    bound=1e-12+1e-8*abs(y);assert abs(x-y)<=bound,(name,key,x,y);maximum[key]=max(maximum[key],abs(x-y));checks+=1
   terms=[entry['internal_work_j'],entry['initial_internal_work_j'],f['kinetic_j'],f['damping_work_j'],f['external_work_j']];r=terms[0]-terms[1]+terms[2]+terms[3]-terms[4];bound=64*sys.float_info.epsilon*max(sum(map(abs,terms)),sys.float_info.min);assert abs(f['energy_balance_j']-r)<=bound;assert entry['initial_internal_work_j']==initial;maximum['reconstruction']=max(maximum['reconstruction'],abs(f['energy_balance_j']-r));checks+=2;previous=entry
  results.append(dict(case=name,ticks=len(rows)-1,checks=checks,maximum_errors=maximum,variants=variants,exact_all_tick_parity=True))
(R/'results.json').write_text(json.dumps(dict(passed=True,cases=results,contract_tolerances=t,scope='full accepted-tick actual portal K/D/W from independent matrix/endpoint observer; six regimes plus tiny signal; no relaxed native guard or new physical model'),indent=2));print('All-tick energy observer PASS',sum(x['checks'] for x in results))
