"""V2 consistency refusals and exact legacy readback, without a native solver."""
import argparse,copy,json,sys,tempfile,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode,decode,Refusal
from ss4.storage import Workspace
from ss4.elastic_vibration_experiments import read,seal

def main():
 p=argparse.ArgumentParser()
 for n in ['current','legacy','out']:p.add_argument('--'+n,type=Path,required=True)
 a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False);new=decode(a.current.read_bytes());oldbytes=a.legacy.read_bytes();assert read(Workspace(a.legacy.parents[1]),a.legacy.stem)['schema']=='structural_sim_elastic_vibration_result_v1';assert a.legacy.read_bytes()==oldbytes
 with tempfile.TemporaryDirectory(dir=a.out) as tmp:
  ws=Workspace(Path(tmp));folder=Path(tmp)/'elastic_vibration_runs';folder.mkdir();rid=new['request_id'];target=folder/(rid+'.json');target.write_bytes(encode(new));assert read(ws,rid)==new
  controls=[('meaning',lambda x:x['energy_account'].update(reference='elastic_energy')),
   ('work',lambda x:x['samples'][1].update(external_work_j=x['samples'][1]['external_work_j']+1)),
   ('kinetic',lambda x:x['samples'][1].update(kinetic_j=x['samples'][1]['kinetic_j']+1)),
   ('damping',lambda x:x['samples'][1].update(damping_work_j=x['samples'][1]['damping_work_j']+1)),
   ('internal',lambda x:x['samples'][1].update(internal_work_j=x['samples'][1]['internal_work_j']+1)),
   ('reference',lambda x:x['samples'][1].update(initial_internal_work_j=0)),
   ('missing-term',lambda x:x['samples'][1].pop('internal_work_j')),
   ('typed-term',lambda x:x['samples'][1].update(kinetic_j=True)),
   ('clock',lambda x:x['samples'][1].update(time_s=999)),
   ('order',lambda x:x['samples'].__setitem__(2,copy.deepcopy(x['samples'][1]))),
   ('count',lambda x:x['summary'].update(energy_account_accepted_states=0)),
   ('missing-initial',lambda x:x.pop('held_equilibrium'))]
  verdicts=[]
  for label,mutate in controls:
   candidate=copy.deepcopy(new);candidate.pop('content_sha256');mutate(candidate);target.write_bytes(encode(seal(candidate)))
   try:read(ws,rid);raise AssertionError('admitted '+label)
   except Refusal as e:assert e.status=='corrupt_result';verdicts.append(dict(label=label,status=e.status,reason=e.message,rehash=True))
  # A coordinated self-consistent rewrite is not authentication or a solver oracle.
  candidate=copy.deepcopy(new);candidate.pop('content_sha256');candidate['samples'][1]['kinetic_j']+=1;candidate['samples'][1]['energy_balance_j']+=1;target.write_bytes(encode(seal(candidate)));assert read(ws,rid)['samples'][1]['kinetic_j']!=new['samples'][1]['kinetic_j']
  target.write_bytes(encode(new));assert read(ws,rid)==new
 assert a.legacy.read_bytes()==oldbytes
 (a.out/'results.json').write_bytes(encode(dict(passed=True,controls=verdicts,legacy_bytes_unchanged=True,v2_restore=True,coordinated_rewrite_not_authenticated=True,solver_used=False)))
 print('Dynamic readback PASS',len(verdicts),'rehashed controls and v1 compatibility')
if __name__=='__main__':main()
