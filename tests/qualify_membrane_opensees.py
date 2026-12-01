"""Executable matched Q4 qualification. Optional OpenSees/NumPy, never runtime imports."""
import argparse,hashlib,importlib.metadata,json,subprocess,tempfile,time
from pathlib import Path
import numpy as np
import openseespymac as ops
from membrane_qualification_models import discrete_cases
from membrane_opensees_reference import solve

def main():
 p=argparse.ArgumentParser();p.add_argument('--binary',required=True);p.add_argument('--output',required=True);a=p.parse_args();assert ops.version()=='3.8.0';assert importlib.metadata.version('openseespymac')=='3.8.0.0';cases=[];comparisons=0;worst=0;outputs=Path(a.output).parent/"opensees_cases";outputs.mkdir(exist_ok=True)
 def compare(actual,expected,floor):
  nonlocal comparisons,worst
  actual=np.asarray(actual);expected=np.asarray(expected);assert actual.shape==expected.shape;delta=np.abs(actual-expected);budget=floor+1e-6*np.abs(expected);ratio=delta/budget;worst=max(worst,float(np.max(ratio)));comparisons+=actual.size;assert np.all(delta<=budget),(float(np.max(delta)),float(np.max(ratio)))
 with tempfile.TemporaryDirectory(prefix='membrane-opensees-') as temp:
  file=Path(temp)/'model.json'
  for name,m in discrete_cases():
   raw=json.dumps(m,sort_keys=True).encode();file.write_bytes(raw);start=time.monotonic();proc=subprocess.run([a.binary,'--input-root',temp,'solve-static',str(file)],capture_output=True,text=True);assert proc.returncode==0,(name,proc.stderr);r=json.loads(proc.stdout);ref=solve(m)
   compare([[n['ux_m'],n['uy_m']] for n in r['nodes']],ref['u'],1e-10)
   for i,(stress,strain) in enumerate(ref['fields']):
    compare([p['stress_sx_sy_txy_pa'] for p in r['cells'][i]['points']],stress,1e-2);compare([p['strain_ex_ey_gamma_xy'] for p in r['cells'][i]['points']],strain,1e-12)
   compare([sum(v['fx_n'] for v in r['reactions']),sum(v['fy_n'] for v in r['reactions']),sum(v['moment_origin_nm'] for v in r['reactions'])],ref['reactions'],1e-7)
   compare(r['strain_energy_j'],ref['energy'],1e-12)
   if m.get('attachments') and m['attachments'][0]['kind']=='elastic':compare(r['attachments'][0]['force_on_a_fx_fy_mz'][:2],ref['attachment_force'],1e-7);compare(r['attachment_energy_j'],ref['spring_energy'],1e-12)
   case_dir=outputs/name;case_dir.mkdir(exist_ok=True);(case_dir/'model.json').write_bytes(raw);(case_dir/'native.json').write_text(proc.stdout);reference_text=json.dumps(ref,sort_keys=True,default=lambda value:value.tolist())+'\n';(case_dir/'reference.json').write_text(reference_text)
   cases.append(dict(case=name,input_sha256=hashlib.sha256(raw).hexdigest(),native_output_sha256=hashlib.sha256(proc.stdout.encode()).hexdigest(),reference_output_sha256=hashlib.sha256(reference_text.encode()).hexdigest(),nodes=len(ref['nodes']),cells=len(ref['cells']),elapsed_s=time.monotonic()-start));print('PASS',name,flush=True)
 report=dict(schema='structural_sim_ss2_opensees_proof_v1',runtime_version=ops.version(),package_version=importlib.metadata.version('openseespymac'),cases=cases,comparisons=comparisons,worst_budget_ratio=worst,binary_sha256=hashlib.sha256(Path(a.binary).read_bytes()).hexdigest())
 Path(a.output).write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(dict(cases=len(cases),comparisons=comparisons,worst_budget_ratio=worst)))
if __name__=='__main__':main()
