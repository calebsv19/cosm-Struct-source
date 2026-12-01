"""Run frozen checkpoint corpus using one supplied fresh source-bound executable."""
import argparse,hashlib,json,os,subprocess,sys
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--reference-python',type=Path,required=True);p.add_argument('--reference-deps',type=Path,required=True);p.add_argument('--sanitized',action='store_true');a=p.parse_args();root=Path(__file__).resolve().parents[1];a.output.mkdir(parents=True,exist_ok=False);contract=json.loads((root/'config/ss7_inspection_corpus.json').read_bytes());rows=[]
commands=[('foundation','test_ss7_foundation.py',False,False),('baseline','test_ss7_baseline.py',False,False),('modal','qualify_ss7_baseline.py',True,True),('transient','qualify_ss7_transient.py',True,True),('excitation','qualify_ss7_excitation.py',True,True),('inspection','qualify_ss7_inspection.py',False,True),('external','qualify_ss7_external.py',True,True),('execution','qualify_ss7_execution.py',False,True),('resources','qualify_ss7_resources.py',False,True)]
for name,file,reference,directory in commands:
 out=a.output/(name if directory else name+'.json');cmd=[str(a.reference_python) if reference else sys.executable,'-B',str(root/'tests'/file),'--binary',str(a.binary),'--output',str(out)]
 if name=='resources' and a.sanitized:cmd+=['--sanitized']
 env=dict(os.environ);env['PYTHONPATH']=str(a.reference_deps);print('Corpus',name,flush=True)
 with (a.output/(name+'.log')).open('wb') as log:subprocess.run(cmd,cwd=root,env=env,stdout=log,stderr=subprocess.STDOUT,timeout=300,check=True)
 report=out/'report.json' if directory else out;value=json.loads(report.read_bytes());assert value.get('status','pass')=='pass';rows.append(dict(name=name,report=str(report.relative_to(a.output)),sha256=hashlib.sha256(report.read_bytes()).hexdigest(),checks=value.get('checks',value.get('assertions'))))
assert [x['name'] for x in rows]==contract['corpus'];(a.output/'report.json').write_text(json.dumps(dict(status='pass',suites=rows,binary_sha256=hashlib.sha256(a.binary.read_bytes()).hexdigest(),contract_sha256=hashlib.sha256((root/'config/ss7_inspection_corpus.json').read_bytes()).hexdigest(),sanitized=a.sanitized,ss7_qualified=False),indent=2)+'\n');print('SS7 checkpoint corpus9 suites PASS')
