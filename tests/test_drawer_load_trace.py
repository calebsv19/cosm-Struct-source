"""Exercise the public author/trace path with one changed component-frame label."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile

CLI = Path(__file__).resolve().parents[1]/'tools/drawer_support.py'


def run(*args, code=0):
    q = subprocess.run([sys.executable,'-B',CLI,*args],capture_output=True,text=True,timeout=60)
    assert q.returncode==code,(q.stdout,q.stderr)
    return json.loads(q.stdout)


def close(actual,expected):
    assert len(actual)==len(expected) and max(abs(x-y) for x,y in zip(actual,expected))<2e-7,(actual,expected)


def exercise(root,binary):
    study = root/'study.json'
    run('author','--output',study)
    obs = dict(schema='drawer_com_observation_v1',study_sha256=hashlib.sha256(study.read_bytes()).hexdigest(),
               configuration='extended',payload='contents',components_m=[.1,-.2,0],
               components_frame='pack',source_frame=dict(id='pack',axes_in_world=[[0,1,0],[-1,0,0],[0,0,1]]))
    def review(name,value,code=0,native=binary):
        path = root/(name+'.json')
        path.write_text(json.dumps(value,indent=2)+'\n')
        result = run('trace-load',study,'--observation',path,'--binary',native,code=code)
        (root/(name+'.result.json')).write_text(json.dumps(result,indent=2)+'\n')
        return result
    correct = review('correct',obs)
    assert correct['status']=='agrees' and all(correct['gates'].values())
    assert correct['compiled_load']['id']=='payload_contents' and correct['compiled_load']['target']=='drawer'
    close(correct['actual_com_world_m'],[.65,.1,.4])
    close(correct['compiled_load']['values'],[0,0,-196.133,-19.6133,39.2266,0])
    close(correct['support_contribution'],[0,0,196.133,19.6133,-39.2266,0])
    wrong = review('mislabeled',dict(obs,components_frame='drawer'),1)
    assert wrong['first_difference']=='components_to_drawer_offset'
    assert not any(wrong['gates'].values())
    close(wrong['conversion']['actual_m'],[.1,-.2,0])
    close(wrong['reaction_error'],[0,0,0,-58.8399,19.6133,0])
    assert correct['background']['model_sha256']==wrong['background']['model_sha256']
    absent = root/'missing-native'
    raw = {k:v for k,v in obs.items() if k!='components_frame'}
    for name,value in [('unknown',raw),('unresolved',dict(obs,components_frame='unmapped')),
                       ('missing_basis',{k:v for k,v in obs.items() if k!='source_frame'})]:
        unknown = review(name,value,2,absent)
        assert unknown['status']=='unknown' and unknown['support_contribution'] is None and unknown['compiled_load'] is None
    stale = review('stale',dict(obs,study_sha256='0'*64),2,absent)
    assert 'exact authored study bytes' in stale['error']['message']


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--binary',type=Path,required=True)
    p.add_argument('--evidence',type=Path,help='Retain inputs and results in this new directory')
    a=p.parse_args()
    if a.evidence:
        a.evidence.mkdir(exist_ok=False)
        exercise(a.evidence,a.binary)
    else:
        with tempfile.TemporaryDirectory() as folder:
            exercise(Path(folder),a.binary)
    print('PASS: authored contents, independent support wrench, first frame difference, missing/unresolved provenance and stale binding')
