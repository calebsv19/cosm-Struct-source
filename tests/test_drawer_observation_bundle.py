"""Load entry, relocation, semantic tampering and pre-provenance drawer bundle readback."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile

CLI=Path(__file__).resolve().parents[1]/'tools/drawer_support.py'


def cli(*args,code=0):
    p=subprocess.run([sys.executable,'-B',CLI,*args],capture_output=True,text=True,timeout=60)
    assert p.returncode==code,(p.stdout,p.stderr)
    return json.loads(p.stdout)


def write(path,value):
    path.write_text(json.dumps(value,indent=2)+'\n')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check(root,binary,legacy):
    source=root/'inputs'
    source.mkdir()
    base=source/'base.json'
    cli('author','--output',base)
    study=json.loads(base.read_bytes())
    study['contents'].append(dict(study['contents'][0],id='other',mass_kg=3))
    write(base,study)
    observation=dict(schema='drawer_com_observation_v1',study_sha256=sha(base),
                     configuration='extended',payload='contents',components_m=[.1,-.2,0],
                     components_frame='pack',source_frame=dict(id='pack',axes_in_world=[[0,1,0],[-1,0,0],[0,0,1]]))
    obs=source/'observation.json'
    write(obs,observation)
    authored=source/'observed.json'
    def enter(payload,code=0):
        return cli('author','--from-study',base,'--observation',obs,'--payload',payload,'--output',authored,code=code)
    assert 'different payload' in enter('other',2)['error']['message']
    assert not authored.exists()
    enter('contents')
    assert json.loads(authored.read_bytes())['load_entries'][0]['observation_text'].encode()==obs.read_bytes()
    original=root/'bundle'
    run=cli('run',authored,'--binary',binary,'--output',original)
    moved=root/'relocated'
    original.rename(moved)
    source.rename(root/'detached-source')
    assert cli('read',moved)==run
    assert cli('read',moved,'--binary',binary)==run
    row=run['load_provenance']['extended']['contents']
    assert row['status']=='reproduced' and row['arm_m']==[.2,.1,0]
    assert max(abs(a-b) for a,b in zip(row['support_contribution'],[0,0,196.133,19.6133,-39.2266,0]))<1e-8
    assert run['load_provenance']['extended']['other']=={'status':'unknown'}
    assert run['load_provenance']['closed']['contents']=={'status':'unknown'}
    path=moved/'study.json'
    saved=path.read_bytes()
    for fault,reason in [('swap','different payload'),('basis','does not reproduce')]:
        d=json.loads(saved)
        entry=d['load_entries'][0]
        if fault=='swap':
            entry['payload']='other'
        else:
            o=json.loads(entry['observation_text'])
            o['source_frame']['axes_in_world']=[[1,0,0],[0,1,0],[0,0,1]]
            entry['observation_text']=json.dumps(o)
            entry['observation_sha256']=hashlib.sha256(entry['observation_text'].encode()).hexdigest()
        write(path,d)
        assert reason in cli('read',moved,code=2)['error']['message']
    path.write_bytes(saved)
    bg=moved/'cases/extended/without_contents.json'
    saved=bg.read_bytes()
    bg.write_bytes(saved+b' ')
    assert 'digest mismatch' in cli('read',moved,code=2)['error']['message']
    bg.write_bytes(saved)
    assert cli('read',moved)==run
    if legacy:
        prior=json.loads((legacy/'result.json').read_bytes())
        assert 'load_provenance' not in prior
        reopened=cli('read',legacy)
        statuses=reopened.pop('load_provenance')
        assert statuses and all(v=={'status':'unknown'} for c in statuses.values() for v in c.values())
        assert reopened==prior


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--binary',type=Path,required=True)
    p.add_argument('--legacy',type=Path,help='A genuine pre-provenance drawer study bundle')
    p.add_argument('--evidence',type=Path,help='Keep test inputs and relocated bundle in a fresh directory')
    args=p.parse_args()
    if args.evidence:
        args.evidence.mkdir(exist_ok=False)
        check(args.evidence,args.binary,args.legacy)
    else:
        with tempfile.TemporaryDirectory() as folder:
            check(Path(folder),args.binary,args.legacy)
    print('PASS: source capture, relocation, offline and native replay, swapped payload, altered basis, background integrity')
