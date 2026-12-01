"""Reopen a portable wrench review and check the two orders against component oracles."""
import argparse
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def run(command, *args, code=0):
    q = subprocess.run([sys.executable, '-B', command, *args],capture_output=True,text=True,timeout=60)
    assert q.returncode == code, (code,q.returncode,q.stderr,q.stdout)
    return json.loads(q.stderr if code == 2 else q.stdout)


def close(actual, expected):
    assert len(actual)==len(expected) and all(abs(x-y)<2e-8 for x,y in zip(actual,expected)), actual


def check(command, fixtures, native):
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)/'initial'
        folder.mkdir()
        for name in ('original.json','equivalent.json','basis.json','wrong-arm-frame.json'):
            shutil.copyfile(fixtures/name,folder/name)
        def create(name, candidate):
            return run(command,'create','--record',folder/name,'--original',folder/'original.json',
                       '--candidate',folder/candidate,'--frame',folder/'basis.json')
        record = create('trace.json','equivalent.json')
        assert record['application_point']=='c' and record['moment_reference']=='b'
        create('wrong.json','wrong-arm-frame.json')
        moved = Path(tmp)/'relocated'
        folder.rename(moved)
        def reopen(name='trace.json', code=0, binary=native):
            return run(command,'check','--record',moved/name,'--native',binary,code=code)
        healthy = reopen()
        for route in healthy['routes'].values():
            close(route['review_moment_nm'],[-.032,.072,-.019])
            close(route['world_force_n'],[.03,-.04,.05])
            close(route['world_moment_nm'],[.05,-.010,-.063])
            close(route['world_support_reaction'],[-.03,.04,-.05,-.09,.04,.111])
        bad = reopen('wrong.json',code=1)
        assert any('world arm as review-frame' in s for s in bad['failures'])
        delta = bad['native_comparison']['reaction_delta']
        close(delta,[0,0,0,.012,.01066666666666667,.00133333333333333])
        # Supply an absent binary: these must refuse during input validation.
        absent = moved/'no-native'
        for role in ('original','candidate'):
            path = moved/record[role]['file']
            saved = path.read_bytes()
            path.write_bytes(saved+b' ')
            assert f'{role}: stale model bytes' in reopen(code=2,binary=absent)['message']
            path.write_bytes(saved)
        swapped = dict(record,application_point='b',moment_reference='c')
        (moved/'swapped.json').write_text(json.dumps(swapped))
        assert 'recorded point b differs' in reopen('swapped.json',2,absent)['message']
        swapped = dict(record,original=record['candidate'],candidate=record['original'])
        (moved/'swapped.json').write_text(json.dumps(swapped))
        assert 'recorded point c differs' in reopen('swapped.json',2,absent)['message']
        mirror = dict(record,frame=dict(id='mirror',axes_in_world=[[1,0,0],[0,1,0],[0,0,-1]]))
        (moved/'mirror.json').write_text(json.dumps(mirror))
        assert 'right-handed' in reopen('mirror.json',2,absent)['message']
        assert reopen()['status']=='equivalent_at_support'
    print('Relocation, both stale inputs, swapped nodes and links, reflection, both orders, native reactions, wrong-frame arm and restoration passed.')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--fixture',type=Path,required=True)
    p.add_argument('--native',type=Path,required=True)
    a=p.parse_args()
    check(Path(__file__).resolve().parents[1]/'tools/review_wrench_record.py',a.fixture,a.native)
