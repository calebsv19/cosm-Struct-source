"""Check native wrench transport against fixed independent component oracles."""
import argparse
import json
from pathlib import Path
import subprocess
import sys


def close(actual, expected):
    assert len(actual) == len(expected)
    assert all(abs(a-b) < 2e-8 for a,b in zip(actual,expected)), (actual, expected)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--fixture', required=True, type=Path)
    p.add_argument('--native', required=True, type=Path)
    args = p.parse_args()
    command = Path(__file__).resolve().parents[1]/'tools/review_wrench_reference.py'
    for label, code in [('equivalent',0), ('reversed',1), ('original',2)]:
        q = subprocess.run([sys.executable,'-B',command,'--native',args.native,
                            '--original',args.fixture/'original.json','--candidate',args.fixture/(label+'.json')],
                           capture_output=True,text=True,timeout=60)
        assert q.returncode == code, (q.stdout,q.stderr)
        if code == 2:
            assert 'distinct named nodes' in q.stderr
            continue
        d = json.loads(q.stdout)
        close(d['transport_moment_nm'], [.040,-.030,-.048])
        close(d['expected_candidate_moment_nm'], [.050,-.010,-.063])
        close(d['solves'][0]['native_reaction'], [-.030,.040,-.050,-.090,.040,.111])
        close(d['solves'][1]['native_reaction'][:3], [-.030,.040,-.050])
        if code == 0:
            close(d['reaction_delta'], [0]*6)
            assert not d['failures']
        else:
            close(d['reaction_delta'][3:], [.080,-.060,-.096])
            assert any('reversed moment arm' in x for x in d['failures'])
    print('Equivalent wrench, reversed arm and duplicate reference controls passed.')


if __name__ == '__main__':
    main()
