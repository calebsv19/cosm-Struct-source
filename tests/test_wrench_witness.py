"""Exercise the record-to-compiler export against the independent native comparison."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile

from test_review_wrench_record import close, run

COMMAND = Path(__file__).resolve().parents[1]/'tools/review_wrench_record.py'


def test(args, root):
    def witness(record, tag, code=0):
        out = root/tag
        result = run(COMMAND, 'witness', '--record', record, '--native', args.native,
                     '--compiler', args.compiler, '--include', args.include, '--out', out, code=code)
        selection = result['static']['selection']
        assert result['static']['status']=='accepted' and selection['accepted']
        assert (selection['checked'],selection['permitted_trust'],selection['blocked'])==(3,2,0)
        subprocess.run(['/usr/bin/clang','-std=c11','-pedantic-errors','-Wall','-Wextra','-Werror',
                        '-I'+str(args.include),'-fsyntax-only',out/'witness.c'],check=True)
        return result

    good = witness(args.fixture/'equivalent.review.json','good')
    bad = witness(args.fixture/'wrong-arm-frame.review.json','bad',1)
    assert good['native_status']=='equivalent_at_support' and bad['native_status']=='different'
    assert any('world arm as review-frame' in s for s in bad['failures'])
    close(bad['native_comparison']['reaction_delta'],[0,0,0,.012,.01066666666666667,.00133333333333333])

    # Rename the actual geometry and the applied load, and choose a distinct rotation.
    replacements = {'c':'end','b':'pivot','tip':'boom'}
    for name in ('original.json','equivalent.json'):
        model = json.loads((args.fixture/name).read_bytes())
        for row in model['nodes']+model['members']+model['loads']:
            for key in ('id','node_a','node_b','target'):
                if key in row:
                    row[key] = replacements.get(row[key],row[key])
        (root/name).write_text(json.dumps(model))
    frame = dict(id='side',axes_in_world=[[0,1,0],[-1,0,0],[0,0,1]])
    (root/'frame.json').write_text(json.dumps(frame))
    record = root/'second.json'
    run(COMMAND,'create','--original',root/'original.json','--candidate',root/'equivalent.json',
        '--frame',root/'frame.json','--record',record)
    second = witness(record,'renamed')
    assert second['native_status']=='equivalent_at_support'
    folder = root/'renamed'
    binding = json.loads((folder/'binding.json').read_bytes())
    assert binding['record']['original']['load_id']=='boom' and binding['record']['frame']==frame
    close(binding['review_arm_m'],[.8,-.6,0])
    close(binding['review_force_n'],[-.04,-.03,.05])
    receipt = json.loads((folder/'static.json').read_bytes())
    context = next(e['fact']['physical_context'] for e in receipt['expressions']
                   if e.get('operation_rule')=='helper.cross.double.n3')
    assert context['moment_reference']=='point.node.pivot' and context['frame']=='frame.review.side'
    assert 'point.node.end' in (folder/'witness.c').read_text()
    with (root/'original.json').open('ab') as stream:
        stream.write(b' ')
    out = root/'stale'
    refusal = run(COMMAND,'witness','--record',record,'--native',root/'absent','--compiler',root/'absent',
                  '--include',args.include,'--out',out,code=2)
    assert 'original: stale' in refusal['message'] and not out.exists()


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('fixture','native','compiler','include'):
        parser.add_argument('--'+name,type=Path,required=True)
    with tempfile.TemporaryDirectory() as folder:
        test(parser.parse_args(),Path(folder))
    print('PASS: healthy, mislabeled arm, renamed points/load/rotated basis, stale-before-export, Clang portability')
