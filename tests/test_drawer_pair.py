"""Exercise observed pair additivity across travel and a resultant-preserving support fault."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import sys
import tempfile

from test_drawer_observation_bundle import cli,sha,write
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from drawer.paired_loads import partition


def exercise(root,binary):
    source = root/'base.json'
    cli('author','--output',source)
    study = json.loads(source.read_bytes())
    study['acceleration_m_s2']=[1,-2,-9.80665]
    study['contents'].append(dict(study['contents'][0],id='tools',mass_kg=7,com_m=[-.08,.12,.04]))
    write(source,study)
    frames = [('contents','pack',[.1,-.2,0],[[0,1,0],[-1,0,0],[0,0,1]]),
              ('tools','toolbox',[.04,-.08,.12],[[0,0,1],[1,0,0],[0,1,0]])]
    for configuration in ('closed','intermediate','extended'):
        for pid,frame,components,axes in frames:
            obs = dict(schema='drawer_com_observation_v1',study_sha256=sha(source),payload=pid,configuration=configuration,
                       components_frame=frame,components_m=components,source_frame=dict(id=frame,axes_in_world=axes))
            path = root/'observation.json'
            write(path,obs)
            target = root/(configuration+'-'+pid+'.json')
            cli('author','--from-study',source,'--payload',pid,'--observation',path,'--output',target)
            source = target
            if configuration=='extended' and pid=='contents':
                partial = root/'partial'
                cli('run',source,'--binary',binary,'--output',partial)
                result = cli('compare-loads',partial,'--payloads','contents','tools','--binary',binary,code=2)
                assert result['configurations']['extended']==dict(status='unknown',missing_observations=['tools'])
                assert result['configurations']['intermediate']['status']=='agrees'
    bundle = root/'bundle'
    run=cli('run',source,'--binary',binary,'--output',bundle)
    report=cli('compare-loads',bundle,'--payloads','contents','tools','--binary',binary)
    write(root/'pair.json',report)
    assert report['status']=='agrees' and len(report['configurations'])==3
    # Analytical reaction is -sum(m*g, r cross (m*g)) about the drawer datum.
    expected=[-27,54,264.77955,2.84*9.80665-.56,-.28-3.44*9.80665,9.72]
    for row in report['configurations'].values():
        assert len(row['supports'])==4 and row['resultant']['agrees']
        assert max(abs(a-b) for a,b in zip(row['resultant']['combined'],expected))<1e-8
        for node in row['supports'].values():
            assert node['agrees'] and len(node['difference'])==6 and max(map(abs,node['difference']))<1e-8
    rows=report['configurations']
    node=next(iter(rows['closed']['supports']))
    assert abs(rows['closed']['supports'][node]['combined'][2]-rows['extended']['supports'][node]['combined'][2])>1
    # Equal and opposite local couples leave the resultant physically unchanged.
    off=deepcopy(rows['extended']['without_both'])
    left,right=list(off['support_reactions'])[:2]
    off['support_reactions'][left][3]+=1
    off['support_reactions'][right][3]-=1
    pro=run['load_provenance']['extended']
    bad=partition(pro['contents'],pro['tools'],off)
    assert bad['resultant']['agrees'] and bad['status']=='different' and set(bad['failed_supports'])=={left,right}
    write(root/'support-fault.json',bad)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--binary',type=Path,required=True)
    p.add_argument('--evidence',type=Path)
    args=p.parse_args()
    if args.evidence:
        args.evidence.mkdir(exist_ok=False)
        exercise(args.evidence,args.binary)
    else:
        with tempfile.TemporaryDirectory() as folder:
            exercise(Path(folder),args.binary)
    print('PASS: two independent frames, three positions, four support partitions, resultant, wrong-scope and local moment fault')
