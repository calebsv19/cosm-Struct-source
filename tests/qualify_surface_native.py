"""Actual held moving-load controls, viewport changes and saved scene reopening."""
import argparse,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--strict',type=Path,required=True);p.add_argument('--san',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);reports=[]
def ppm(p):
 parts=p.read_bytes().split(b'\n',3);assert parts[0]==b'P6' and parts[2]==b'255';w,h=map(int,parts[1].split());assert len(parts[3])==w*h*3;return w,h,parts[3]
for lane,binary in [('strict',a.strict),('san',a.san)]:
 out=a.output/lane;out.mkdir();run=subprocess.run([str(binary),'--lab','--lab-preset','9','--surface-proof',str(out),'--readback',str(out/'final.json')],capture_output=True,text=True,timeout=40);(out/'native.log').write_text(run.stdout+run.stderr);assert run.returncode==0,run.stderr;assert 'runtime error:' not in run.stderr and 'ERROR: AddressSanitizer' not in run.stderr
 rows=[json.loads(x) for x in (out/'frames.jsonl').read_text().splitlines()];phases=[]
 for phase in [1,3]:
  selected=[x for x in rows if x['phase']==phase and x['slider']==(2 if phase==1 else 3)];unique={x['accepted'] for x in selected};assert len(unique)>=20;assert max(x['stress_pa'] for x in selected)-min(x['stress_pa'] for x in selected)>1e3;phases.append(dict(phase=phase,held_accepted_revisions=len(unique)))
 final=json.loads((out/'final.json').read_text());assert final['accepted_revision']==final['requested_revision'] and not final['error'] and not final['sweeping'];assert final['accepted']['x']==1 and final['accepted']['y']==1 and final['accepted']['force_n']==200 and final['path'].endswith('saved-surface.json');assert any(x['saved'] for x in rows);scene=json.loads((out/'saved-surface.json').read_text());assert scene['controls']['x']==1 and scene['controls']['y']==1 and len(final['accepted']['cells'])==48
 pictures=[ppm(out/f'surface-{i}.ppm') for i in range(3)];changes=[]
 for (w,h,b),(wa,ha,c) in zip(pictures,pictures[1:]):
  assert (w,h)==(wa,ha);sx=w/1400;sy=h/900;changed=sum(b[(y*w+x)*3:(y*w+x)*3+3]!=c[(y*w+x)*3:(y*w+x)*3+3] for y in range(int(125*sy),int(570*sy)) for x in range(int(30*sx),int(950*sx)));assert changed>150;changes.append(changed)
 gaps=sorted(b['seconds']-c['seconds'] for c,b in zip(rows,rows[1:]) if c['seconds']>.3);p95=gaps[int(.95*(len(gaps)-1))];assert p95<.1 and max(gaps)<.7
 reports.append(dict(lane=lane,status='passed',frames=len(rows),held_phases=phases,viewport_changed_pixels=changes,frame_p95_ms=p95*1000,frame_max_ms=max(gaps)*1000,save_reopen='passed'))
report=dict(status='passed',lanes=reports,scope='Production held load-position slider events, live stress/deformation GPU changes, four-second static sweep and exact saved experiment reopening; local cadence only');(a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
