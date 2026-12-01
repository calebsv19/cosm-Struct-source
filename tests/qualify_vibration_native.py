"""Actual native physical playback, ring-down, scrub, parameter restart/save proof."""
import argparse,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--strict',type=Path,required=True);p.add_argument('--san',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);reports=[]
def ppm(path):
 parts=path.read_bytes().split(b'\n',3);w,h=map(int,parts[1].split());assert parts[0]==b'P6' and parts[2]==b'255' and len(parts[3])==w*h*3;return w,h,parts[3]
for lane,binary in [('strict',a.strict),('san',a.san)]:
 out=a.output/lane;out.mkdir();run=subprocess.run([str(binary),'--lab','--lab-preset','10','--vibration-proof',str(out),'--readback',str(out/'final.json')],capture_output=True,text=True,timeout=150);(out/'native.log').write_text(run.stdout+run.stderr);assert run.returncode==0,run.stderr;assert 'ERROR: AddressSanitizer' not in run.stderr and 'runtime error:' not in run.stderr
 rows=[json.loads(x) for x in (out/'frames.jsonl').read_text().splitlines()];play=[v for v in rows if v['phase']==0 and v['playing']];assert len({v['time_s'] for v in play})>50;crossing=[v for v in play if .05<v['time_s']<.95];assert min(v['position'] for v in crossing)<.2 and max(v['position'] for v in crossing)>.8
 ring=[v for v in play if 1.05<v['time_s']<3.5];assert all(v['force_n']==0 for v in ring);assert max(v['uy_mid_m'] for v in ring)-min(v['uy_mid_m'] for v in ring)>1e-6;assert all(v['kinetic_j']>0 for v in ring)
 scrub=[v for v in rows if v['phase']==1 and v['slider']==3];assert len({v['time_s'] for v in scrub})>=20;assert len({v['accepted'] for v in scrub})==1
 final=json.loads((out/'final.json').read_text());assert final['accepted_revision']==final['requested_revision'] and not final['error'] and final['path'].endswith('saved-vibration.json');assert any(v['saved'] for v in rows);saved=json.loads((out/'saved-vibration.json').read_text());assert saved['controls']['position']==.4 and saved['controls']['force_n']==final['requested_force_n'] and saved['dynamics']['crossing_s']==final['crossing_s'];assert final['crossing_s']!=1 and final['requested_force_n']!=10000;assert abs(final['requested_position']-.4)<1e-12;assert final['accepted']['schema']=='structural_sim_vibration_frame_v1'
 pictures=[ppm(out/f'vibration-{i}.ppm') for i in range(3)];changes=[]
 for (w,h,b),(wa,ha,c) in zip(pictures,pictures[1:]):
  assert (w,h)==(wa,ha);sx=w/1400;sy=h/900;changed=sum(b[(y*w+x)*3:(y*w+x)*3+3]!=c[(y*w+x)*3:(y*w+x)*3+3] for y in range(int(125*sy),int(570*sy)) for x in range(int(30*sx),int(950*sx)));assert changed>150;changes.append(changed)
 gaps=sorted(b['seconds']-c['seconds'] for c,b in zip(rows,rows[1:]) if c['seconds']>.3);p95=gaps[int(.95*(len(gaps)-1))];assert p95<.1 and max(gaps)<1
 reports.append(dict(lane=lane,status='passed',frames=len(rows),playback_samples=len({v['time_s'] for v in play}),held_scrub_samples=len({v['time_s'] for v in scrub}),ringdown_midpoint_range_m=[min(v['uy_mid_m'] for v in ring),max(v['uy_mid_m'] for v in ring)],viewport_changed_pixels=changes,frame_p95_ms=p95*1000,frame_max_ms=max(gaps)*1000,save_reopen='passed'))
report=dict(status='passed',lanes=reports,scope='Production playback and held timeline controls, free vibration with no applied force, viewport GPU changes, force/crossing-time parameter restart and exact JSON copy/reopen; local cadence only');(a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
