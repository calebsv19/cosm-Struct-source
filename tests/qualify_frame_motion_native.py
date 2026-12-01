"""Actual native playback, pause, accepted motion and GPU viewport changes."""
import argparse,json
from pathlib import Path
from PIL import Image,ImageChops
p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args();rows=[json.loads(v) for v in (a.root/'frames.jsonl').read_text().splitlines()];assert all(v['refused']==0 for v in rows);moving=[v for v in rows if v['failed'] and .01<v['time_s']<.7];assert len({v['tick'] for v in moving})>=20;assert max(v['sway_m'] for v in moving)-min(v['sway_m'] for v in moving)>.004;assert max(v['kinetic_j'] for v in moving)>1
paused=[v for v in rows if 2.15<v['seconds']<2.4];assert len(paused)>2 and len({v['tick'] for v in paused})==1 and not any(v['playing'] for v in paused)
final=rows[-1];assert final['tick']==3000 and final['time_s']==3 and final['kinetic_j']<1e-5 and not final['playing'];assert abs(final['balance_j'])<.01
read=json.loads((a.root/'readback.json').read_text());assert read['motion']['tick']==3000 and read['accepted']['failure_event']['reached'] and not read['error'];assert .6<read['accepted_factor']<.7
intervals=sorted(y['seconds']-x['seconds'] for x,y in zip(rows,rows[1:]));p95=intervals[int(len(intervals)*.95)];assert p95<.15
images=[Image.open(a.root/f'motion-{i}.ppm').convert('RGB') for i in range(4)];w,h=images[0].size;box=(int(w*.05),int(h*.14),int(w*.68),int(h*.64));changes=[]
for x,y in [(0,1),(1,2),(2,3)]:
 diff=ImageChops.difference(images[x].crop(box),images[y].crop(box));n=sum(1 for px in diff.get_flattened_data() if max(px)>20);assert n>500;changes.append(n)
for i,img in enumerate(images):img.save(a.root/f'motion-{i}.png')
log=(a.root/'window.log').read_text();assert not any(v in log for v in ['Validation Error','ERROR: AddressSanitizer','runtime error:']);report=dict(status='passed',motion_publications=len({v['tick'] for v in moving}),pause_tick=paused[0]['tick'],final_tick=final['tick'],p95_frame_interval_s=p95,viewport_changed_pixels=changes,final_sway_m=final['sway_m'],final_kinetic_j=final['kinetic_j']);(a.root/'qualification.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
