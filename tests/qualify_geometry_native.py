"""Native actual-scale large geometry and mechanism-stop viewport checks."""
import argparse,json
from pathlib import Path
from PIL import Image,ImageChops
p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('--mechanism',action='store_true');a=p.parse_args();rows=[json.loads(x) for x in (a.root/'frames.jsonl').read_text().splitlines()];read=json.loads((a.root/'readback.json').read_text());intervals=sorted(y['seconds']-x['seconds'] for x,y in zip(rows,rows[1:]));p95=intervals[int(len(intervals)*.95)];assert p95<.15
if a.mechanism:
 stopped=[r for r in rows if r['stopped']];assert stopped and read['error'] and ('detected' in read['error']);assert read['accepted_factor']>0;assert all(r['factor']==stopped[0]['factor'] and r['tick']==stopped[0]['tick'] for r in stopped);assert read['accepted']['geometry']['minimum_scaled_tangent_eigenvalue']>1e-10;assert not read['motion_playing']
else:
 assert all(r['refused']==0 for r in rows);assert min(r['uy_m'] for r in rows)<-.4;assert max(abs(r['rotation_rad']) for r in rows)>.25;assert abs(rows[-1]['uy_m'])<1e-7 and rows[-1]['factor']==0 and not read['error'];assert len({r['published'] for r in rows if r['phase']==1 and r['slider']})>=30
images=[Image.open(a.root/f'geometry-{i}.ppm').convert('RGB') for i in range(4)];w,h=images[0].size;box=(int(w*.05),int(h*.14),int(w*.68),int(h*.64));diff=ImageChops.difference(images[0].crop(box),images[1].crop(box));changed=sum(1 for px in diff.get_flattened_data() if max(px)>20);assert changed>500
for i,im in enumerate(images):im.save(a.root/f'geometry-{i}.png')
log=(a.root/'window.log').read_text();assert not any(s in log for s in ['Validation Error','ERROR: AddressSanitizer','runtime error:']);report=dict(status='passed',mechanism=a.mechanism,p95_frame_interval_s=p95,viewport_changed_pixels=changed,peak_deflection_m=min(r['uy_m'] for r in rows),held_updates=len({r['published'] for r in rows if r['phase']==1 and r['slider']}),stop_reason=read['error']);(a.root/'qualification.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
