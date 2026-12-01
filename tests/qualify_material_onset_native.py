"""Actual GPU and held-input proof for material comparison candidate windows."""
import argparse,json
from pathlib import Path
from PIL import Image,ImageChops
p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('--panel',action='store_true');a=p.parse_args();rows=[json.loads(x) for x in (a.root/'frames.jsonl').read_text().splitlines()];held=[r for r in rows if r['phase']==1 and r['held']];updates=len({r['accepted'] for r in held});assert updates>=20
if a.panel:
 assert max(r['value'] for r in held)-min(r['value'] for r in held)>.015;final=json.loads((a.root/'readback.json').read_text());assert final['accepted_revision']==final['requested_revision'] and not final['error'];assert .0119<final['accepted']['limit_assessment']['thickness_m']<.0121
else:
 stopped=[r for r in rows if r['phase']==2];assert all(r['stopped'] for r in stopped);assert max(r['value'] for r in stopped)-min(r['value'] for r in stopped)<1e-9;assert .0002<=stopped[-1]['q']<.000200001;final=json.loads((a.root/'readback.json').read_text());assert not final['onset_event']['reached'] and final['accepted_factor']==0
intervals=sorted(b['seconds']-a['seconds'] for a,b in zip(rows,rows[1:]));p95=intervals[int(.95*len(intervals))];assert p95<.1
images=[Image.open(a.root/f'material-{i}.ppm').convert('RGB') for i in range(2)];w,h=images[0].size;box=(int(.02*w),int(.13*h),int(.69*w),int(.65*h));diff=ImageChops.difference(images[0].crop(box),images[1].crop(box));changes=sum(1 for v in diff.get_flattened_data() if max(v)>20);assert changes>500
for i,img in enumerate(images):img.save(a.root/f'material-{i}.png')
if not a.panel:
 right=images[0].crop((int(.5*w),int(.13*h),int(.69*w),int(.65*h)));blue=sum(1 for r,g,b in right.get_flattened_data() if b>r+30 and b>g+15);assert blue>100,'Loaded beam far end clipped';
log=(a.root/'window.log').read_text();assert not any(term in log for term in ['Validation Error','ERROR: AddressSanitizer','runtime error:'])
report=dict(status='passed',kind='panel_thickness' if a.panel else 'steel_onset',held_accepted_updates=updates,p95_frame_interval_s=p95,viewport_changed_pixels=changes);(a.root/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
