"""Signed held-drag, physical residuals and actual viewport evidence."""
import argparse,json
from pathlib import Path
from PIL import Image,ImageChops
p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args();rows=[json.loads(s) for s in (a.root/'frames.jsonl').read_text().splitlines()];read=json.loads((a.root/'readback.json').read_text());intervals=sorted(y['seconds']-x['seconds'] for x,y in zip(rows,rows[1:]));p95=intervals[int(len(intervals)*.95)];assert p95<.15
assert all(s['refused']==0 for s in rows);assert not read['error'];assert read['accepted_factor']==0
held={phase:len({s['accepted'] for s in rows if s['phase']==phase and s['slider']}) for phase in [1,4]};assert min(held.values())>=20,held
for phase,factor,tip in [(2,1,.01424761269499834),(3,0,.00049761269499835),(5,-1,-.01404007913117912),(6,0,-.00029007913117914)]:
 s=[s for s in rows if s['phase']==phase][-1];assert abs(s['factor']-factor)<1e-12,(phase,s);assert abs(s['tip_m']-tip)<2e-7,(phase,s,tip);assert s['q']>0
final=rows[-1];assert final['factor']==0 and abs(final['tip_m'])<1e-12 and final['q']==0
images=[Image.open(a.root/f'cyclic-{i}.ppm').convert('RGB') for i in range(5)];w,h=images[0].size;box=(int(w*.05),int(h*.14),int(w*.68),int(h*.64));changes={}
for i,j,name in [(0,2,'positive_negative'),(0,4,'positive_reset'),(1,4,'residual_reset')]:
 difference=ImageChops.difference(images[i].crop(box),images[j].crop(box));changed=sum(1 for px in difference.get_flattened_data() if max(px)>20);assert changed>100,(name,changed);changes[name]=changed
for i,image in enumerate(images):image.save(a.root/f'cyclic-{i}.png')
log=(a.root/'window.log').read_text();assert not any(s in log for s in ['Validation Error','ERROR: AddressSanitizer','runtime error:'])
result=dict(status='passed',p95_frame_interval_s=p95,held_publications=held,viewport_changed_pixels=changes,positive_residual_m=[s for s in rows if s['phase']==3][-1]['tip_m'],reversed_residual_m=[s for s in rows if s['phase']==6][-1]['tip_m'],reset='zero load, displacement and plastic history');(a.root/'qualification.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
