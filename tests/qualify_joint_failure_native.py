"""Held native failure, irreversible release, visible GPU deformation and reset."""
import argparse,json
from pathlib import Path
from PIL import Image,ImageChops
p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args();rows=[json.loads(x) for x in (a.root/'frames.jsonl').read_text().splitlines()];report={};assert all(r['refused']==0 for r in rows)
for phase in [1,3]:
 r=[x for x in rows if x['phase']==phase and x['slider']];n=len({x['accepted'] for x in r});assert n>=15;report['phase_'+str(phase)+'_updates']=n
before=[r for r in rows if not r['failed'] and r['q']>.0005];assert before and all(r['moment']>0 for r in before);failed=[r for r in rows if r['failed']];assert failed and all(r['moment']==0 and r['q']>=.003 for r in failed);assert all(abs(r['event_factor']-.85200635)<2e-7 for r in failed);assert any(r['phase']==4 and r['factor']==0 and r['failed'] for r in rows);assert any(r['survivor_moment']>800 for r in failed)
read=json.loads((a.root/'readback.json').read_text());assert read['accepted_factor']==0 and not read['error'];r=read['accepted'];assert not r['joint_failure']['reached'] and all(not j['failed'] and j['accumulated_plastic_rotation_rad']==0 for j in r['joints'])
images=[]
for name in ['joint-before','joint-failure-0','joint-failure-1','joint-failure-2']:
 img=Image.open(a.root/(name+'.ppm')).convert('RGB');img.save(a.root/(name+'.png'));images.append(img)
w,h=images[0].size;box=(int(w*.05),int(h*.14),int(w*.68),int(h*.64));changes=[]
for x,y in [(0,1),(1,2),(2,3)]:
 d=ImageChops.difference(images[x].crop(box),images[y].crop(box));n=sum(1 for px in d.get_flattened_data() if max(px)>20);assert n>500;changes.append(n)
intervals=sorted(b['seconds']-a['seconds'] for a,b in zip(rows,rows[1:]));p95=intervals[int(.95*len(intervals))];assert p95<.15;log=(a.root/'window.log').read_text();assert not any(x in log for x in ['Validation Error','ERROR: AddressSanitizer','runtime error:']);report.update(status='passed',p95_frame_interval_s=p95,viewport_changed_pixels=changes,event_factor=failed[-1]['event_factor'],sampled_rotation_rad=failed[-1]['q']);(a.root/'qualification.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
