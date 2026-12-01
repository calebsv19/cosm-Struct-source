import argparse,json
from pathlib import Path
from PIL import Image,ImageChops
p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args();rows=[json.loads(x) for x in (a.root/'frames.jsonl').read_text().splitlines()];report={}
for phase in [1,3]:
 held=[r for r in rows if r['phase']==phase and r['slider']];updates=len({r['accepted'] for r in held});assert updates>=15;report['phase_'+str(phase)+'_updates']=updates
loaded=[r for r in rows if r['phase']==2][-1];unloaded=[r for r in rows if r['phase']==4][-1];assert loaded['failed'] and unloaded['failed'] and loaded['factor']==1 and unloaded['factor']==0;assert loaded['event_dissipation_j']>0 and loaded['sway_m']>0;assert all(r['refused']==0 for r in rows)
read=json.loads((a.root/'readback.json').read_text());assert read['accepted_factor']==0 and not read['accepted']['failure_event']['reached'] and not read['error'];intervals=sorted(b['seconds']-a['seconds'] for a,b in zip(rows,rows[1:]));p95=intervals[int(.95*len(intervals))];assert p95<.1
images=[Image.open(a.root/f'frame-{i}.ppm').convert('RGB') for i in range(3)];w,h=images[0].size;box=(int(w*.05),int(h*.14),int(w*.68),int(h*.64));changes=[]
for x,y in [(0,1),(1,2)]:
 diff=ImageChops.difference(images[x].crop(box),images[y].crop(box));n=sum(1 for px in diff.get_flattened_data() if max(px)>20);assert n>500;changes.append(n)
for i,img in enumerate(images):img.save(a.root/f'frame-{i}.png')
log=(a.root/'window.log').read_text();assert not any(v in log for v in ['Validation Error','ERROR: AddressSanitizer','runtime error:']);report.update(status='passed',p95_frame_interval_s=p95,viewport_changed_pixels=changes,event_dissipation_j=loaded['event_dissipation_j'],post_failure_sway_m=loaded['sway_m'],unloaded_sway_m=unloaded['sway_m']);(a.root/'qualification.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
