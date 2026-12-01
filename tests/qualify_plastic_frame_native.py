"""Read production native held-gesture trace and actual GPU frame captures."""
import argparse,json,statistics
from pathlib import Path
from PIL import Image,ImageChops
p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args();rows=[json.loads(x) for x in (a.root/'frames.jsonl').read_text().splitlines()];report={}
for phase in (1,3):
 held=[r for r in rows if r['phase']==phase and r['slider']];updates=len({r['accepted'] for r in held});assert updates>=15;report[f'phase_{phase}_held_updates']=updates
loaded=[r for r in rows if r['phase']==2][-1];unloaded=[r for r in rows if r['phase']==4][-1];assert loaded['factor']==1 and loaded['plastic_strain']>1e-5;assert unloaded['factor']==0 and unloaded['sway_m']>.0005 and unloaded['plastic_strain']>=loaded['plastic_strain'];assert all(r['refused']==0 for r in rows)
read=json.loads((a.root/'readback.json').read_text());assert read['accepted_factor']==0 and read['accepted']['max_accumulated_plastic_strain']==0 and max(map(abs,read['accepted']['displacement']))==0
intervals=[b['seconds']-a['seconds'] for a,b in zip(rows,rows[1:])];p95=sorted(intervals)[int(.95*len(intervals))];assert p95<.1
images=[Image.open(a.root/f'frame-{i}.ppm').convert('RGB') for i in range(3)];w,h=images[0].size;box=(int(w*.05),int(h*.14),int(w*.68),int(h*.64));changes=[]
for x,y in [(0,1),(1,2)]:
 diff=ImageChops.difference(images[x].crop(box),images[y].crop(box));n=sum(1 for px in diff.getdata() if max(px)>20);assert n>500;changes.append(n)
report.update(status='passed',p95_frame_interval_s=p95,viewport_changed_pixels=changes,loaded_sway_m=loaded['sway_m'],residual_sway_m=unloaded['sway_m'],refused_steps=0);(a.root/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
