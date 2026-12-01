"""Native held-slider updates, readouts, case switching and actual GPU geometry."""
import argparse,json
from pathlib import Path
from PIL import Image,ImageChops
p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args();rows=[json.loads(v) for v in (a.root/'frames.jsonl').read_text().splitlines()];report={};assert all(r['refused']==0 for r in rows)
for phase in [1,3]:
 held=[r for r in rows if r['phase']==phase and r['slider']];updates=len({r['accepted'] for r in held});assert updates>=15;report['phase_'+str(phase)+'_updates']=updates
loaded=[r for r in rows if r['phase']==2 and r['factor']==1];assert any(r['view']==0 for r in loaded) and any(r['view']==2 for r in loaded);first=loaded[-1];assert first['sway'][0]<first['sway'][1]<first['sway'][2]
for r in loaded:
 for i,k in enumerate([2e5,2e4]):assert abs(r['moment'][i]-k*(r['rotation'][i]-r['plastic'][i]))<1e-5
unloaded=[r for r in rows if r['phase']==4 and r['factor']==0];assert unloaded;last=unloaded[-1];assert all(abs(v)>1e-5 for v in last['plastic']) and all(abs(v)>1e-5 for v in last['rotation']);assert all(v>0 for v in last['joint_dissipation']);report['unloaded_plastic_rotation_rad']=last['plastic'];report['unloaded_relative_rotation_rad']=last['rotation'];report['unloaded_sway_m']=last['sway']
read=json.loads((a.root/'readback.json').read_text());assert read['accepted_factor']==0 and not read['error'];cases=read['joint_cases'];assert len(cases)==3 and all(abs(c['displacement'][9])<1e-12 for c in cases);assert all(j['plastic_rotation_rad']==0 for c in cases for j in c['joints']);assert [c['joints'][0]['rigid'] for c in cases]==[True,False,False]
images=[Image.open(a.root/f'joint-{i}.ppm').convert('RGB') for i in range(4)];w,h=images[0].size;box=(int(w*.05),int(h*.14),int(w*.68),int(h*.64));changes=[]
for x,y in [(0,1),(1,2),(2,3)]:
 diff=ImageChops.difference(images[x].crop(box),images[y].crop(box));n=sum(1 for px in diff.get_flattened_data() if max(px)>20);assert n>500;changes.append(n)
for i,img in enumerate(images):img.save(a.root/f'joint-{i}.png')
intervals=sorted(y['seconds']-x['seconds'] for x,y in zip(rows,rows[1:]));p95=intervals[int(.95*len(intervals))];assert p95<.15;log=(a.root/'window.log').read_text();assert not any(v in log for v in ['Validation Error','ERROR: AddressSanitizer','runtime error:']);report.update(status='passed',p95_frame_interval_s=p95,viewport_changed_pixels=changes,loaded_sway_m=first['sway'],loaded_left_rotations_rad=first['rotation'],loaded_left_moments_nm=first['moment']);(a.root/'qualification.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
