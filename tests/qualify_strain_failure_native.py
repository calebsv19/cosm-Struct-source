"""Actual native held input, elastic stress colors, yielding and break pixels."""
import argparse,json
from pathlib import Path
from PIL import Image
p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args();rows=[json.loads(v) for v in (a.root/'frames.jsonl').read_text().splitlines()];pre=[r for r in rows if r['phase']==1 and not r['failed']];elastic=[r for r in pre if r['brace_q']==0 and r['brace_axial_pa']>1e7];yielded=[r for r in pre if 0<r['brace_q']<r['strain_threshold']];assert elastic and yielded;cut=next(r for r in rows if r['failed']);assert .6<cut['failure_factor']<.7;assert cut['brace_q']>=.001
counts=[]
for i in range(2):
 img=Image.open(a.root/f'stress-before-{i}.ppm').convert('RGB');w,h=img.size;box=img.crop((int(w*.05),int(h*.14),int(w*.68),int(h*.64)));counts.append(sum(1 for r,g,b in box.get_flattened_data() if r<100 and g>r+50 and g>b+10));img.save(a.root/f'stress-before-{i}.png')
assert min(counts)>500
read=json.loads((a.root/'readback.json').read_text());assert read['color_field']=='signed_axial_stress_relative_to_initial_yield';assert not read['accepted']['failure_event']['reached'];report=dict(status='passed',elastic_stress_samples=len(elastic),yielded_pre_failure_samples=len(yielded),pre_failure_teal_pixels=counts,trigger_factor=cut['failure_factor']);(a.root/'stress-qualification.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
