"""Native continuous interaction: held drags, four-second ramp and GPU changes."""
import argparse,json,math,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--strict',type=Path,required=True);p.add_argument('--san',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);reports=[]
def ppm(path):
 data=path.read_bytes();parts=data.split(b'\n',3);assert parts[0]==b'P6' and parts[2]==b'255';w,h=map(int,parts[1].split());assert len(parts[3])==w*h*3;return w,h,parts[3]
for lane,binary in [('strict',a.strict),('san',a.san)]:
 out=a.output/lane;out.mkdir();result=subprocess.run([str(binary),'--lab','--lab-preset','0','--lab-live-proof',str(out),'--readback',str(out/'final.json')],capture_output=True,text=True,timeout=40);(out/'native.log').write_text(result.stdout+result.stderr);assert result.returncode==0,result.stderr;assert 'runtime error:' not in result.stderr and 'ERROR: AddressSanitizer' not in result.stderr
 rows=[json.loads(s) for s in (out/'frames.jsonl').read_text().splitlines()];phases=[]
 for phase in range(1,6):
  selected=[x for x in rows if x['phase']==phase and (phase==1 or x['slider']!=0)];unique={x['accepted'] for x in selected};ys=[x['uy_m'] for x in selected];assert len(unique)>=15,(lane,phase,len(unique));assert max(ys)-min(ys)>1e-5,(phase,min(ys),max(ys));phases.append(dict(phase=phase,accepted_revisions=len(unique),displacement_range_m=[min(ys),max(ys)]))
 ramp=[x for x in rows if x['phase']==1];assert any(500<x['load_n']<1500 and 22<x['temperature_c']<28 for x in ramp);assert any(3000<x['load_n']<=4000 and x['temperature_c']>35 for x in ramp)
 temps=[x['temperature_c'] for x in rows if x['phase']==4];assert min(temps)<0 and max(temps)>40
 gaps=sorted(b['seconds']-c['seconds'] for c,b in zip(rows,rows[1:]) if c['seconds']>.3);p95=gaps[int(.95*(len(gaps)-1))];assert p95<.1 and max(gaps)<.5,(lane,p95,max(gaps))
 final=json.loads((out/'final.json').read_text());assert final['requested_revision']==final['accepted_revision'] and not final['error'];assert final['accepted_load_n']==3000 and abs(final['accepted_position']-.77)<1e-12 and final['accepted_temperature_c']==40 and final['accepted_gradient_k']==30
 I=sum((.005/16)*(.1*((f+.5)/16-.5))**2 for f in range(16));v=-3000*1.54**3/(3*2e11*I)-12e-6*30/.1*1.54**2/2;assert abs(final['accepted']['displacement'][4]-v)<1e-11
 pictures=[ppm(out/f'visual-{i}.ppm') for i in range(3)];diffs=[]
 for before,after in zip(pictures,pictures[1:]):
  w,h,b=before;wa,ha,c=after;assert (w,h)==(wa,ha);sx=w/1400;sy=h/900
  changed=sum(b[(y*w+x)*3:(y*w+x)*3+3]!=c[(y*w+x)*3:(y*w+x)*3+3] for y in range(int(125*sy),int(570*sy)) for x in range(int(30*sx),int(950*sx)));assert changed>150,(lane,changed);diffs.append(changed)
 reports.append(dict(lane=lane,status='passed',frames=len(rows),frame_p95_ms=1000*p95,frame_max_ms=1000*max(gaps),phases=phases,viewport_changed_pixels=diffs))
report=dict(status='passed',lanes=reports,scope='Actual native production mouse-motion handlers while held; ramp intermediate accepted equilibria; GPU viewport pixels change; local frame cadence, no portable performance guarantee');(a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
