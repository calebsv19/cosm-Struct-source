"""Native held-force loading/unloading, virgin reset and yield/unload cycle."""
import argparse,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--strict',type=Path,required=True);p.add_argument('--san',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);reports=[]
def ppm(p):
 parts=p.read_bytes().split(b'\n',3);assert parts[0]==b'P6' and parts[2]==b'255';w,h=map(int,parts[1].split());assert len(parts[3])==w*h*3;return w,h,parts[3]
for lane,binary in [('strict',a.strict),('san',a.san)]:
 out=a.output/lane;out.mkdir();run=subprocess.run([str(binary),'--lab','--lab-preset','6','--lab-plastic-proof',str(out),'--readback',str(out/'final.json')],capture_output=True,text=True,timeout=40);(out/'native.log').write_text(run.stdout+run.stderr);assert run.returncode==0,run.stderr;assert 'runtime error:' not in run.stderr and 'ERROR: AddressSanitizer' not in run.stderr
 rows=[json.loads(x) for x in (out/'frames.jsonl').read_text().splitlines()];phases=[]
 for phase in [1,3]:
  selected=[x for x in rows if x['phase']==phase and x['slider']==1];unique={x['accepted'] for x in selected};assert len(unique)>=15;(phases.append(dict(phase=phase,held_accepted_revisions=len(unique))))
 peak=[x for x in rows if x['phase']==2 and x['load_n']==32000];residual=[x for x in rows if x['phase']==4 and x['load_n']==0];virgin=[x for x in rows if x['phase']==5 and x['load_n']==0 and x['step']==1];assert peak and residual and virgin
 assert min(x['plastic_strain'] for x in peak)>1e-5;assert all(abs(x['uy_m'])<1e-12 and x['plastic_strain']==0 for x in virgin)
 reference=-0.0010139978035774834;assert all(abs(x['uy_m']-reference)<1e-8 for x in residual);assert abs(residual[-1]['uy_m'])<abs(peak[-1]['uy_m'])
 cycle=[x for x in rows if x['phase']==6];assert len({x['accepted'] for x in cycle})>100;assert any(x['load_n']==32000 for x in cycle)
 final=json.loads((out/'final.json').read_text());assert final['plastic'] and final['requested_revision']==final['accepted_revision'] and not final['error'];assert final['accepted_load_n']==0 and final['peak_load_n']==32000 and not final['ramping'];assert abs(final['accepted']['displacement'][4]-reference)<1e-8
 pictures=[ppm(out/f'plastic-{i}.ppm') for i in range(3)];changes=[]
 for (w,h,b),(wa,ha,c) in zip(pictures,pictures[1:]):
  assert (w,h)==(wa,ha);sx=w/1400;sy=h/900;changed=sum(b[(y*w+x)*3:(y*w+x)*3+3]!=c[(y*w+x)*3:(y*w+x)*3+3] for y in range(int(125*sy),int(570*sy)) for x in range(int(30*sx),int(950*sx)));assert changed>150;changes.append(changed)
 gaps=sorted(b['seconds']-c['seconds'] for c,b in zip(rows,rows[1:]) if c['seconds']>.3);p95=gaps[int(.95*(len(gaps)-1))];assert p95<.1 and max(gaps)<.5
 reports.append(dict(lane=lane,status='passed',frames=len(rows),held_phases=phases,cycle_revisions=len({x['accepted'] for x in cycle}),loaded_uy_m=peak[-1]['uy_m'],residual_uy_m=residual[-1]['uy_m'],virgin_reset='passed',viewport_changed_pixels=changes,frame_p95_ms=p95*1000,frame_max_ms=max(gaps)*1000))
report=dict(status='passed',lanes=reports,scope='Production held mouse force events, committed peak/unload residual, reset and automatic4+4s cycle; actual GPU shape changes; local performance only');(a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
