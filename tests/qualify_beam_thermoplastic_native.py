"""Native thermal plastic yielding, held heating/cooling, springback and GPU changes."""
import argparse,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--strict',type=Path,required=True);p.add_argument('--san',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);reports=[]
def ppm(p):
 parts=p.read_bytes().split(b'\n',3);assert parts[0]==b'P6' and parts[2]==b'255';w,h=map(int,parts[1].split());assert len(parts[3])==w*h*3;return w,h,parts[3]
for lane,binary in [('strict',a.strict),('san',a.san)]:
 out=a.output/lane;out.mkdir();run=subprocess.run([str(binary),'--lab','--lab-preset','7','--lab-thermoplastic-proof',str(out),'--readback',str(out/'final.json')],capture_output=True,text=True,timeout=40);(out/'native.log').write_text(run.stdout+run.stderr);assert run.returncode==0,run.stderr;assert 'runtime error:' not in run.stderr and 'ERROR: AddressSanitizer' not in run.stderr
 rows=[json.loads(x) for x in (out/'frames.jsonl').read_text().splitlines()];phases=[]
 for phase in [1,3]:
  selected=[x for x in rows if x['phase']==phase and x['slider']==3];unique={x['accepted'] for x in selected};assert len(unique)>=15;phases.append(dict(phase=phase,held_accepted_revisions=len(unique)))
 cold=[x for x in rows if x['phase']==0 and x['load_n']==12000];hot=[x for x in rows if x['phase']==2 and x['temperature_c']==200];residual=[x for x in rows if x['phase']==5 and x['load_n']==0];assert cold and hot and residual
 assert cold[-1]['plastic_strain']==0 and hot[-1]['plastic_strain']>1e-4
 final=json.loads((out/'final.json').read_text());assert final['plastic'] and final['requested_revision']==final['accepted_revision'] and not final['error'] and final['refused_steps']==0;assert final['accepted_load_n']==0 and abs(final['accepted_temperature_c']-20)<1e-10 and not final['ramping'];assert abs(final['accepted']['displacement'][4]+.00685891242666)<1e-7
 assert residual[-1]['plastic_strain']>1e-4 and abs(residual[-1]['uy_m'])<abs(hot[-1]['uy_m'])
 pictures=[ppm(out/f'thermoplastic-{i}.ppm') for i in range(3)];changes=[]
 for (w,h,b),(wa,ha,c) in zip(pictures,pictures[1:]):
  assert (w,h)==(wa,ha);sx=w/1400;sy=h/900;changed=sum(b[(y*w+x)*3:(y*w+x)*3+3]!=c[(y*w+x)*3:(y*w+x)*3+3] for y in range(int(125*sy),int(570*sy)) for x in range(int(30*sx),int(950*sx)));assert changed>150;changes.append(changed)
 gaps=sorted(b['seconds']-c['seconds'] for c,b in zip(rows,rows[1:]) if c['seconds']>.3);p95=gaps[int(.95*(len(gaps)-1))];assert p95<.1 and max(gaps)<.5
 reports.append(dict(lane=lane,status='passed',frames=len(rows),held_phases=phases,hot_uy_m=hot[-1]['uy_m'],residual_uy_m=residual[-1]['uy_m'],viewport_changed_pixels=changes,frame_p95_ms=p95*1000,frame_max_ms=max(gaps)*1000))
report=dict(status='passed',lanes=reports,scope='Production held mean-temperature events, thermal-assisted yield, cooling and force unload retaining residual bow; GPU changes and local performance');(a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
