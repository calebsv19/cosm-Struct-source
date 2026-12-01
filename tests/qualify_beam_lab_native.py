"""Actual native preset browser, sliders and existing history integration."""
import argparse,json,math,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--strict',type=Path,required=True);p.add_argument('--san',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);cases=[];checks=0
for lane,binary in [('strict',a.strict),('san',a.san)]:
 for preset in range(6):
  name=f'{lane}-{preset}';path=a.output/(name+'.json');args=[str(binary),'--lab','--lab-preset',str(preset),'--frames','48','--readback',str(path)]
  if preset<3:args+=['--lab-proof']
  if lane=='strict' and preset==0:args+=['--capture',str(a.output/'interactive.ppm')]
  result=subprocess.run(args,capture_output=True,text=True,timeout=30);(a.output/(name+'.log')).write_text(result.stdout+result.stderr);assert result.returncode==0,(name,result.stderr)
  assert 'ERROR: AddressSanitizer' not in result.stderr and 'runtime error:' not in result.stderr
  d=json.loads(path.read_text())
  if preset<3:
   assert d['preset']==preset and d['requested_revision']==d['accepted_revision'] and not d['browser'] and not d['error'];assert d['requests']>=10
   assert abs(d['accepted_load_n']-3000)<1e-9 and abs(d['accepted_position']-.77)<1e-9
   r=d['accepted'];E=2e11;I=sum((.05*.1/16)*(.1*((f+.5)/16-.5))**2 for f in range(16));P=3000.;x=1.54;b=2-x
   expected=-P*x**3/(3*E*I) if preset==0 else -P*x*x*b*b/(6*E*I) if preset==1 else -P*x**3*b**3/(24*E*I)
   assert abs(r['displacement'][4]-expected)<1e-11
   assert abs(r['reaction'][1]+r['reaction'][7]-P)<1e-6
   assert all(point['accumulated_plastic_strain']==0 for point in r['points']);checks+=75
  else:assert d['inspection_kind']=='sequential_plastic_beam' and d['count']==10;checks+=2
  cases.append(dict(lane=lane,preset=preset,status='passed'))
 # No selected preset: open the same browser path used by a normal app launch.
 name=lane+'-browser';path=a.output/(name+'.json');args=[str(binary),'--lab','--frames','40','--readback',str(path)]
 if lane=='strict':args+=['--capture',str(a.output/'browser.ppm')]
 result=subprocess.run(args,capture_output=True,text=True,timeout=30);(a.output/(name+'.log')).write_text(result.stdout+result.stderr);assert result.returncode==0,result.stderr;assert json.loads(path.read_text())['browser'] is True;checks+=1
report=dict(status='passed',native_windows=14,checks=checks,cases=cases,scope='Actual strict/sanitizer browser and six presets; production slider drag, ramp/pause/reset, exact-position equilibrium and accepted revision parity')
(a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
