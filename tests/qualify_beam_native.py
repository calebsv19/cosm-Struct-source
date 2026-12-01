#!/usr/bin/env python3
"""Actual local native windows: production SDL events, rendering and readback."""
import argparse,json,math,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--gui-strict',type=Path,required=True);p.add_argument('--gui-san',type=Path,required=True);p.add_argument('--reference-dir',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();r=Path(__file__).resolve().parents[1];a.output.mkdir(parents=True,exist_ok=False);checks=0;rows=[]
def same(actual,expected):
 global checks
 checks+=1
 if isinstance(expected,bool) or expected is None or isinstance(expected,str):assert actual==expected,(actual,expected)
 elif isinstance(expected,(int,float)):
  assert math.isfinite(actual) and abs(actual-expected)<=1e-10+2e-7*abs(expected),(actual,expected)
 elif isinstance(expected,list):
  assert len(actual)==len(expected)
  for x,y in zip(actual,expected):same(x,y)
 else:
  for key,value in expected.items():same(actual[key],value)
for lane,gui in [('strict',a.gui_strict),('san',a.gui_san)]:
 for name in ['beam_plastic_springback','beam_thermal_springback','beam_restrained_heat_cool']:
  readback=a.output/(lane+'-'+name+'.json');command=[str(gui/'structural_sim_gui'),'--beam-history',str(r/'examples'/(name+'.json')),'--beam-proof','--frames','22','--readback',str(readback)]
  run=subprocess.run(command,capture_output=True,text=True,timeout=30);(a.output/(lane+'-'+name+'.log')).write_text(run.stdout+run.stderr)
  assert run.returncode==0,(command,run.stderr)
  assert 'ERROR: AddressSanitizer' not in run.stderr and 'runtime error:' not in run.stderr
  actual=json.loads(readback.read_text());expected=json.loads((a.reference_dir/(name+'-frames.json')).read_text())[-1];same(actual,expected)
  assert actual['frame_events']>=4 and actual['pick_events']>=3 and actual['field_events']==2 and actual['reload_events']==1
  assert actual['quantity']=='Accumulated plastic strain' and actual['section']==0 and actual['fiber']==0 and actual['deformed'] is True and actual['shared_scale'] is False and actual['playing'] is False
  same(actual['value'],expected['points'][0]['accumulated_plastic_strain']);rows.append({'lane':lane,'example':name,'status':'passed','frame_events':actual['frame_events'],'pick_events':actual['pick_events']})
# Selected render output uses actual production rendering, with loaded deformation.
command=[str(a.gui_strict/'structural_sim_gui'),'--beam-history',str(r/'examples/beam_thermal_springback.json'),'--increment','4','--field','0','--magnification','10','--frames','18','--capture',str(a.output/'thermal-loaded.ppm')]
run=subprocess.run(command,capture_output=True,text=True,timeout=30);(a.output/'capture.log').write_text(run.stdout+run.stderr);assert run.returncode==0
report={'status':'passed','windows':6,'rendered_capture_windows':1,'readback_comparisons':checks,'cases':rows,'scope':'actual strict/sanitizer native windows; event navigation, point selection, fields, scale, deformation, playback, resize and numerical readback parity; pinned GPU archive internals not instrumented'}
(a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
