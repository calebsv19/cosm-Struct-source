"""Independent analytical values and matched-comparison admission for CP3.4–6."""
import argparse,json,math,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from ss9.inspection import bundle
from ss9.fields import compatible
from ss4.storage import Workspace
from ss4.contracts import Refusal,encode,decode
p=argparse.ArgumentParser();p.add_argument('--studies',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--view',type=Path,required=True);a=p.parse_args();ws=Workspace(a.studies);b=bundle(ws,'free-64-cycle','restrained-64-cycle');checks=0

def check(x):
 global checks
 assert x;checks+=1

def near(x,y,floor=1e-12):check(abs(x-y)<=1e-9*abs(y)+floor)
for fa,fb in zip(b['frames'],b['comparison']['frames']):
 check(fa['thermal_sample']==fb['thermal_sample']);sample=fa['thermal_sample']['sample'];source=decode(ws.read('thermal_runs/free-64-cycle/thermal-source.json',32*1024*1024))['payload']['trace'];temps=[float.fromhex(v) for v in source['samples'][sample][:64]]
 extension=sum((c['end_m']-c['begin_m'])*c['expansion_per_k']*(t-c['stress_free_temperature_k']) for c,t in zip(fa['cells'],temps))
 near(fa['summary']['max_translation_m'],extension);near(fa['summary']['max_support_reaction_n'],0,1e-6)
 # Uniform E and area in the retained fixture, independent series-rod equilibrium.
 stress=-200e9*extension;force=stress*1e-4
 near(fb['summary']['max_support_reaction_n'],abs(force),1e-6);near(fb['summary']['max_compression_pa'],abs(stress),1e-3)
 for f in (fa,fb):
  for c,t in zip(f['cells'],temps):
   near(c['temperature_k'],t);near(c['delta_temperature_k'],t-c['stress_free_temperature_k']);near(c['thermal_strain'],c['expansion_per_k']*(t-c['stress_free_temperature_k']));near(c['total_strain']-c['thermal_strain'],c['elastic_strain']);near(c['axial_stress_pa'],0 if f is fa else stress,1e-3);near(c['axial_force_n'],0 if f is fa else force,1e-6)
  byid={c['member']:c for c in f['cells']}
  for point in f['points']:
   if point['kind']=='members':
    check(point['thermal_cell_id']==byid[point['id']]['cell_id']);near(point['fields']['temperature_k'],byid[point['id']]['temperature_k'])
   near(point['fields']['displacement_m'],math.hypot(*point['u']))
for q in b['quantities']:
 values=[p['fields'][q['key']] for view in [b,b['comparison']] for f in view['frames'] for p in f['points'] if q['key'] in p['fields']]
 r=b['ranges'][q['key']];check(r['count']==len(values));check(r['low']==(min(values) if values else None));check(r['high']==(max(values) if values else None))
for kind in ['time','source','material','geometry']:
 bad=decode(encode(b['comparison']),32*1024*1024)
 if kind=='time':bad['frames'][0]['thermal_sample']['time_num']=1
 elif kind=='source':bad['provenance']['source']['result_sha256']='0'*64
 elif kind=='material':bad['frames'][0]['model']['materials'][0]['youngs_modulus_pa']*=2
 else:bad['frames'][0]['model']['nodes'][0]['xyz_m'][0]+=1
 try:compatible(b,bad)
 except Refusal:check(True)
 else:raise AssertionError('Expected mismatch refusal')
a.view.write_bytes(encode(b));a.output.write_bytes(encode(dict(status='passed',checks=checks,presentation_bytes=len(encode(b)),samples=4,cells=64,scope='matched free/restrained analytical and field comparison')));print('Combined field/comparison PASS',checks)
