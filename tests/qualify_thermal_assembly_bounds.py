"""CP4.9 real producer capacity edges, rollback and scoped stage resources.
No forged positive Thermal observations; lowered-budget probes are labeled seams.
"""
import argparse,copy,resource,sys,time
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode,decode,digest,Refusal,MAX_RESULT
from ss4.dispatch import Workbench
from ss4.storage import Workspace
from ss4.native import NativeSession
from ss9.thermal_source import ThermalValidator,THERMAL_LIMIT
from ss9 import assembly_engine,assembly_reader,inspection
from ss9.assembly_contract import specification
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--thermal-native',type=Path,required=True);p.add_argument('--scratch',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.scratch.mkdir();wsroot=a.scratch/'workspace';wsroot.mkdir();ws=Workspace(wsroot);app=Workbench(wsroot,a.binary,a.thermal_native);checks=0;refusals=[];measurements=[]
def check(v,why):
 global checks
 checks+=1;assert v,why
def write(name,value):
 raw=value if isinstance(value,bytes) else encode(value);(wsroot/name).write_bytes(raw);return raw
def refuse(fn,label,status=None):
 try:fn()
 except Refusal as e:check(status is None or status==e.status,label+': '+e.status);refusals.append(dict(case=label,status=e.status,message=e.message))
 else:raise AssertionError('Expected refusal: '+label)
def measure(label,fn):
 t=time.monotonic();r=fn();measurements.append(dict(stage=label,wall_s=time.monotonic()-t,driver_peak_rss_bytes=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,completed_children_peak_rss_bytes=resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss));return r
scenario=decode((ROOT/'examples/thermal_history_scenario.json').read_bytes());scenario['step_num']=1;scenario['steps']=64;scenario['power_schedule']=[dict(end_step=64,power_w=[1])]
model_template=decode((ROOT/'examples/thermal_slender_member.json').read_bytes());beam=model_template['members'][0]
layer=[dict(layer_id='layer-1',material='mat',section='sec',stress_free_temperature_k=293.15,expansion_per_k=12e-6)]
def source(id_,cells):
 s=copy.deepcopy(scenario);s['assembly_id']='capacity-'+id_;s['layers'][0]['cells']=cells
 if cells==64:
  s['layers']=[dict(s['layers'][0],id='layer-'+str(i+1),cells=16,thickness_m=.25) for i in range(4)]
  s['power_schedule'][0]['power_w']=[.25]*4
 owner=ThermalValidator(a.thermal_native)
 try:
  owner.call('inspect',{});owner.call('replace',dict(scenario=s));owner.call('step',dict(steps=64));owner.call('result_export',dict(path=str(wsroot/(id_+'.json'))))
 finally:owner.close()
 raw=(wsroot/(id_+'.json')).read_bytes();tr=decode(raw,THERMAL_LIMIT)['payload']['trace'];return dict(id=id_,result_path=id_+'.json',result_sha256=digest(raw),engine=tr['engine'],scenario_digest_fnv1a64=tr['scenario_digest_fnv1a64'],assembly_id=tr['spatial']['assembly_id'],axis='along_member',cells=tr['spatial']['cells'])
sources=measure('native Thermal production eight independent eight-cell sources',lambda:[source('source'+str(i),8) for i in range(8)])
def spec(name,bindings,count,times):
 m=copy.deepcopy(model_template);m['nodes']=[dict(id='n'+str(i),xyz_m=[i,0,0]) for i in range(count+1)];m['members']=[dict(beam,id='m'+str(i),node_a='n'+str(i),node_b='n'+str(i+1)) for i in range(count)];m['supports']=[dict(id='fixed',node='n0',dof_mask=63)];m['loads']=[]
 q=dict(schema='structural_sim_ts9_frame_assembly_history_v1',request_id=name,model_path=name+'-model.json',model_sha256=digest(write(name+'-model.json',m)),sources=bindings,members=[dict(member='m'+str(i),mode='mapped',source=bindings[i%len(bindings)]['id'],direction='forward',layers=copy.deepcopy(layer)) for i in range(count)],times=[dict(time_num=i,time_den=1) for i in range(times)],load_factor=1);
 if len(bindings[0]['cells'])==64:
  q['members'][0]['layers']=[dict(layer[0],layer_id='layer-'+str(i+1)) for i in range(4)]
 write(name+'.json',q);return q,m
def run(q):
 write('current.json',q);return app.execute('run_thermal_history',dict(path='current.json'))
q,m=spec('capacity-eight',sources,8,1)
prepared=measure('source validation and topology preview eight bindings 64 derived members',lambda:app.execute('preview_thermal_history',dict(path='capacity-eight.json')))
check(len(prepared['model']['members'])==64 and len(prepared['model']['nodes'])==65,'64 derived,390 full coordinates')
large=measure('whole assembly solve and sealed publication 384 free coordinates',lambda:run(q));check(len(large['snapshots'][0]['result']['members'])==64,'384 free succeeds')
view=measure('solver-free frozen view eight bindings 64 members',lambda:inspection.bundle(ws,'capacity-eight'));check(len(view['frames'])==1,'large view success');write('capacity-view.json',view)
# One binding explicitly reused on eight parents reaches the same mesh ceiling.
reuse=copy.deepcopy(q);reuse['request_id']='capacity-reuse';reuse['sources']=sources[:1]
for row in reuse['members']:row['source']=sources[0]['id']
r=measure('repeated-source eight-parent solve',lambda:run(reuse));check(len(r['mapping'])==64 and len({x['cell_id'] for x in r['mapping']})==64,'unique reused source cell identities')
# Removing one root support coordinate crosses the numerical free cap, while
# descriptor preparation still succeeds. No native numerical cap is raised.
bad=copy.deepcopy(q);bad['request_id']='free-385';mm=copy.deepcopy(m);mm['supports'][0]['dof_mask']=62;bad['model_path']='free385.json';bad['model_sha256']=digest(write('free385.json',mm));refuse(lambda:run(bad),'385 free coordinates refused');check(not (wsroot/'thermal_runs/free-385/READY').exists(),'no 385 publication')
# 64 global cases succeed on an eight-cell connected member.65 is a schema refusal.
small,_=spec('capacity-times',sources[:1],1,64);hist=measure('64 exact global static cases',lambda:run(small));check(len(hist['snapshots'])==64 and hist['snapshots'][-1]['time_num']==63,'64 global times success')
v=measure('64-case frozen presentation',lambda:inspection.bundle(ws,'capacity-times'));check(len(v['frames'])==64,'64-case viewer bundle success')
for label,mutate in [('65 times',lambda x:x['times'].append(dict(time_num=64,time_den=1))),('nine sources',lambda x:x['sources'].append(x['sources'][0])),('nine authored members',lambda x:x['members'].append(x['members'][0]))]:
 b=copy.deepcopy(small if label=='65 times' else q);mutate(b);refuse(lambda:specification(b),label,'capacity')
# Real Cartesian combination is subject to independent encoded presentation cap.
combined=copy.deepcopy(q);combined['request_id']='capacity-combined';combined['times']=small['times'];both=measure('64 cases by64 members sealed output',lambda:run(combined));check(len(both['snapshots'])==64,'combined solve success')
try:
 bv=measure('64 by64 frozen presentation',lambda:inspection.bundle(ws,'capacity-combined'));combined_view=dict(status='accepted',bytes=len(encode(bv)))
except Refusal as e:
 check(e.status=='capacity','combined view bound');combined_view=dict(status='refused',reason=e.message)
# Actual16MiB producer file lexical edge; padding changes byte binding but not
# native checksum/physics. Above edge refuses before native replay.
raw=(wsroot/sources[0]['result_path']).read_bytes();padded=raw+b' '*(THERMAL_LIMIT-len(raw));write('padded.json',padded)
pad=copy.deepcopy(small);pad['request_id']='padded-source';pad['times']=pad['times'][:1];pad['sources'][0].update(result_path='padded.json',result_sha256=digest(padded));write('padded-request.json',pad)
pv=measure('exact16MiB source native validation',lambda:app.execute('preview_thermal_history',dict(path='padded-request.json')));check(len(pv['mapping'])==8,'16MiB source success')
write('padded.json',padded+b' ');refuse(lambda:app.execute('preview_thermal_history',dict(path='padded-request.json')),'16MiB plus one source','capacity');write('padded.json',padded)
# Exact1MiB request is legal; one byte over is refused by the common reader.
request=encode(pad);write('request-edge.json',request+b' '*(1024*1024-len(request)));check(app.execute('preview_thermal_history',dict(path='request-edge.json'))['request_id']=='padded-source','1MiB request succeeds');write('request-edge.json',request+b' '*(1024*1024+1-len(request)));refuse(lambda:app.execute('preview_thermal_history',dict(path='request-edge.json')),'1MiB plus one request','capacity')
# Seven maximally padded sources plus an ordinary eighth succeed; eight full
# sources exceed128MiB once the positive model/request bytes are counted.
aggregate=copy.deepcopy(q);aggregate['request_id']='aggregate-preview'
for i,binding in enumerate(aggregate['sources']):
 data=(wsroot/binding['result_path']).read_bytes();name='aggregate-'+str(i)+'.json'
 write(name,data+b' '*(THERMAL_LIMIT-len(data)) if i<7 else data);binding.update(result_path=name,result_sha256=digest((wsroot/name).read_bytes()))
write('aggregate-request.json',aggregate)
ag=measure('seven16MiB sources and ordinary eighth native replay',lambda:app.execute('preview_thermal_history',dict(path='aggregate-request.json')));check(len(ag['sources'])==8,'aggregate source successful case')
last=aggregate['sources'][-1];data=(wsroot/last['result_path']).read_bytes();write(last['result_path'],data+b' '*(THERMAL_LIMIT-len(data)));last['result_sha256']=digest((wsroot/last['result_path']).read_bytes());write('aggregate-request.json',aggregate)
refuse(lambda:app.execute('preview_thermal_history',dict(path='aggregate-request.json')),'eight16MiB sources exceed aggregate budget','capacity')
for i in range(8):(wsroot/('aggregate-'+str(i)+'.json')).unlink()
# One64-cell mapped parent plus a mechanical parent is65 derived members.
s64=source('sixtyfour',64);edge,em=spec('single64',[s64],1,1);check(len(app.execute('preview_thermal_history',dict(path='single64.json'))['mapping'])==64,'64 source cells succeed')
em['nodes'].append(dict(id='n2',xyz_m=[2,0,0]));em['members'].append(dict(beam,id='neutral',node_a='n1',node_b='n2'));edge['members'].append(dict(member='neutral',mode='mechanical_only'));edge['model_sha256']=digest(write(edge['model_path'],em));write('single64.json',edge)
refuse(lambda:app.execute('preview_thermal_history',dict(path='single64.json')),'65 derived members','capacity')

# Bounded budget seams reach otherwise expensive aggregate/output rollback
# branches. They are not claimed as real128MiB/32MiB acceptance measurements.
seam=copy.deepcopy(small);seam['request_id']='output-seam';seam['times']=seam['times'][:1]
with patch.object(assembly_engine,'TOTAL_LIMIT',sum(len(x.read_bytes()) for x in [wsroot/seam['model_path'],wsroot/sources[0]['result_path']])+10000):
 refuse(lambda:run(seam),'aggregate or staged output lowered-budget seam','capacity')
seam['request_id']='response-seam'
with patch.object(assembly_reader,'MAX_RESULT',1000):refuse(lambda:run(seam),'encoded response lowered-budget rollback','capacity')
check(not (wsroot/'thermal_runs/response-seam/READY').exists(),'response cap before publication')
# Actual encoded output edge of the response codec without a numerical claim.
base=dict(request_id='codec',files={});files={'map.json':b'[]','classification.json':b'[]','times.json':b'[]'};empty=assembly_reader.response(base,files,[]);n=MAX_RESULT-len(encode(empty))-2
check(len(encode(assembly_reader.response(base,files,['x'*n])))==MAX_RESULT,'exact32MiB response codec')
refuse(lambda:assembly_reader.response(base,files,['x'*(n+1)]),'32MiB plus one response codec','capacity')
# Source validation cancellation, after-native-case cancellation and final
# publication boundary cancel preserve every already accepted study.
accepted={str(f):digest(f.read_bytes()) for f in (wsroot/'thermal_runs').rglob('*') if f.is_file()};original=NativeSession.call
for label,when in [('before',0),('after-case',1)]:
 seam['request_id']='cancel-'+label;count=[0]
 def call(self,op,args):
  out=original(self,op,args)
  if op=='spatial_solve':count[0]+=1
  return out
 app.cancelled=lambda:count[0]>=when
 with patch.object(NativeSession,'call',call):refuse(lambda:run(seam),'cancel '+label,'cancelled')
 check(not (wsroot/('thermal_runs/'+seam['request_id'])/'READY').exists(),'cancel has no accepted run')
app.cancelled=lambda:False
check(all(digest(Path(f).read_bytes())==h for f,h in accepted.items()),'accepted studies preserved by refusals/cancel')
# Ordinary corruption (unchanged receipt) is refused without running executables.
f=wsroot/'thermal_runs/capacity-eight/case-0.json';saved=f.read_bytes();f.write_bytes(saved+b' ')
refuse(lambda:assembly_reader.read(ws,'capacity-eight'),'corrupt stored case','corrupt_result');f.write_bytes(saved)
check(assembly_reader.read(ws,'capacity-eight')==large,'repair exact original read succeeds')
check(not list(wsroot.glob('.thermal-assembly-*')),'temporary stages retired')
# Don't retain the16MiB lexical fixture; it is exactly reproducible from producer.
(wsroot/'padded.json').unlink();(wsroot/'request-edge.json').unlink()
disk=sum(f.stat().st_size for f in (wsroot/'thermal_runs').rglob('*') if f.is_file())
a.output.write_bytes(encode(dict(status='passed',checks=checks,refusals=refusals,measurements=measurements,combined_view=combined_view,accepted_study_bytes=disk,scope='macOS driver and completed-child process peaks are separate cumulative maxima, not stage-exclusive or aggregate RSS; wall seconds per named stage, selected host only; budget seams explicitly synthetic')));print('CP4.9 assembly bounds PASS',checks)
