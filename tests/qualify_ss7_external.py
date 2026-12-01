"""Validation-only OpenSees EB consistent-mass modal/transient oracle."""
import argparse,json,math,sys,tempfile,importlib.metadata
from pathlib import Path
try:import openseespymac as ops
except ImportError:import openseespy.opensees as ops
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.native import NativeSession,identity
from ss4.contracts import encode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);checks=0;rows=[]
def check(v,msg):
 global checks
 checks+=1;assert v,msg
model=json.loads((ROOT/'examples/cantilever_nodal.json').read_bytes());model['gravity_m_s2']=[0,0,0];dt=1e-5;steps=100;duration=dt*steps
with tempfile.TemporaryDirectory(prefix='ss7-external-') as name:
 root=Path(name);(root/'model.json').write_bytes(encode(model));(a.output/'model.json').write_bytes(encode(model))
 for alpha,beta in [(0.,0.),(.5,0.),(0.,1e-5)]:
  ops.wipe();ops.model('basic','-ndm',2,'-ndf',3)
  for i,node in enumerate(model['nodes']):ops.node(i+1,node['x_m'],node['y_m'])
  ops.fix(1,1,1,1);ops.geomTransf('Linear',1);sec=model['sections'][0];mat=model['materials'][0];area=sec['width_m']*sec['height_m'];inertia=area*sec['height_m']**2/12
  ops.element('elasticBeamColumn',1,1,2,area,mat['youngs_modulus_pa'],inertia,1,'-mass',mat['density_kg_m3']*area,'-cMass');frequencies=[math.sqrt(v)/(2*math.pi) for v in sorted(ops.eigen('-fullGenLapack',3))]
  ops.timeSeries('Path',1,'-time',0.,dt*10,2*duration,'-values',0.,1.,1.,'-useLast');ops.pattern('Plain',1,1);ops.load(2,*model['loads'][0]['components'][:3]);ops.rayleigh(alpha,0,0,beta);ops.constraints('Plain');ops.numberer('Plain');ops.system('FullGeneral');ops.test('NormUnbalance',1e-10,20);ops.algorithm('Linear');ops.integrator('Newmark',.5,.25);ops.analysis('Transient')
  with NativeSession(a.binary,root) as s:
   base=s.call('dynamic_baseline',dict(path='model.json',mode_count=3));check(all(abs(x/y-1)<1e-7 for x,y in zip(frequencies,[v['frequency_hz'] for v in base['modes']])),'Matched consistent-mass eigenfrequencies')
   s.call('dynamic_open',dict(path='model.json',expected_tick=0,period=dict(numerator=1,denominator=100000),steps=steps,damping=dict(alpha_m=alpha,beta_k=beta),history=dict(knots=[dict(time_s=0,value=0),dict(time_s=dt*10,value=1),dict(time_s=duration,value=1)],outside='hold')));errors=[0.,0.,0.];scales=[0.,0.,0.]
   for tick in range(1,steps+1):
    check(ops.analyze(1,dt)==0,'Reference accepted tick');state=s.call('dynamic_advance',dict(expected_tick=tick-1,ticks=1))['checkpoint']['state'];reference=[ops.nodeDisp(2),ops.nodeVel(2),ops.nodeAccel(2)]
    for j,key in enumerate(['u','v','a']):
     error=math.sqrt(sum((x-y)**2 for x,y in zip(state[key],reference[j])));scale=math.sqrt(sum(y*y for y in reference[j]));errors[j]=max(errors[j],error);scales[j]=max(scales[j],scale)
   for error,scale in zip(errors,scales):check(error<=1e-9+1e-6*scale,'Reference trace budget '+str((alpha,beta,error,scale)))
  rows.append(dict(alpha_m=alpha,beta_k=beta,steps=steps,period_s=dt,frequencies_hz=frequencies,absolute_errors=errors,reference_scales=scales))
report=dict(status='pass',checks=checks,cases=rows,native=identity(a.binary),reference=dict(engine='OpenSees',engine_version=ops.version(),openseespy_distribution=importlib.metadata.version('openseespy'),platform_distribution=importlib.metadata.version('openseespymac'),mapping='2D elasticBeamColumn -cMass; exact root fix; EB rectangular EA/EI; rho*A; Newmark gamma=.5 beta=.25; zero state; ramp load; alphaM/betaKinit with constant K',scope='matched frame modal/transient; panels use analytical/LAPACK/Decimal corpus'),ss7_qualified=False)
(a.output/'report.json').write_bytes(encode(report));print('SS7 independent OpenSees',checks,'checks PASS')
