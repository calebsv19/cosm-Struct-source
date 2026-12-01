"""SS7.7–8 independent analytical/trapezoidal transient checkpoint, not SS7 final."""
import argparse,copy,hashlib,json,math,subprocess,sys,tempfile,time
from pathlib import Path
import numpy as np
from ss7_decimal_reference import PlateReference
from plate_qualification_models import plate,orthotropic
from ss6_qualification_models import chain
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.native import NativeSession,identity
from ss4.contracts import Refusal
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args();args.output.mkdir(exist_ok=False,parents=True);checks=0;cases=[];contract=json.loads((ROOT/'config/ss7_transient.json').read_text())
def check(v,message):
 global checks
 checks+=1;assert v,message
def close(a,b,relative=1e-6,floor=1e-10):
 a=np.asarray(a);b=np.asarray(b);check(np.linalg.norm(a-b)<=floor+relative*np.linalg.norm(b),'Independent discrete state mismatch')
def history_value(t,h):
 if not h:return 1.
 times=[q['time_s'] for q in h['knots']];values=[q['value'] for q in h['knots']]
 if t<=times[0]:return values[0]
 if t>=times[-1]:return values[-1]
 i=next(i for i in range(len(times)-1) if t<times[i+1]);s=(t-times[i])/(times[i+1]-times[i]);s=s**3*(10-15*s+6*s*s) if h.get('interpolation')=='smooth' else s
 return values[i]+s*(values[i+1]-values[i])
def run(s,base,options):
 start=time.monotonic();result=s.call('transient_probe',dict(path='model.json',**options));n=base['free_coordinates'];m=np.asarray(base['mass']).reshape(n,n);k=np.asarray(base['stiffness']).reshape(n,n);force=np.asarray(base['reduced_force']);alpha=options.get('damping',{}).get('alpha_m',0);beta=options.get('damping',{}).get('beta_k',0);c=alpha*m+beta*k;dt=options['dt_s'];steps=options['steps'];initial=result['samples'][0];l=np.linalg.cholesky(m);inverse_t=np.linalg.solve(l.T,np.eye(n));h=np.linalg.solve(l,k)@inverse_t;damping=alpha*np.eye(n)+beta*h;scale=math.sqrt(base['modes'][0]['eigenvalue']);operator=np.block([[np.zeros((n,n)),scale*np.eye(n)],[-h/scale,-damping]]);left=np.eye(2*n)-dt*operator/2;transition=np.linalg.solve(left,np.eye(2*n)+dt*operator/2);input_vector=np.linalg.solve(left,np.r_[np.zeros(n),np.linalg.solve(l,force)/scale]);whitened=np.r_[l.T@initial['u'],l.T@initial['v']/scale];errors=[0.,0.,0.];norms=[0.,0.,0.];samples={row['tick']:row for row in result['samples']};t0=initial['time_s'];old=history_value(t0,options.get('history'))
 decimal=PlateReference(m,k,c,force,initial['u'],initial['v'],dt) if base['profile']=='plate_2d' and options.get('initial',{}).get('kind')!='preload' else None
 for tick in range(1,steps+1):
  factor=history_value(t0+tick*dt,options.get('history'));whitened=transition@whitened+dt*(old+factor)/2*input_vector;prior=old;old=factor;z=np.r_[inverse_t@whitened[:n],scale*inverse_t@whitened[n:]];acceleration=inverse_t@(np.linalg.solve(l,force)*factor-h@whitened[:n]-scale*damping@whitened[n:])
  if decimal:z,acceleration=decimal.advance(prior,factor)
  if options.get('initial',{}).get('kind')=='preload' and not options.get('history'):z=np.r_[initial['u'],np.zeros(n)]
  if tick in samples:
   row=samples[tick]
   for i,(key,reference) in enumerate(zip(['u','v','a'],[z[:n],z[n:],acceleration])):
    if options.get('initial',{}).get('kind')=='preload' and key=='a':check(np.linalg.norm(m@row[key])<=1e-9+1e-8*np.linalg.norm(force),'Preload inertial-force floor');continue
    errors[i]=max(errors[i],float(np.linalg.norm(np.asarray(row[key])-reference)));norms[i]=max(norms[i],float(np.linalg.norm(reference)))
   check(math.isclose(row['time_s'],t0+tick*dt,rel_tol=2e-14,abs_tol=1e-15),'Integer physical time after JSON encoding');check(row['relative_residual']<=1e-10 and row['dissipated_work_j']>=0,'Residual/passivity')
 if decimal:decimal.close()
 for error,norm in zip(errors,norms):check(error<=1e-9+1e-6*norm,'Matched discrete trace '+str((base['profile'],n,error,norm,options['steps'])))
 final=result['final_full'];last=result['samples'][-1]
 for key in ['u','v','a']:
  expanded=[sum(value*last[key][int(index)] for index,value in row) for row in result['expansion']];close(final[key],expanded)
 # Translation and frame moment balance: R+F equals inertia+damping.
 count=len(result['full_order']);directions=[]
 if base['profile']=='plate_2d':directions.append([1. if entry['component']==0 else 0. for entry in result['full_order']])
 else:
  for axis in [0,1]:directions.append([1. if entry['kind'] not in [1,2] and entry['component']==axis else 0. for entry in result['full_order']])
  if base['profile']=='frame_2d':
   nodes={node['id']:node for node in model['nodes']};directions.append([1. if entry['component']==2 else -nodes[entry['id']]['y_m'] if entry['component']==0 else nodes[entry['id']]['x_m'] for entry in result['full_order']])
 for direction in directions:
  direction=np.asarray(direction);balance=direction@(np.asarray(final['constraint'])+final['applied']-np.asarray(final['inertial'])-final['damping']);scale=sum(abs(direction)@(np.abs(final[key])) for key in ['constraint','applied','inertial','damping']);check(abs(balance)<=1e-8+1e-8*scale,'Physical force/moment/reaction sign balance')
 check(result['ss7_qualified'] is False and result['physical_time_advance'] is True,'Explicit checkpoint scope');check(result['final_full']['projected_relative_residual']<=1e-10,'Full constraint/inertia balance');return result,time.monotonic()-start
check(identity(args.binary)['core_version']==contract['core_version'],'Frozen transient core');check(contract['budgets']['matched_discrete_trace_relative']==1e-6 and contract['integrator']['beta']==.25,'Frozen budgets/integrator')
fixtures=['cantilever_nodal','uniform_supported_span','membrane_tension','plate_shelf_patch','ss6_membrane_three_panel','ss6_connected_plate_patch']
with tempfile.TemporaryDirectory(prefix='ss7-transient-') as td:
 root=Path(td)
 for fixture in fixtures:
  print('Qualifying',fixture,flush=True)
  model=json.loads((ROOT/'examples'/(fixture+'.json')).read_text())
  for panel in model['panels']:panel['divisions_x']=2;panel['divisions_y']=2
  (root/'model.json').write_text(json.dumps(model));(args.output/(fixture+'.json')).write_text(json.dumps(model,indent=2))
  with NativeSession(args.binary,root) as s:
   static=s.solve(root/'model.json');state=s.call('session_state',{});saved=s.call('read_result',dict(expected_revision=s.revision));base=s.call('dynamic_baseline',dict(path='model.json'));n=base['free_coordinates'];phi=np.array(base['modes'][0]['reduced_vector']);omega=math.sqrt(base['modes'][0]['eigenvalue']);period=2*math.pi/omega;m=np.array(base['mass']).reshape(n,n);amp=.001;initial=dict(kind='authored',u=(amp*phi).tolist(),v=[0]*n);zero=dict(knots=[dict(time_s=0,value=0),dict(time_s=20*period,value=0)],outside='hold');errors=[]
   for subdivisions in [40,80,160]:
    options=dict(dt_s=period/subdivisions,steps=10*subdivisions,sample_every=max(1,subdivisions//8),initial=initial,history=zero);result,seconds=run(s,base,options);times=np.array([q['time_s'] for q in result['samples']]);modal=np.array([phi@m@q['u']/amp for q in result['samples']]);error=float(np.max(np.abs(modal-np.cos(omega*times))));errors.append(error)
    discrete_omega=2/options['dt_s']*math.atan(omega*options['dt_s']/2);check(abs((omega-discrete_omega)*10*period)*180/math.pi<=10 if subdivisions<160 else abs((omega-discrete_omega)*10*period)*180/math.pi<=1,'Declared phase budget');check(abs(result['samples'][-1]['energy_balance_j'])<=1e-10+1e-8*result['samples'][0]['strain_energy_j'],'Undamped energy conservation')
   check(errors[-1]<.01 and errors[-1]<errors[0]/8,'Second-order ten-period refinement')
   damping=dict(alpha_m=.04*omega,beta_k=0);options=dict(dt_s=period/160,steps=1600,sample_every=8,initial=initial,history=zero,damping=damping);result,seconds=run(s,base,options);zeta=.02;wd=omega*math.sqrt(1-zeta*zeta);times=np.array([q['time_s'] for q in result['samples']]);expected=np.exp(-zeta*omega*times)*(np.cos(wd*times)+zeta*omega/wd*np.sin(wd*times));modal=np.array([phi@m@q['u']/amp for q in result['samples']]);check(np.max(np.abs(modal-expected))<.01,'Damped analytical modal response');check(result['samples'][-1]['dissipated_work_j']>0,'Physical dissipation accumulated')
   options=dict(dt_s=period/40,steps=120,sample_every=5,initial=dict(kind='preload'));preload,_=run(s,base,options);close(preload['samples'][-1]['u'],preload['samples'][0]['u']);check(preload['samples'][-1]['kinetic_energy_j']<=1e-14+1e-10*preload['samples'][0]['strain_energy_j'],'Stationary preload')
   # Existing static raw fields establish the transient recovery sign/units.
   if model['profile']!='frame_2d':
    by_id={cell['id']:cell for cell in saved['cells']}
    for cell in preload['final_fields']:
     for actual,reference in zip(cell['points'],by_id[cell['id']]['points']):
      for key in (['strain','stress_pa'] if model['profile']=='membrane_2d' else ['curvature_per_m','moment_nm_per_m','shear_n_per_m']):close(actual[key],reference[{'strain':'strain_ex_ey_gamma_xy','stress_pa':'stress_sx_sy_txy_pa'}.get(key,key)])
   for interpolation in ['linear','smooth']:
    history=dict(knots=[dict(time_s=0,value=0),dict(time_s=period,value=1),dict(time_s=2*period,value=.3)],interpolation=interpolation,outside='hold');options=dict(dt_s=period/80,steps=200,sample_every=4,initial=dict(kind='zero'),history=history,damping=dict(alpha_m=.1*omega,beta_k=.00001/omega));forced,_=run(s,base,options);check(forced['samples'][-1]['external_work_j']!=0,'Forced transient work')
   invalid=[dict(dt_s=0),dict(dt_s=True),dict(steps=0),dict(steps=True),dict(steps=2049),dict(sample_every=0),dict(steps=1024,sample_every=1),dict(history=dict(knots=[dict(time_s=0,value=1),dict(time_s=1e-20,value=0)],outside='reject'))]
   for option in invalid:
    try:s.call('transient_probe',dict(path='model.json',**option))
    except Refusal:check(True,'Strict transient schedule refused')
    else:raise AssertionError('Bad schedule admitted '+str(option))
   check(s.call('session_state',{})==state and s.call('read_result',dict(expected_revision=s.revision))==saved,'Probe/refusal preserve static owner');again=s.call('transient_probe',dict(path='model.json',**options));check(again==forced,'Deterministic repeat after refusal')
   # Actual MCP uses the same native command. CLI defaults map to the same probe.
   ordinary=s.call('transient_probe',dict(path='model.json'));cli=json.loads(subprocess.check_output([str(args.binary),'--input-root',str(root),'transient-probe','model.json']));check(cli==ordinary,'CLI parity')
   requests=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='SS7',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list'),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='transient_probe',arguments=dict(path='model.json')))]
   response=subprocess.run([str(args.binary),'--input-root',str(root),'mcp-stdio'],input=''.join(json.dumps(x)+'\n' for x in requests),capture_output=True,text=True,check=True);replies=[json.loads(x) for x in response.stdout.splitlines()];tool=next(t for t in replies[1]['result']['tools'] if t['name']=='transient_probe');check(tool['annotations']['readOnlyHint'],'Ephemeral probe read-only owner annotation');check(replies[2]['result']['structuredContent']==ordinary,'MCP/agent parity')
   cases.append(dict(fixture=fixture,free=n,refinement_errors=errors,damped_max_error=float(np.max(np.abs(modal-expected))),seconds=seconds,maximum_step_residual=result['maximum_step_relative_residual'],maximum_energy_balance_error_j=result['maximum_energy_balance_error_j']))
 # Short distinct mappings: orthotropic axes and rigid exact-region distributors.
 short_models=[('orthotropic_plate',plate(4,4,support='clamped',orthotropic=orthotropic(),angle=.31))]
 for profile in ['membrane_2d','plate_2d']:
  model=chain(profile,count=2,nx=2,ny=2)
  for region in model['regions']:region['rigid']=True
  model['region_supports'][0]['reference']=True
  if profile=='membrane_2d':
   model['region_supports'][0]['dof_mask']=7
   for joint in model['attachments']:joint['dof_mask']=7
  short_models.append(('reference_'+profile,model))
 for name,model in short_models:
  print('Qualifying',name,flush=True);(root/'model.json').write_text(json.dumps(model));(args.output/(name+'.json')).write_text(json.dumps(model,indent=2))
  with NativeSession(args.binary,root) as s:
   base=s.call('dynamic_baseline',dict(path='model.json'));omega=math.sqrt(base['modes'][0]['eigenvalue']);n=base['free_coordinates'];initial=dict(kind='authored',u=[.001*x for x in base['modes'][0]['reduced_vector']],v=[0]*n);history=dict(knots=[dict(time_s=0,value=0),dict(time_s=10,value=0)],outside='hold');options=dict(dt_s=2*math.pi/omega/160,steps=160,sample_every=8,initial=initial,history=history,damping=dict(alpha_m=.04*omega,beta_k=0));result,seconds=run(s,base,options);check(result['samples'][-1]['dissipated_work_j']>0,'Reference/orthotropic damping');cases.append(dict(fixture=name,free=n,seconds=seconds,maximum_step_residual=result['maximum_step_relative_residual']))
report=dict(status='pass',scope='SS7.7–SS7.8',ss7_qualified=False,checks=checks,cases=cases,native=identity(args.binary),numpy=np.__version__,contract=contract,decimal_reference_sha256=hashlib.sha256((ROOT/'tests/ss7_decimal_reference.py').read_bytes()).hexdigest(),test_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest());(args.output/'report.json').write_text(json.dumps(report,indent=2)+'\n');print('SS7 transient',len(cases),'cases',checks,'independent/transport checks PASS')
