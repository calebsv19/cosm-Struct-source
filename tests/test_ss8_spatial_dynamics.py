"""Spatial dynamic checkpoint: modal, transient, massless admission and ownership.
NumPy is an optional qualification dependency; never a runtime solver.
"""
import argparse,copy,json,math,sys,tempfile
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from ss4.native import NativeSession
from ss4.contracts import Refusal
from ss8_frame_models import cantilever,rotated,connector
from ss8_shell_models import plate,corner,mixed,box,distributor,orthotropic

def main():
 p=argparse.ArgumentParser();p.add_argument('--binary',required=True);p.add_argument('--output',required=True);args=p.parse_args();results=[];checks=0
 def check(x):
  nonlocal checks
  checks+=1;assert x
 with tempfile.TemporaryDirectory(prefix='ss8-dynamics-') as temp:
  root=Path(temp)
  def save(name,m):path=root/(name+'.json');path.write_text(json.dumps(m));return path.name
  def baseline(s,name,m,**kw):return s.call('dynamic_baseline',dict(path=save(name,m),spatial=True,**kw))
  for name,model in [('frame',cantilever()),('shell',plate(2,support='cantilever')),('ortho',orthotropic(plate(2,support='cantilever'))),('corner',corner(1)),('mixed',mixed(1)),('elastic',mixed(1,True)),('box',box(1)),('reference',distributor()),('released',dict(cantilever(),members=[dict(cantilever()['members'][0],release_b=4)])),('offset',connector(offset=True))]:
   with NativeSession(args.binary,root) as s:
    if name=='released':model['loads'][0]['values'][5]=0
    print('checking',name,flush=True);b=baseline(s,name,model,mode_count=6);n=b['free_coordinates'];K=np.array(b['stiffness']).reshape(n,n);M=np.array(b['mass']).reshape(n,n);T=np.zeros((b['coordinates'],n))
    for i,row in enumerate(b['expansion']):
     for j,x in row:T[i,int(j)]=x
    check(np.allclose(K,K.T,rtol=1e-10,atol=1e-6));check(np.allclose(M,M.T,rtol=1e-10,atol=1e-12));L=np.linalg.cholesky(M);A=np.linalg.solve(L,K);A=np.linalg.solve(L,A.T).T;vals=np.linalg.eigvalsh(A)
    frequencies=[x['frequency_hz'] for x in b['modes']];check(np.allclose(np.array(frequencies),np.sqrt(vals[:6])/(2*np.pi),rtol=2e-8));check(b['modal_mass_orthogonality_error']<1e-8)
    dense=copy.deepcopy(model);dense['materials'][0]['density_kg_m3']*=4;bd=baseline(s,name+'dense',dense,mode_count=6);check(np.allclose([x['frequency_hz'] for x in bd['modes']],np.array(frequencies)/2,rtol=2e-8))
    # Shared immutable owner survives a failed replacement and stale/invalid steps.
    opened=s.call('dynamic_open',dict(path=name+'.json',spatial=True,period=dict(numerator=1,denominator=10000),steps=100,expected_tick=0,initial=dict(kind='preload')))
    initial=opened['checkpoint'];read=s.call('dynamic_read',dict(expected_tick=0,inspection=True));check(read['inspection']['spatial'])
    for wrong in [dict(path=name+'.json',spatial=False,period=dict(numerator=1,denominator=10000),steps=100,expected_tick=0),dict(path=name+'.json',spatial=True,period=dict(numerator=1,denominator=10000),steps=100,expected_tick=0,masses=[dict(node=model['nodes'][0]['id'],mass_kg=1,offset_m=[0,0,0],inertia_kg_m2=[1,0,0,0,.1,0,0,0,.1])])]:
     try:s.call('dynamic_open',wrong);raise AssertionError('accepted invalid replacement')
     except Refusal:check(s.call('dynamic_read',dict(expected_tick=0))['checkpoint']==initial)
    s.call('dynamic_advance',dict(expected_tick=0,ticks=32));mid=s.call('dynamic_read',dict(expected_tick=32,inspection=True,forces=True));s.call('dynamic_advance',dict(expected_tick=32,ticks=32));end=s.call('dynamic_read',dict(expected_tick=64,inspection=True,forces=True));check(abs(end['checkpoint']['state']['reduced_energy_balance_j'])<1e-8)
    s.call('dynamic_restore',dict(expected_tick=64,checkpoint=mid['checkpoint']));s.call('dynamic_advance',dict(expected_tick=32,ticks=32));check(s.call('dynamic_read',dict(expected_tick=64,inspection=True,forces=True))==end)
    corrupt=copy.deepcopy(mid['checkpoint']);corrupt['state']['a'][0]+=1
    try:s.call('dynamic_restore',dict(expected_tick=64,checkpoint=corrupt));raise AssertionError('corrupt restore')
    except Refusal:check(s.call('dynamic_read',dict(expected_tick=64,inspection=True,forces=True))==end)
    # Modal authored ringdown and passive damping, finite forcing, rational time.
    s.call('dynamic_close',dict(expected_tick=64));eligible=next((mode for mode in b['modes'] if mode['initial_displacement_admissible']),None);check(eligible is not None);u=(np.array(eligible['reduced_vector'])*1e-5).tolist();ring=s.call('dynamic_open',dict(path=name+'.json',spatial=True,period=dict(numerator=1,denominator=100000),steps=64,expected_tick=0,history=dict(outside='hold',knots=[dict(time_s=0,value=0),dict(time_s=1,value=0)]),initial=dict(kind='authored',u=u,v=[0]*n)))
    s.call('dynamic_advance',dict(expected_tick=0,ticks=64));rend=s.call('dynamic_read',dict(expected_tick=64));theta=2*math.atan(1e-5*2*math.pi*eligible['frequency_hz']/2);check(np.allclose(rend['checkpoint']['state']['u'],np.array(u)*math.cos(64*theta),rtol=1e-5,atol=1e-13))
    # Zero displacement with a velocity in a drilling-dominated direction is
    # initially admissible. Its first offending candidate must roll back tick,
    # physical state and rational time, not merely fail later field inspection.
    rejected=next((mode for mode in b['modes'] if not mode['initial_displacement_admissible']),None)
    if rejected:
     s.call('dynamic_close',dict(expected_tick=64));s.call('dynamic_open',dict(path=name+'.json',spatial=True,period=dict(numerator=1,denominator=100000),steps=2,expected_tick=0,history=dict(outside='hold',knots=[dict(time_s=0,value=0),dict(time_s=1,value=0)]),initial=dict(kind='authored',u=[0]*n,v=(np.array(rejected['reduced_vector'])*1e-5).tolist())))
     before=s.call('dynamic_read',dict(expected_tick=0,forces=True))
     try:s.call('dynamic_advance',dict(expected_tick=0,ticks=1));raise AssertionError('drilling candidate admitted')
     except Refusal as error:check('drilling' in str(error).lower());check(s.call('dynamic_read',dict(expected_tick=0,forces=True))==before)
    results.append(dict(case=name,free=n,massless=b['condensed_massless_coordinates'],frequencies_hz=frequencies,rejected_initial_mode_directions=sum(not mode['initial_displacement_admissible'] for mode in b['modes'])))
  # Proper rotation covariance includes arbitrary shell normals and semidefinite
  # rotary inertia; all restraints here are complete fixed nodes.
  for name,m in [('frame',cantilever()),('shell',plate(2,support='cantilever')),('ortho',orthotropic(plate(2,support='cantilever'))),('corner',corner(1)),('mixed',mixed(1))]:
   with NativeSession(args.binary,root) as session:
    b=baseline(session,'rotatebase',m,mode_count=6);rb=baseline(session,'rotated',rotated(m,.71),mode_count=6);check(np.allclose([z['frequency_hz'] for z in rb['modes']],[z['frequency_hz'] for z in b['modes']],rtol=2e-7));check(rb['condensed_massless_coordinates']==b['condensed_massless_coordinates'])
  # Euler-Bernoulli first bending frequency converges with mesh subdivision.
  errors=[]
  for cells in (1,2,4):
   m=cantilever();m['nodes']=[dict(id='n'+str(i),xyz_m=[2*i/cells,0,0]) for i in range(cells+1)];m['members']=[dict(m['members'][0],id='beam'+str(i),node_a='n'+str(i),node_b='n'+str(i+1)) for i in range(cells)];m['supports'][0]['node']='n0';m['loads'][0]['target']='n'+str(cells)
   with NativeSession(args.binary,root) as session:b=baseline(session,'beamrefine',m,mode_count=1)
   exact=1.875104068711961**2/(2*math.pi*4)*math.sqrt(1e10*m['sections'][0]['iz_m4']/(600*.02));errors.append(abs(b['modes'][0]['frequency_hz']/exact-1))
  check(errors[2]<errors[1]<errors[0]);check(errors[2]<1e-4)
  # All six support channels, plus actual shell massless-support drive.
  for name,m in [('driveframe',cantilever()),('driveshell',plate(1,support='cantilever'))]:
   path=save(name,m)
   for component in range(6):
    with NativeSession(args.binary,root) as s:
     motions=[dict(support_id=m['supports'][0]['id'],component=component,history=dict(interpolation='smooth',outside='hold',knots=[dict(time_s=0,value=0),dict(time_s=.01,value=1e-6)]))]
     o=s.call('dynamic_open',dict(path=path,spatial=True,expected_tick=0,period=dict(numerator=1,denominator=100000),steps=64,support_motions=motions,damping=dict(alpha_m=.1,beta_k=1e-6)));s.call('dynamic_advance',dict(expected_tick=0,ticks=64));end=s.call('dynamic_read',dict(expected_tick=64,forces=True));state=end['checkpoint']['state'];check(state['relative_residual']<1e-10);check(abs(state['full_energy_balance_j']-state['support_quadrature_defect_j'])<1e-9)
  # Simply supported plate fundamental continuum frequency and refinement.
  refinement=[]
  for ortho in (False,True):
   errors=[]
   for nx in (4,8):
    model=plate(nx,ortho=ortho,pressure=0);mat=model['materials'][0];t=.02;rho=mat['density_kg_m3']
    if ortho:
     nu=mat['nu_xy'];E=mat['ex_pa'];Ey=mat['ey_pa'];den=1-nu*nu*Ey/E;D11=E*t**3/(12*den);D22=Ey*t**3/(12*den);D12=nu*Ey*t**3/(12*den);D66=mat['gxy_pa']*t**3/12;expected=math.pi**2*math.sqrt((D11+2*(D12+2*D66)+D22)/(rho*t))/(2*math.pi)
    else:expected=math.pi*math.sqrt(mat['youngs_modulus_pa']*t*t/(12*rho*(1-mat['poisson_ratio']**2)))
    with NativeSession(args.binary,root) as s:b=baseline(s,'navier'+str(ortho)+str(nx),model,mode_count=1)
    error=abs(b['modes'][0]['frequency_hz']/expected-1);errors.append(error)
   check(errors[1]<errors[0]);check(errors[1]<.03);refinement.append(dict(orthotropic=ortho,relative_errors=errors))
  # A constant load in a single physical frame mode has an independent closed
  # form with mass-proportional viscous damping. Check second-order dt convergence.
  forcing_errors=[]
  m=cantilever()
  with NativeSession(args.binary,root) as session:b=baseline(session,'forcedbase',m,mode_count=6)
  n=b['free_coordinates'];M=np.array(b['mass']).reshape(n,n);phi=np.array(b['modes'][0]['reduced_vector']);omega=2*math.pi*b['modes'][0]['frequency_hz'];q0=1e-5;F=(omega*omega*q0*M@phi).tolist();m['loads'][0]['values']=F;path=save('forcedmodal',m);alpha=.4;endtime=.1;wd=math.sqrt(omega*omega-alpha*alpha/4);expected=q0*(1-math.exp(-alpha*endtime/2)*(math.cos(wd*endtime)+alpha/(2*wd)*math.sin(wd*endtime)))
  for denominator in (1000,2000,4000):
   with NativeSession(args.binary,root) as session:
    steps=denominator//10;session.call('dynamic_open',dict(path=path,spatial=True,expected_tick=0,period=dict(numerator=1,denominator=denominator),steps=steps,damping=dict(alpha_m=alpha)));tick=0
    while tick<steps:
     count=min(64,steps-tick);end=session.call('dynamic_advance',dict(expected_tick=tick,ticks=count));tick+=count
    u=np.array(end['checkpoint']['state']['u']);q=float(phi@M@u);forcing_errors.append(abs(q/expected-1));check(end['checkpoint']['state']['full_dissipated_work_j']>=0)
  check(forcing_errors[2]<forcing_errors[1]/3<forcing_errors[0]/9);check(forcing_errors[2]<.001)
  # Direct point drilling torque has no invented inertia; failed admission is explicit.
  bad=plate(1,support='cantilever',pressure=0);bad['loads'].append(dict(id='drill',kind=0,target=bad['nodes'][-1]['id'],local=0,values=[0,0,0,0,0,1]))
  with NativeSession(args.binary,root) as s:
   try:baseline(s,'drill',bad);raise AssertionError('drill load admitted')
   except Refusal as e:check('zero-inertia' in str(e))
 Path(args.output).write_text(json.dumps(dict(checks=checks,cases=results,navier_refinement=refinement,forced_modal_relative_errors=forcing_errors),indent=2)+'\n');print('SS8 spatial dynamics:',checks,'checks')
if __name__=='__main__':main()
