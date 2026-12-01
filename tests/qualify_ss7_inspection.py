"""Independent accepted-state field/section laws and decimation-proof limits."""
import argparse,copy,json,math,sys,tempfile
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.native import NativeSession,identity
from ss4.contracts import encode,digest,Refusal
from ss4.storage import Workspace
from ss7.engine import run
from ss7.inspection import history,inspect,region
from ss7.metrics import extend
from ss6_qualification_models import chain
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);checks=0;rows=[]
def check(v,message):
 global checks
 checks+=1;assert v,message
def close(x,y):check(abs(x-y)<=1e-9+1e-8*max(abs(x),abs(y)),'Independent field '+str((x,y)))
fixtures=['cantilever_nodal','uniform_supported_span','elastic_gravity_frame','membrane_tension','plate_orthotropic','ss6_membrane_three_panel','ss6_connected_plate_patch','reference_membrane','reference_plate']
with tempfile.TemporaryDirectory(prefix='ss7-fields-') as td:
 root=Path(td);ws=Workspace(root)
 for name in fixtures:
  print('Inspection',name,flush=True)
  model=chain('membrane_2d' if name.endswith('membrane') else 'plate_2d',count=2,nx=2,ny=2) if name.startswith('reference_') else json.loads((ROOT/'examples'/(name+'.json')).read_bytes())
  if name.startswith('reference_'):
   for region_ in model['regions']:region_['rigid']=True
   model['region_supports'][0]['reference']=True
   if model['profile']=='membrane_2d':
    model['region_supports'][0]['dof_mask']=7
    for joint in model['attachments']:joint['dof_mask']=7
  for p_ in model['panels']:p_['divisions_x']=2;p_['divisions_y']=2;p_['displacement_limit_m']=1e-6
  for member in model['members']:member['deflection_limit_m']=1e-6
  raw=encode(model);(root/'model.json').write_bytes(raw);(a.output/(name+'.json')).write_bytes(raw)
  with NativeSession(a.binary,root) as s:
   opened=s.call('dynamic_open',dict(path='model.json',expected_tick=0,period=dict(numerator=1,denominator=100000),steps=12));order=opened['full_order'];mesh=opened.get('mesh');count=0
   if name=='uniform_supported_span':
    s.call('dynamic_close',dict(expected_tick=0));s.call('dynamic_open',dict(path='model.json',expected_tick=0,period=dict(numerator=1,denominator=100000),steps=12,history=dict(knots=[dict(time_s=0,value=0),dict(time_s=.001,value=1)],outside='hold')));zero=s.call('dynamic_read',dict(expected_tick=0,inspection=True));check(all(abs(v)<1e-12 for p_ in zero['inspection']['points'] if p_['kind']==1 for v in p_['stress_pa']),'Zero load phase does not seed released member stress')
   for tick in range(1,13):
    s.call('dynamic_advance',dict(expected_tick=tick-1,ticks=1));before=s.call('dynamic_read',dict(expected_tick=tick));value=s.call('dynamic_read',dict(expected_tick=tick,forces=True,inspection=True));check(s.call('dynamic_read',dict(expected_tick=tick))==before,'Inspection does not mutate state');points=value['inspection']['points'];nodes={v['id']:v for v in points if v['kind']==0};count=len(points)
    for point in points:
     if point['kind']==0:
      indexes=[i for i,v in enumerate(order) if v['id']==point['id'] and v['kind'] in (0,3,4)]
      for j,index in enumerate(indexes):
       for key in ('u','v','a','constraint'):close(point[key][j],value['full'][key][index])
     if point['kind']==1:
      member=next(v for v in model['members'] if v['id']==point['id']);ends=[next(p_ for p_ in points if p_['kind']==1 and p_['id']==point['id'] and p_['index']==j) for j in [0,1]];xy=[next(n for n in model['nodes'] if n['id']==member['node_'+side]) for side in ['a','b']];dx=xy[1]['x_m']-xy[0]['x_m'];dy=xy[1]['y_m']-xy[0]['y_m'];L=math.hypot(dx,dy);co=dx/L;sn=dy/L;local=[[co*e['u'][0]+sn*e['u'][1],-sn*e['u'][0]+co*e['u'][1],e['u'][2]] for e in ends];t=((point['x_m']-xy[0]['x_m'])*co+(point['y_m']-xy[0]['y_m'])*sn)/L;mat=next(m for m in model['materials'] if m['id']==member['material']);sec=next(s_ for s_ in model['sections'] if s_['id']==member['section']);E=mat['youngs_modulus_pa'];curvature=((12*t-6)*local[0][1]+L*(6*t-4)*local[0][2]+(6-12*t)*local[1][1]+L*(6*t-2)*local[1][2])/L**2;axial=E*(local[1][0]-local[0][0])/L
      close(point['stress_pa'][0],axial+E*curvature*sec['height_m']/2);close(point['stress_pa'][1],axial-E*curvature*sec['height_m']/2)
     if point['kind']==2:
      cell=next(c for c in mesh['cells'] if c['id']==point['id']);panel=next(p_ for p_ in model['panels'] if p_['id']==point['panel_id']);mat=next(m for m in model['materials'] if m['id']==panel['material']);xy=[next(n for n in mesh['nodes'] if n['id']==id) for id in cell['node_ids']];q=point['index'];x=(1 if q&1 else -1)/math.sqrt(3);y=(1 if q&2 else -1)/math.sqrt(3);sx=[-1,1,1,-1];sy=[-1,-1,1,1];dx=[sx[i]*(1+sy[i]*y)/4 for i in range(4)];dy=[sy[i]*(1+sx[i]*x)/4 for i in range(4)];j00=sum(dx[i]*xy[i]['x_m'] for i in range(4));j01=sum(dx[i]*xy[i]['y_m'] for i in range(4));j10=sum(dy[i]*xy[i]['x_m'] for i in range(4));j11=sum(dy[i]*xy[i]['y_m'] for i in range(4));det=j00*j11-j01*j10;gx=[(j11*dx[i]-j01*dy[i])/det for i in range(4)];gy=[(-j10*dx[i]+j00*dy[i])/det for i in range(4)];u=[nodes[id]['u'] for id in cell['node_ids']];plate=model['profile']=='plate_2d'
      strain=[-sum(gx[i]*u[i][2] for i in range(4)),sum(gy[i]*u[i][1] for i in range(4)),sum(gx[i]*u[i][1]-gy[i]*u[i][2] for i in range(4))] if plate else [sum(gx[i]*u[i][0] for i in range(4)),sum(gy[i]*u[i][1] for i in range(4)),sum(gx[i]*u[i][1]+gy[i]*u[i][0] for i in range(4))]
      for v,w in zip(point['strain'],strain):close(v,w)
      angle=panel.get('material_angle_rad',0);c=math.cos(angle);sn=math.sin(angle);ex,ey,gamma=strain;local=[c*c*ex+sn*sn*ey+c*sn*gamma,sn*sn*ex+c*c*ey-c*sn*gamma,2*c*sn*(ey-ex)+(c*c-sn*sn)*gamma];ortho='orthotropic' in mat;mat=dict(mat,**mat.get('orthotropic',{}));E=mat.get('youngs_modulus_pa',0);nu=mat.get('poisson_ratio',0);E1=mat['ex_pa'] if ortho else E;E2=mat['ey_pa'] if ortho else E;G=mat['gxy_pa'] if ortho else E/2/(1+nu);nu12=mat['nu_xy'] if ortho else nu;den=1-nu12*nu12*E2/E1;scale=panel['thickness_m']/2 if plate else 1;stress=[(E1*local[0]+nu12*E2*local[1])/den*scale,(nu12*E2*local[0]+E2*local[1])/den*scale,G*local[2]*scale]
      for v,w in zip(point['material_stress_pa'],stress):close(v,w)
     if point['kind']==3 and point['force_assessed']:
      joint=next((c for c in model['connections'] if c['id']==point['id']),None)
      if joint:
       for j in range(3):close(point['joint_force'][j],joint['stiffness'][j]*point['u'][j] if joint['dof_mask']&(1<<j) else 0)
   check(count>0,'Physical inspection locations');rows.append(dict(name=name,points=count))
 # A free vibration reaches its first displacement/stress extremum between the
 # two deliberately sparse output samples. Every-step envelope must retain it.
 model=json.loads((ROOT/'examples/cantilever_nodal.json').read_bytes());model['loads']=[];model['gravity_m_s2']=[0,0,0];raw=encode(model);(root/'model.json').write_bytes(raw)
 with NativeSession(a.binary,root) as s:base=s.call('dynamic_baseline',dict(path='model.json',mode_count=1))
 T=1/base['modes'][0]['frequency_hz'];steps=round(T*100000);u=[0.]*base['free_coordinates'];v=[x*.01 for x in base['modes'][0]['reduced_vector']];config=dict(period=dict(numerator=1,denominator=100000),steps=steps,initial=dict(kind='authored',u=u,v=v));request=dict(schema='structural_sim_dynamic_run_v1',request_id='sparse_peak',model_path='model.json',model_sha256=digest(raw),config=config,sample_every=steps,segment_steps=16)
 saved=run(ws,a.binary,encode(request));h=history(ws,'sparse_peak','initial');peak=saved['governing']['utilization']['maximum'];check(0<peak['tick']<steps,'Governing tick retained between sparse outputs');check(peak['tick'] not in [x['state']['tick'] for x in h['frames']],'Unsaved peak stays explicitly unsaved');observed=max(extend({},x['state'],x['inspection'])['utilization']['maximum']['value'] for x in h['frames']);check(peak['value']>observed*2,'Decimation cannot hide governing utilization')
 with patch('ss4.native.NativeSession',side_effect=AssertionError('offline read used solver')):
  check(inspect(ws,'sparse_peak','initial',steps)['state']==saved['checkpoint']['state'],'Offline accepted checkpoint parity');check(region(ws,'sparse_peak','initial',steps,'','stress_pa',0,[-1,-1,3,3])['locations'],'Localized retained field read')
 try:inspect(ws,'sparse_peak','initial',peak['tick'])
 except Refusal:check(True,'Unsaved tick refuses invented interpolation')
 else:raise AssertionError('Unsaved governing tick fabricated')
 (a.output/'history.json').write_bytes(encode(h));(a.output/'report.json').write_bytes(encode(dict(status='pass',checks=checks,cases=rows,native=identity(a.binary),governing=peak,sparse_output_peak=observed,steps=steps,ss7_qualified=False)))
print('SS7 physical inspection',checks,'checks PASS')
