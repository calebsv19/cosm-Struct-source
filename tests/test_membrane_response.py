"""SS2.1-9 implementation checks; SS2.10 qualification lives in separate optional reference tools."""
import argparse,copy,json,math,pathlib,subprocess,tempfile,time
parser=argparse.ArgumentParser();parser.add_argument('--binary',required=True);parser.add_argument('--output');args=parser.parse_args();binary=str(pathlib.Path(args.binary).resolve());checks=0

def check(value):
 global checks;checks+=1;assert value,checks

def near(a,b,floor=1e-10):return abs(a-b)<=floor+1e-6*abs(b)
def seed(nx=2,ny=2):
 return dict(schema='structural_sim_model_v1',profile='membrane_2d',length_unit='m',gravity_m_s2=[0,0,0],nodes=[dict(id=n,x_m=x,y_m=y) for n,x,y in [('a',0,0),('b',2,0),('c',2,1),('d',0,1)]],materials=[dict(id='mat',youngs_modulus_pa=10e9,poisson_ratio=.25,density_kg_m3=600,allowable_tension_pa=10e6,allowable_compression_pa=10e6,allowable_shear_pa=10e6)],sections=[],members=[],panels=[dict(id='panel',nodes=['a','b','c','d'],material='mat',thickness_m=.02,divisions_x=nx,divisions_y=ny)],supports=[dict(id='origin',node='a',dof_mask=2)],connections=[],loads=[dict(id='traction',target='right',kind='edge_traction',components=[1e6,0,0,0,0,0],pressure_pa=0)],regions=[dict(id='left',panel='panel',edge=3,start=0,end=1),dict(id='right',panel='panel',edge=1,start=0,end=1)],region_supports=[dict(id='slide',region='left',dof_mask=1)],attachments=[])
def shear():
 m=seed();m['region_supports']=[];m['supports']=[dict(id='origin',node='a',dof_mask=3),dict(id='roller',node='b',dof_mask=2)];m['regions']=[dict(id='edge'+str(i),panel='panel',edge=i,start=0,end=1) for i in range(4)];m['loads']=[dict(id='load'+str(i),target='edge'+str(i),kind='edge_traction',components=v+[0,0,0,0],pressure_pa=0) for i,v in enumerate([[-1e6,0],[0,1e6],[1e6,0],[0,-1e6]])];return m
def joined(n=2,rigid=False):
 m=seed(n,n);m['nodes'] += [dict(id=n,x_m=x,y_m=y) for n,x,y in [('e',2,0),('f',4,0),('g',4,1),('h',2,1)]];m['panels'] += [dict(id='panel_b',nodes=['e','f','g','h'],material='mat',thickness_m=.02,divisions_x=n,divisions_y=n)]
 m['regions'] += [dict(id='join_b',panel='panel_b',edge=3,start=0,end=1,rigid=rigid),dict(id='far',panel='panel_b',edge=1,start=0,end=1,rigid=rigid)];m['regions'][1]['rigid']=rigid;m['loads'][0]['target']='far';m['attachments']=[dict(id='joint',region_a='right',region_b='join_b',kind='elastic',dof_mask=7 if rigid else 3,stiffness=[1e8,1e8,1e8 if rigid else 0])];return m
fixtures={'membrane_tension':seed(),'membrane_shear':shear(),'membrane_two_panel':joined()}
o=seed();o['materials'][0]['orthotropic']=dict(ex_pa=20e9,ey_pa=5e9,gxy_pa=2e9,nu_xy=.25,allowable_y_tension_pa=10e6,allowable_y_compression_pa=10e6);o['panels'][0]['material_angle_rad']=.3;fixtures['membrane_orthotropic']=o
thick=seed();thick['panels'][0]['thickness_m']=.04;fixtures['membrane_thick']=thick
if args.output:
 out=pathlib.Path(args.output);out.mkdir(parents=True,exist_ok=True)
 for name,m in fixtures.items():(out/(name+'.json')).write_text(json.dumps(m,indent=2)+'\n')
with tempfile.TemporaryDirectory(prefix='structural-membrane-') as temp:
 root=pathlib.Path(temp)
 def call(m,command='solve-static',code=0):
  path=root/'model.json';path.write_text(json.dumps(m));p=subprocess.run([binary,'--input-root',temp,command,str(path)],capture_output=True,text=True);check(p.returncode==code)
  if code:return json.loads(p.stderr.splitlines()[-1])
  return json.loads(p.stdout)
 r=call(seed());check(r['full_qualification'] is True);check(near(r['strain_energy_j'],2));check(near(r['total_mass_kg'],24))
 for p in r['cells']:
  for q in p['points']:check(near(q['stress_sx_sy_txy_pa'][0],1e6,1e-2));check(abs(q['stress_sx_sy_txy_pa'][1])<1e-2)
 r=call(shear());check(near(r['strain_energy_j'],5))
 for n,coord in zip(r['nodes'],r['mesh']['nodes']):check(near(n['ux_m'],.00025*coord['y_m']));check(abs(n['uy_m'])<1e-10)
 for p in r['cells']:
  for q in p['points']:check(near(q['stress_sx_sy_txy_pa'][2],1e6,1e-2))
 for n in [1,3,6]:
  r=call(joined(n));check(near(r['attachments'][0]['relative_displacement_ux_uy_rz'][0],.0002));check(near(r['attachments'][0]['force_on_a_fx_fy_mz'][0],20000,1e-5));check(near(r['attachment_energy_j'],2))
  exact=joined(n);exact['attachments'][0].update(kind='rigid',stiffness=[0,0,0]);r=call(exact);check(not r['attachments'][0]['force_assessed']);check(abs(r['attachments'][0]['relative_displacement_ux_uy_rz'][0])<1e-10)
  per=joined(n);per['attachments'][0]['per_length']=True;r=call(per);check(near(r['attachments'][0]['relative_displacement_ux_uy_rz'][0],.0002))
 # rigid reference rotation: applied moment transfers through membrane force couples.
 m=joined(2,True);m['loads'][0].update(kind='region_resultant',components=[0,0,1000,0,0,0]);r=call(m);check(r['attachments'][0]['rotation_assessed']);check(near(r['attachments'][0]['relative_displacement_ux_uy_rz'][2],1e-5));check(near(r['attachments'][0]['force_on_a_fx_fy_mz'][2],1000,1e-5));check(r['moment_balance_nm']<1e-5)
 # Rotation covariance of isotropic and orthotropic affine tension, boundary normal support/load.
 for ortho in [False,True]:
  base=seed();
  if ortho:base['materials'][0]['orthotropic']=dict(ex_pa=20e9,ey_pa=5e9,gxy_pa=2e9,nu_xy=.25,allowable_y_tension_pa=10e6,allowable_y_compression_pa=10e6)
  ref=call(base);angle=.37;c=math.cos(angle);s=math.sin(angle);rot=copy.deepcopy(base)
  for n in rot['nodes']:x=n['x_m'];y=n['y_m'];n.update(x_m=c*x-s*y,y_m=s*x+c*y)
  rot['panels'][0]['material_angle_rad']=angle;rot['region_supports'][0]['edge_basis']=True;rot['loads'][0]['edge_basis']=True;r=call(rot);check(near(r['strain_energy_j'],ref['strain_energy_j']))
  for a,b in zip(r['nodes'],ref['nodes']):check(near(a['ux_m'],c*b['ux_m']-s*b['uy_m']));check(near(a['uy_m'],s*b['ux_m']+c*b['uy_m']))
 # Independent orthotropic compliance under a constant combined stress at general material angle.
 for angle in [0,.31,math.pi/2]:
  m=shear();sx,sy,tau=1e6,-.5e6,.3e6;c,s=math.cos(angle),math.sin(angle)
  m['materials'][0]['orthotropic']=dict(ex_pa=20e9,ey_pa=5e9,gxy_pa=2e9,nu_xy=.25,allowable_y_tension_pa=2e6,allowable_y_compression_pa=.2e6)
  m['panels'][0]['material_angle_rad']=angle
  for load,xy in zip(m['loads'],[[-tau,-sy],[sx,tau],[tau,sy],[-sx,-tau]]):load['components']=xy+[0,0,0,0]
  smx=c*c*sx+s*s*sy+2*c*s*tau;smy=s*s*sx+c*c*sy-2*c*s*tau;tm=-c*s*sx+c*s*sy+(c*c-s*s)*tau
  exm=smx/20e9-.25*smy/20e9;eym=-.25*smx/20e9+smy/5e9;gm=tm/2e9
  ex=c*c*exm+s*s*eym-c*s*gm;ey=s*s*exm+c*c*eym+c*s*gm;gamma=2*c*s*(exm-eym)+(c*c-s*s)*gm
  r=call(m)
  for n,coord in zip(r['nodes'],r['mesh']['nodes']):check(near(n['ux_m'],ex*coord['x_m']+gamma*coord['y_m']));check(near(n['uy_m'],ey*coord['y_m']))
  for cell in r['cells']:
   for q in cell['points']:
    for actual,expected in zip(q['stress_sx_sy_txy_pa'],[sx,sy,tau]):check(near(actual,expected,1e-2))
    for actual,expected in zip(q['material_stress_pa'],[smx,smy,tm]):check(near(actual,expected,1e-2))
 # Isotropic constitutive limit, signed compression and combined stress limits.
 m=seed();m['materials'][0]['orthotropic']=dict(ex_pa=10e9,ey_pa=10e9,gxy_pa=4e9,nu_xy=.25,allowable_y_tension_pa=10e6,allowable_y_compression_pa=10e6);m['panels'][0]['material_angle_rad']=.43;r=call(m);check(near(r['strain_energy_j'],2));check(near(r['nodes'][-1]['ux_m'],.0002))
 m=seed();m['loads'][0]['components'][0]=-1e6;m['materials'][0]['allowable_compression_pa']=.5e6;r=call(m);check(r['limits_exceeded']);check(near(r['panels'][0]['max_utilization'],2))
 # Length-two attachment distinguishes total stiffness from stiffness per length.
 m=joined();
 for node in m['nodes']:node['y_m']*=2
 m['attachments'][0]['per_length']=True;r=call(m);check(near(r['attachments'][0]['relative_displacement_ux_uy_rz'][0],.0002))
 m['attachments'][0]['per_length']=False;r=call(m);check(near(r['attachments'][0]['relative_displacement_ux_uy_rz'][0],.0004))
 # Consistent internal tie cycles count redundancy; stiffness extremes keep the declared spring law.
 m=joined();m['attachments'][0].update(kind='rigid',stiffness=[0,0,0]);m['attachments'].append(dict(m['attachments'][0],id='joint_duplicate'));r=call(m);check(r['redundant_constraints']>0)
 for k in [1e5,1e11]:
  m=joined();m['attachments'][0]['stiffness']=[k,k,0];r=call(m);check(near(r['attachments'][0]['relative_displacement_ux_uy_rz'][0],20000/k));check(near(r['attachments'][0]['force_on_a_fx_fy_mz'][0],20000,1e-4))
 # Relative limit excludes compliant joint rigid translation of second panel.
 m=joined();m['panels'][1].update(displacement_reference_region='join_b',displacement_limit_m=.0003);r=call(m);b=r['panels'][1];check(b['relative_reference']);check(b['max_relative_displacement_m']<b['max_displacement_m']);check(b['displacement_utilization']<1)
 # Nonmatching interface, duplicate restraints, free body and strict codec preservation.
 m=joined();m['panels'][1]['divisions_y']=3;check(call(m,code=3)['status']=='unsupported')
 m=seed();m['region_supports'].append(dict(id='duplicate',region='left',dof_mask=1));check(call(m,code=4)['status']=='invalid_model')
 m=seed();m['supports']=[];m['region_supports']=[];check(call(m,code=4)['status']=='underconstrained')
 m=seed();m['regions'][0]['unknown']=1;check(call(m,code=2)['status']=='invalid_model')
 m=seed();m['panels'][0]['divisions_x']=64;m['panels'][0]['divisions_y']=64;check(call(m,'mesh-inspect',2)['status']=='capacity')
 # Canonical model ordering preserves numeric/mesh identity while byte input identity changes.
 m=joined();r=call(m)
 for key in ['nodes','materials','panels','supports','regions','region_supports','attachments','loads']:m[key].reverse()
 rr=call(m);r.pop('input_fingerprint_fnv1a64');rr.pop('input_fingerprint_fnv1a64');check(r==rr)
 # Strict optional types, geometry quality, region alignment, material positivity and sample provenance.
 for field,value in [('divisions_x',2.5),('material_angle_rad','bad'),('displacement_reference_region','unknown')]:
  m=seed();m['panels'][0][field]=value;check(call(m,code=2)['status']=='invalid_model')
 m=seed();m['regions'][0]['start']=.1;check(call(m,code=2)['status']=='invalid_model')
 m=seed();m['regions'][0]['rigid']=1;check(call(m,code=2)['status']=='invalid_model')
 m=seed();m['materials'][0]['orthotropic']=dict(ex_pa=20e9,ey_pa=5e9,gxy_pa=2e9,nu_xy=3,allowable_y_tension_pa=1e6,allowable_y_compression_pa=1e6);check(call(m,code=2)['status']=='invalid_model')
 m=seed(1,1);m['nodes'][2]['x_m']=.001;check(call(m,'mesh-inspect',2)['status']=='invalid_model')
 # Nonrectangular affine patch and model/edge-basis traction parity (implementation patch only).
 m=shear();m['nodes'][2]['x_m']=2.3;m['nodes'][3]['x_m']=.2
 for i,load in enumerate(m['loads']):
  a=m['nodes'][i];b=m['nodes'][(i+1)%4];dx=b['x_m']-a['x_m'];dy=b['y_m']-a['y_m'];length=math.hypot(dx,dy);nx=dy/length;ny=-dx/length;load['components']=[1e6*ny,1e6*nx,0,0,0,0]
 r=call(m)
 for cell in r['cells']:
  for q in cell['points']:check(near(q['stress_sx_sy_txy_pa'][2],1e6,1e-2));check(abs(q['stress_sx_sy_txy_pa'][0])<1e-2)
 for i,load in enumerate(m['loads']):
  a=m['nodes'][i];b=m['nodes'][(i+1)%4];dx=b['x_m']-a['x_m'];dy=b['y_m']-a['y_m'];length=math.hypot(dx,dy);tx=dx/length;ty=dy/length;fx,fy=load['components'][:2];load.update(edge_basis=True,components=[fx*ty-fy*tx,fx*tx+fy*ty,0,0,0,0])
 rb=call(m);check(near(rb['strain_energy_j'],r['strain_energy_j']))
 # Partial edge has the exact selected resultant and moment.
 m=seed();m['regions'][1]['end']=.5;r=call(m);check(near(sum(v['fx_n'] for v in r['reactions']),-10000,1e-4));check(near(sum(v['moment_origin_nm'] for v in r['reactions']),2500,1e-4))
 # Explicit corner ownership and old nodal connection compatibility.
 m=joined();m['panels'][1]['nodes'][0]='b';m['supports'].append(dict(id='ambiguous',node='b',dof_mask=2));check(call(m,code=4)['status']=='invalid_model')
 m=joined();m['connections']=[dict(id='nodal_tie',node_a='b',node_b='e',kind='rigid',dof_mask=3,stiffness=[0]*6)];r=call(m);check(len(r['attachments'])==2)
 # Descriptor and solve resource limits are distinct; fully fixed assembly needs no solve coordinates.
 m=seed(44,44);m['regions'] += [dict(id='rigid'+str(i),panel='panel',edge=1,start=0,end=1,rigid=True) for i in range(64)];check(call(m,code=4)['status']=='capacity')
 m=seed(1,1);m['loads']=[];m['region_supports']=[];m['supports']=[dict(id='fixed'+v['id'],node=v['id'],dof_mask=3) for v in m['nodes']];r=call(m);check(r['free_coordinates']==0);check(r['strain_energy_j']==0)
 # Headless mesh inspector parity and actual bounded resource probe (no accuracy qualification).
 m=seed(8,8);start=time.monotonic();r=call(m);elapsed=time.monotonic()-start;mesh=call(m,'mesh-inspect');check(mesh==r['mesh']);check(r['scratch_bytes']<128*1024*1024)
 print(json.dumps(dict(checkpoint='SS2',assertions=checks,resource_probe=dict(divisions=[8,8],elapsed_s=elapsed,scratch_bytes=r['scratch_bytes']),full_qualification=True)))
