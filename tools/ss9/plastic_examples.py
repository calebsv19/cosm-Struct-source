"""Produce real Thermal observations and explicit illustrative plastic-beam mappings."""
from pathlib import Path
from ss4.contracts import encode, decode, digest, require
from .thermal_source import ThermalValidator, THERMAL_LIMIT
from .plastic_contract import SCHEMA

def create(root,binary,steps=60):
 root=Path(root).resolve();require(root.is_dir() and not any(root.iterdir()),'Examples require an empty workspace')
 require(steps in (30,60),'Qualified demonstrator grids are30 or60 steps')
 scenario=dict(schema='thermal-assembly-v2',name='Illustrative heat and cool plastic member',area_m2=.002,step_num=6000//steps,step_den=1,steps=steps,assembly_id='plastic-member',axis='along_member',
  power_schedule=[dict(end_step=steps//3,power_w=[500]),dict(end_step=steps,power_w=[0])],
  layers=[dict(id='member',source='Illustrative constant thermal properties; independent mechanical law',cells=1,thickness_m=1,min_k=250,max_k=600,cv_min=2e6,cv_max=2e6,k_min=5000,k_max=5000,initial_k=293.15,power_w=0,contact_left=0)],
  ends=[dict(kind=2,temperature_k=293.15,h_w_m2_k=1000,contact_m2_k_w=0)]*2)
 owner=ThermalValidator(binary)
 try:
  owner.call('inspect',{});owner.call('replace',{'scenario':scenario});owner.call('step',{'steps':steps});owner.call('result_export',{'path':str(root/'temperature-history.json')})
 finally:owner.close()
 raw=(root/'temperature-history.json').read_bytes();trace=decode(raw,THERMAL_LIMIT)['payload']['trace'];(root/'thermal-scenario.json').write_bytes(encode(scenario))
 for kind in ['free','restrained','loaded','elastic']:
  model=dict(length_m=[1],fibers=[dict(y_m=y,area_m2=.001,E_pa=200e9,yield_pa=150e6 if kind!='elastic' else 2e9,hardening_pa=20e9) for y in [-.05,.05]],fixed=[True,True,True,kind!='free',kind=='restrained',kind=='restrained'])
  template=dict(schema='structural_sim_beam_history_v1',title='TS9 '+kind+' heated member',model=model,thermal=dict(reference_k=[293.15]*2,expansion_per_k=[12e-6]*2),steps=[])
  model_raw=encode(template);(root/(kind+'-template.json')).write_bytes(model_raw);commands=[]
  for i in range(steps+1):
   # Absolute moments at exact producer samples; heat under load, cool, unload.
   factor=min(1,i/(steps/6)) if i<=steps*5/6 else (steps-i)/(steps/6)
   commands.append(dict(sample=i,label='sample '+str(i),load=[0,0,0,0,0,13000*factor if kind in ('loaded','elastic') else 0],displacement=[0]*6))
  spec=dict(schema=SCHEMA,request_id=kind,model_path=kind+'-template.json',model_sha256=digest(model_raw),result_path='temperature-history.json',result_sha256=digest(raw),engine=trace['engine'],scenario_digest_fnv1a64=trace['scenario_digest_fnv1a64'],assembly_id=scenario['assembly_id'],axis='along_member',cells=trace['spatial']['cells'],steps=commands)
  (root/(kind+'.json')).write_bytes(encode(spec))
 return trace
