"""Explicitly authored slender bridge fixture; never a general inferred mapping."""
from pathlib import Path
from ss4.contracts import encode, decode, digest, require
from .mapping import SCHEMA
from .thermal_source import ThermalValidator, THERMAL_LIMIT

def create(workspace, thermal_binary):
 """Write NEW files for the documented example in an existing empty workspace."""
 root=Path(workspace).resolve();require(root.is_dir() and not any(root.iterdir()),'Example requires empty workspace')
 repo=Path(__file__).resolve().parents[2]
 scenario=decode((repo/'examples/thermal_history_scenario.json').read_bytes())
 model_raw=(repo/'examples/thermal_slender_member.json').read_bytes()
 owner=ThermalValidator(thermal_binary)
 try:
  owner.call('inspect',{});owner.call('replace',{'scenario':scenario});owner.call('step',{'steps':60})
  owner.call('result_export',{'path':str(root/'temperature-history.json')})
 finally:owner.close()
 raw=(root/'temperature-history.json').read_bytes();trace=decode(raw,THERMAL_LIMIT)['payload']['trace']
 (root/'template.json').write_bytes(model_raw)
 spec=dict(schema=SCHEMA,request_id='slender-cycle',model_path='template.json',model_sha256=digest(model_raw),
           result_path='temperature-history.json',result_sha256=digest(raw),engine=trace['engine'],
           scenario_digest_fnv1a64=trace['scenario_digest_fnv1a64'],assembly_id=scenario['assembly_id'],axis='along_member',
           cells=trace['spatial']['cells'],layers=[dict(layer_id='layer-1',material='mat',section='sec',
           stress_free_temperature_k=293.15,expansion_per_k=12e-6)],samples=[0,20,40,60],load_factor=1)
 (root/'mapping.json').write_bytes(encode(spec));return spec
