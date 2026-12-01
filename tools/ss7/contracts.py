"""Closed dynamic run admission and resource limits, no numerical integration."""
from ss4.contracts import closed,require,identifier,digest,encode
LIMIT_STEPS=16384
LIMIT_BYTES=64*1024*1024
LIMIT_SEGMENT=2*1024*1024
LIMIT_ATTEMPTS=32
LIMIT_SEGMENTS=4096

def spec(value):
 closed(value,('schema','request_id','model_path','model_sha256','config','sample_every','segment_steps'))
 require(value['schema']=='structural_sim_dynamic_run_v1','Unsupported dynamic request schema');identifier(value['request_id'])
 require(isinstance(value['model_path'],str),'Invalid model path');require(isinstance(value['model_sha256'],str) and len(value['model_sha256'])==64 and all(x in '0123456789abcdef' for x in value['model_sha256']),'Invalid model digest')
 config=value['config'];closed(config,('period',),('steps','duration','initial','history','damping','masses','support_motions','spatial'));require(('steps' in config)!=('duration' in config),'Specify steps or duration')
 for name,bound in [('sample_every',LIMIT_STEPS),('segment_steps',64)]:require(type(value[name]) is int and 1<=value[name]<=bound,'Invalid bounded '+name)
 return value

def native_arguments(value):return dict(path='model.json',expected_tick=0,**value['config'])

def checkpoint_hash(value):return digest(encode(value))
