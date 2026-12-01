"""Bounded immutable chunks for explicit large-profile study records only."""
from pathlib import Path
from braced_frame_assembly import encoded
from ss4.contracts import decode,digest,require,MAX_RESULT
from ss4.storage import Workspace
from loaded_braced_assembly import read_record
CHUNK=8*1024*1024
TOTAL=128*1024*1024

def publish_case(root,name,record):
    ws=Workspace(Path(root).resolve());data=encoded(record);require(len(data)<=TOTAL,'Large-profile record exceeds128MiB aggregate bound','capacity')
    if len(data)<=MAX_RESULT:ws.ensure(name+'-result.json',data)
    else:
        parts=[]
        for i,start in enumerate(range(0,len(data),CHUNK)):
            key=f'{name}-part-{i:03d}.bin';piece=data[start:start+CHUNK];ws.ensure(key,piece);parts.append(dict(path=key,bytes=len(piece),sha256=digest(piece)))
        index=dict(schema='structural_frame_chunked_record_v1',bytes=len(data),record_sha256=digest(data),parts=parts);index['content_sha256']=digest(encoded(index));ws.ensure(name+'-result.json',encoded(index))
    return read_case(root,name)

def read_case(root,name):
    ws=Workspace(Path(root).resolve());index=decode(ws.read(name+'-result.json',MAX_RESULT),MAX_RESULT)
    if index.get('schema')!='structural_frame_chunked_record_v1':
        record=index;seal=record.pop('content_sha256');require(digest(encoded(record))==seal,'Record content seal mismatch');require(digest(record['model_text'].encode())==record['scene_sha256'] and digest(record['request_text'].encode())==record['request_sha256'],'Record input byte mismatch');record['content_sha256']=seal;return record
    seal=index.pop('content_sha256');require(digest(encoded(index))==seal,'Chunk index seal mismatch')
    require(0<index['bytes']<=TOTAL and 1<=len(index['parts'])<=TOTAL//CHUNK,'Chunk aggregate budget invalid')
    data=bytearray()
    for i,part in enumerate(index['parts']):
        require(part['path']==f'{name}-part-{i:03d}.bin' and 0<part['bytes']<=CHUNK,'Invalid chunk path/length')
        piece=ws.read(part['path'],CHUNK);require(len(piece)==part['bytes'] and digest(piece)==part['sha256'],'Chunk content mismatch');data.extend(piece);require(len(data)<=TOTAL,'Aggregate read exceeds bound')
    require(len(data)==index['bytes'] and digest(data)==index['record_sha256'],'Assembled record mismatch')
    record=decode(bytes(data),TOTAL);seal=record.pop('content_sha256');require(digest(encoded(record))==seal,'Large record content seal mismatch');require(digest(record['model_text'].encode())==record['scene_sha256'] and digest(record['request_text'].encode())==record['request_sha256'],'Large record input byte mismatch');record['content_sha256']=seal;return record
