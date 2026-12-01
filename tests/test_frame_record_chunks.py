import copy,json,sys,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import frame_record_chunks as chunks
from braced_frame_assembly import encoded
from ss4.contracts import digest
class Records(unittest.TestCase):
 def record(self):
  r=dict(model_text='{}',request_text='{}',scene_sha256=digest(b'{}'),request_sha256=digest(b'{}'),result={'long_field':'x'*1200});r['content_sha256']=digest(encoded(r));return r
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);self.patch=patch.multiple(chunks,CHUNK=1024,TOTAL=8192,MAX_RESULT=1024);self.patch.start()
 def tearDown(self):self.patch.stop();self.tmp.cleanup()
 def test_round_trip_and_same_retry(self):
  r=self.record();self.assertEqual(chunks.publish_case(self.root,'case',r),r);self.assertEqual(chunks.publish_case(self.root,'case',r),r)
 def test_changed_request_conflicts(self):
  r=self.record();chunks.publish_case(self.root,'case',r);r['result']['long_field']='y'*1200;r.pop('content_sha256');r['content_sha256']=digest(encoded(r));self.assertRaises(Exception,chunks.publish_case,self.root,'case',r)
 def test_tampered_piece_refuses(self):
  chunks.publish_case(self.root,'case',self.record());p=self.root/'case-part-000.bin';p.write_bytes(b'bad');self.assertRaises(Exception,chunks.read_case,self.root,'case')
 def test_tampered_index_refuses(self):
  chunks.publish_case(self.root,'case',self.record());p=self.root/'case-result.json';r=json.loads(p.read_text());r['bytes']+=1;p.write_text(json.dumps(r));self.assertRaises(Exception,chunks.read_case,self.root,'case')
 def test_aggregate_bound(self):
  r=self.record();r['result']['long_field']='z'*10000;self.assertRaises(Exception,chunks.publish_case,self.root,'case',r)
 def test_path_refuses_even_resealed(self):
  chunks.publish_case(self.root,'case',self.record());p=self.root/'case-result.json';r=json.loads(p.read_text());r['parts'][0]['path']='../elsewhere';r.pop('content_sha256');r['content_sha256']=digest(encoded(r));p.write_text(json.dumps(r));self.assertRaises(Exception,chunks.read_case,self.root,'case')
if __name__=='__main__':unittest.main()
