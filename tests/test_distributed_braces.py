import copy,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from distributed_braces import frame,subdivide,gravity,reference
from confidence.frame import inventory
from distributed_braces_diagnostics import physical_subject
class Authoring(unittest.TestCase):
 def test_physical_mass(self):
  expected=None
  for count in (1,2,4,8,12):
   s,m=frame(count);mass=sum(inventory(s,m).values());expected=mass if expected is None else expected;self.assertAlmostEqual(mass,expected,places=9)
 def test_all_interior_translations_free(self):
  s,_=frame(8);interior=[n for n in s['nodes'] if '-p' in n['id']];self.assertEqual(len(interior),28)
  for n in interior:self.assertEqual([x['dof_mask'] for x in s['supports'] if x['node']==n['id']],[4])
 def test_no_imposed_sag(self):
  s,_=frame(4);nodes={n['id']:n for n in s['nodes']}
  for e in s['members']:
   if not e['id'].startswith('brace-'):continue
   a,b=nodes[e['node_a']],nodes[e['node_b']];self.assertGreater((b['x_m']-a['x_m'])**2+(b['y_m']-a['y_m'])**2,0)
 def test_loaded_refinement_refuses(self):
  s,_=frame(2);s['loads'].append(dict(id='member-g-brace-fake',target='n00'));self.assertRaises(Exception,subdivide,s,4)
 def test_invalid_refinement_refuses(self):
  s,_=frame(1)
  for count in (0,13,1.5):self.assertRaises(Exception,subdivide,s,count)
 def test_reference_mechanism(self):
  s,q=reference(0.,.001);self.assertEqual(s['loads'],[]);self.assertEqual(q['brace_geometry'],'distributed');self.assertTrue(all(x['slack_m']==.001 for x in q['braces']))
 def test_authoring_preserves_input(self):
  s,_=frame(1);before=copy.deepcopy(s);subdivide(s,2);self.assertEqual(s,before)
class DiagnosticSubject(unittest.TestCase):
 def record(self,count):
  import json
  from slack_braces import request
  s,m=frame(count);s=gravity(s,m,dict(loads=[]));q=request(s,m);q.update(brace_geometry='distributed',brace_inertia='linear',section_gravity_m_s2=[0.,-9.80665]);return dict(model_text=json.dumps(s),request_text=json.dumps(q))
 def test_equivalent_refinement(self):
  self.assertEqual(physical_subject(self.record(2)),physical_subject(self.record(8)))
 def test_gravity_tamper_refuses(self):
  import json
  r=self.record(4);s=json.loads(r['model_text']);next(l for l in s['loads'] if l['id'].startswith('member-g-brace-'))['components'][1]*=1.01;r['model_text']=json.dumps(s);self.assertRaises(ValueError,physical_subject,r)
 def test_reference_sag_tamper_refuses(self):
  import json
  r=self.record(4);s=json.loads(r['model_text']);next(n for n in s['nodes'] if '-p' in n['id'])['y_m']+=.001;r['model_text']=json.dumps(s);self.assertRaises(ValueError,physical_subject,r)
 def test_interior_forcing_refuses(self):
  import json
  r=self.record(4);s=json.loads(r['model_text']);q=json.loads(r['request_text']);i=next(i for i,n in enumerate(s['nodes']) if '-p' in n['id']);q['excitation'][3*i]=1;r['request_text']=json.dumps(q);self.assertRaises(ValueError,physical_subject,r)
if __name__=='__main__':unittest.main()
