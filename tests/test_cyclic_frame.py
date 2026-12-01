"""Saved experiment semantics and failure/recovery behavior, without solver mocks for physics."""
import copy
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from cyclic_frame.document import validate, factors
from cyclic_frame.lifecycle import execute, native_run
from ss4.dispatch import Workbench
from ss4.contracts import Refusal, encode
from ss4.transport import catalog

EXAMPLE = Path(__file__).resolve().parents[1]/'examples/cyclic_slack_frame.json'


class Contract(unittest.TestCase):
    def setUp(self):
        self.scene = json.loads(EXAMPLE.read_text())
        self.tmp = tempfile.TemporaryDirectory()
        self.app = Workbench(self.tmp.name, '/no/default/native')

    def tearDown(self):
        self.tmp.cleanup()

    def test_force_cutoff_and_signed_reversals(self):
        info = validate(self.scene); values = factors(self.scene)
        self.assertFalse(info['physical_time_advance'])
        self.assertEqual(len(values), info['steps'])
        self.assertEqual(values[info['forced_ticks']-1:], [0.]*(info['free_ticks']+1))
        self.assertGreater(max(values), .99); self.assertLess(min(values), -.99)

    def test_integrator_is_an_explicit_closed_choice(self):
        self.scene['integrator']='dormand_prince5';validate(self.scene)
        self.scene['integrator']='dormand_prince5_events';validate(self.scene)
        self.scene['accuracy']=dict(time_tolerance_scale=.001,maximum_substep_s=0.,maximum_trials=16383,maximum_bisections=28)
        validate(self.scene)
        scene=copy.deepcopy(self.scene);scene['accuracy']['maximum_bisections']=29
        self.assertRaises(Refusal,validate,scene)
        scene=copy.deepcopy(self.scene);scene['integrator']='newmark'
        self.assertRaises(Refusal,validate,scene)
        for value in ('automatic','rk4',True,None):
            scene=copy.deepcopy(self.scene);scene['integrator']=value
            with self.subTest(value=value),self.assertRaises(Refusal):validate(scene)

    def test_malformed_or_unbounded_controls(self):
        for obj, key, value in [('dynamics','dt_s',True), ('dynamics','duration_s',.4),
                                ('forcing','cycles',2.), ('forcing','roof_force_n',float('nan')),
                                ('mesh','brace_segments',65), ('dynamics','dt_s',.00001),
                                ('dynamics','sample_interval_s',.001), ('forcing','period_s',.2401)]:
            scene=copy.deepcopy(self.scene);scene[obj][key]=value
            with self.subTest(key=key,value=value), self.assertRaises(Refusal):validate(scene)
        self.scene['extra']=True
        self.assertRaises(Refusal,validate,self.scene)

    def test_accuracy_controls_only_tighten_and_stay_bounded(self):
        self.scene['accuracy']=dict(time_tolerance_scale=.001,maximum_substep_s=.00001,maximum_trials=16383)
        validate(self.scene)
        for key,value in [('time_tolerance_scale',1.01),('time_tolerance_scale',float('nan')),
                          ('time_tolerance_scale',True),('time_tolerance_scale',.00001),
                          ('maximum_substep_s',.1),('maximum_substep_s',1e-12),
                          ('maximum_bisections',11),('maximum_bisections',17),('maximum_bisections',16.),
                          ('maximum_trials',16384),('maximum_trials',1023.)]:
            scene=copy.deepcopy(self.scene);scene['accuracy'][key]=value
            with self.subTest(key=key,value=value),self.assertRaises(Refusal):validate(scene)

    def test_internal_refinement_requires_same_forcing_and_no_looser_control(self):
        from cyclic_frame.diagnostics import compare
        def record(scale,ceiling):
            scene=copy.deepcopy(self.scene)
            scene['accuracy']=dict(time_tolerance_scale=scale,maximum_substep_s=ceiling,maximum_trials=16383)
            return dict(experiment=scene,model_text='same',result=dict(status='completed',completed_ticks=validate(scene)['steps'],
                full_order=[dict(id='n20',component=0)],equilibrium_u=[0.],samples=[dict(time_s=1.2,total_u=[1.])],
                peak_member_end_stress_pa=1000.,section_envelope=dict(members=[dict(axial_only=False,maximum_stress_pa=1000.)]),final=dict(brace_switches=1)))
        a,b=record(1.,0.),record(.1,.00001)
        self.assertEqual(compare(a,b)['comparison_kind'],'internal_accuracy')
        a['native']=dict(binary_sha256='a',input_manifest_sha256='a')
        b['native']=dict(binary_sha256='b',input_manifest_sha256='b')
        self.assertEqual(compare(a,b)['confidence'],'within_selected_differences_native_changed')
        b['native']=dict(a['native'])
        self.assertTrue(compare(a,b)['same_native_artifact'])
        self.assertRaises(Refusal,compare,b,a)
        c=record(.01,0.) # tighter tolerance cannot compensate for a loosened ceiling
        self.assertRaises(Refusal,compare,b,c)
        c=record(.1,.00001);c['experiment']['accuracy']['maximum_bisections']=16
        self.assertEqual(compare(b,c)['comparison_kind'],'internal_accuracy')
        b['experiment']['forcing']['roof_force_n']+=1
        self.assertRaises(Refusal,compare,a,b)
        b=record(1.,0.);b['experiment']['integrator']='dormand_prince5'
        method=compare(a,b);self.assertEqual(method['comparison_kind'],'method_comparison')
        self.assertEqual(method['confidence'],'within_selected_method_difference_limits')
        b['experiment']['dynamics']['dt_s']/=2
        self.assertRaises(Refusal,compare,a,b)

    def test_localization_separates_frame_nodes_from_brace_attachments(self):
        from cyclic_frame.localization import localize
        model=dict(members=[dict(id='beam',node_a='n20',node_b='n21'),dict(id='brace-1',node_a='attachment',node_b='brace-1-p1')])
        order=[dict(id=n,component=0) for n in ('n20','n21','attachment','brace-1-p1')]
        def record():
            return dict(experiment=self.scene,model_text=json.dumps(model),result=dict(full_order=order,equilibrium_u=[0.]*4,
                expansion=[[(i,1.)] for i in range(4)],samples=[dict(time_s=t,total_u=[1.]*4,v=[0.]*4) for t in (0.,.24,.48,.72, .96,1.2)]))
        a,b=record(),record();b['result']['samples'][3]['total_u']=[1.01,1.,1.1,1.2]
        out=localize(a,b);free=out['windows'][2]
        self.assertEqual(free['phase'],'free_vibration');self.assertEqual(free['governing']['id'],'brace-1-p1')
        self.assertAlmostEqual(free['maximum_error_m'],.2)
        self.assertAlmostEqual(free['frame_motion_relative'],.01/1.01)
        self.assertAlmostEqual(free['roof_mean_relative'],.005/1.005)
        self.assertIsNone(free['internal_counters']['coarse']) # old immutable histories remain readable

    def test_author_retry_and_conflict_are_solver_free(self):
        args=dict(path='experiments/cyclic.json',scene=self.scene,request_id='author')
        first=self.app.execute('author_cyclic_frame',args)
        self.assertEqual(first,self.app.execute('author_cyclic_frame',args))
        self.assertFalse(self.app.execute('validate_cyclic_frame',dict(path=args['path']))['physical_time_advance'])
        args['scene']=copy.deepcopy(self.scene);args['scene']['forcing']['roof_force_n']=6
        self.assertRaises(Refusal,self.app.execute,'author_cyclic_frame',args)

    def test_unsafe_author_path_and_read_id(self):
        for path in ('../outside.json','experiments/../bad.json','/absolute.json'):
            self.assertRaises(Refusal,self.app.execute,'author_cyclic_frame',dict(path=path,scene=self.scene,request_id='a'))
        self.assertRaises(Refusal,self.app.execute,'read_cyclic_frame',dict(request_id='../escape'))

    def test_cancel_before_native_preserves_recipe(self):
        self.app.execute('author_cyclic_frame',dict(path='experiments/c.json',scene=self.scene,request_id='a'))
        self.app.cancelled=lambda:True
        self.assertRaises(Refusal,self.app.execute,'run_cyclic_frame',dict(path='experiments/c.json',request_id='r',slack_native='/missing',gravity_native='/missing'))
        self.assertEqual(self.app.ws.read('cyclic_frame_runs/r/experiment.json'),encode(self.scene))
        self.assertFalse((Path(self.tmp.name)/'cyclic_frame_runs/r/view.json').exists())

    def test_mcp_catalog_mutation_annotations(self):
        tools={x['name']:x for x in catalog()}
        for name in ('author_cyclic_frame','run_cyclic_frame'):self.assertFalse(tools[name]['annotations']['readOnlyHint'])
        for name in ('validate_cyclic_frame','read_cyclic_frame','read_cyclic_frame_sample'):self.assertTrue(tools[name]['annotations']['readOnlyHint'])

    def test_native_timeout_reaps_process(self):
        proc=unittest.mock.Mock();proc.poll.return_value=None
        with patch('cyclic_frame.lifecycle.subprocess.Popen',return_value=proc), patch('cyclic_frame.lifecycle.os.killpg') as kill_group, self.assertRaises(Refusal):
            native_run('/unused',{}, {},self.tmp.name,lambda:False,timeout_s=-1)
        proc.terminate.assert_called_once();proc.wait.assert_called_once();kill_group.assert_called_once()

    def test_record_roundtrip_tampering_and_changed_retry(self):
        from cyclic_frame.lifecycle import read, read_record
        from frame_record_chunks import publish_case
        from braced_frame_assembly import encoded
        from ss4.contracts import digest
        self.app.execute('author_cyclic_frame',dict(path='experiments/c.json',scene=self.scene,request_id='a'))
        root=self.app.ws.directory('cyclic_frame_runs/r')
        raw=encode(self.scene)
        self.app.ws.ensure('cyclic_frame_runs/r/experiment.json',raw)
        record=dict(experiment=self.scene,experiment_json=raw.decode(),experiment_sha256=digest(raw),
                    model_text='{}',request_text='{}',scene_sha256=digest(b'{}'),request_sha256=digest(b'{}'),
                    result=dict(status='refused',diagnostic='capacity reference'))
        record['content_sha256']=digest(encoded(record));publish_case(root,'history',record)
        args=dict(path='experiments/c.json',request_id='r',slack_native='/missing',gravity_native='/missing')
        # Recover a record published before its view; never launch unavailable binaries.
        result=self.app.execute('run_cyclic_frame',args)
        self.assertEqual(result['diagnostics']['status'],'refused')
        self.assertEqual(result,self.app.execute('run_cyclic_frame',args))
        self.assertEqual(read_record(self.app.ws,'r'),record)
        (root/'view.json').write_bytes((root/'view.json').read_bytes().replace(b'capacity reference',b'capacity tampered'))
        self.assertRaises(Refusal,read,self.app.ws,'r')
        self.app.ws.path('experiments/c.json').write_bytes(raw.replace(b'3000.0',b'3001.0'))
        self.assertRaises(Refusal,self.app.execute,'run_cyclic_frame',args)

    def test_active_request_lock(self):
        import fcntl
        self.app.execute('author_cyclic_frame',dict(path='experiments/c.json',scene=self.scene,request_id='a'))
        root=self.app.ws.directory('cyclic_frame_runs/r')
        with (root/'run.lock').open('w+b') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            with self.assertRaises(Refusal) as error:
                self.app.execute('run_cyclic_frame',dict(path='experiments/c.json',request_id='r',slack_native='/missing',gravity_native='/missing'))
            self.assertEqual(error.exception.status,'busy')

    def test_brace_motion_and_stress_do_not_mask_host_or_beam_error(self):
        from cyclic_frame.diagnostics import compare
        def record(dt, host, stress):
            scene=copy.deepcopy(self.scene);scene['dynamics']['dt_s']=dt
            return dict(experiment=scene,model_text='same-model',result=dict(status='completed',
                completed_ticks=validate(scene)['steps'],full_order=[dict(id='n20',component=0),dict(id='brace-1-p1',component=0)],
                equilibrium_u=[0.,0.],samples=[dict(time_s=1.2,total_u=[host,1.])],
                peak_member_end_stress_pa=1000.,section_envelope=dict(members=[dict(axial_only=False,maximum_stress_pa=stress)]),
                final=dict(brace_switches=4)))
        a=record(.001,.011,102.);b=record(.0005,.01,100.)
        out=compare(a,b)
        self.assertTrue(out['motion_pass']);self.assertFalse(out['host_motion_pass'])
        self.assertTrue(out['stress_pass']);self.assertFalse(out['beam_column_stress_pass'])
        b['experiment']['mesh']['brace_segments']=4
        self.assertRaises(Refusal,compare,a,b)
        b=record(.0005,.01,100.);b['result']['completed_ticks']-=1
        self.assertRaises(Refusal,compare,a,b)


if __name__=='__main__':unittest.main()
