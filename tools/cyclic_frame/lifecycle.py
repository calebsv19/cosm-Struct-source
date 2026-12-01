"""Workbench author/run/read lifecycle for an explicit local companion solver."""
import fcntl
import os
import signal
import json
import subprocess
import tempfile
import time
import stat
from pathlib import Path
from ss4.contracts import decode, encode, digest, identifier, require, MAX_RESULT, Refusal
from ss4.storage import Workspace
from frame_record_chunks import publish_case, read_case, TOTAL
from braced_frame_assembly import encoded as record_bytes
from .document import validate, prepare
from .diagnostics import assess


def _seal(value):
    return dict(value, content_sha256=digest(encode(value)))


def workflow_identity():
    root = Path(__file__).resolve().parents[1]
    files = [*Path(__file__).parent.glob('*.py')]
    files += [root/name for name in ('distributed_braces.py', 'slack_braces.py', 'axial_brace_inertia.py',
                                    'loaded_braced_assembly.py', 'braced_frame_assembly.py', 'frame_record_chunks.py')]
    files += list((root/'confidence').glob('*.py')) + list((root/'brace_gravity').glob('*.py'))
    return digest(b''.join(str(p.relative_to(root)).encode()+p.read_bytes() for p in sorted(files)))


def _root(ws, rid):
    identifier(rid)
    return ws.path('cyclic_frame_runs/' + rid)


def read_record(ws, rid):
    record = read_case(_root(ws, rid), 'history')
    require(record.get('experiment_sha256') == digest(record['experiment_json'].encode()), 'Recorded experiment changed', 'corrupt_result')
    require(decode(record['experiment_json'].encode()) == record['experiment'], 'Recorded recipe differs', 'corrupt_result')
    return record


def read(ws, rid):
    record = read_record(ws, rid)
    root = Workspace(_root(ws, rid))
    view = decode(root.read('view.json', MAX_RESULT), MAX_RESULT)
    seal = view.pop('content_sha256')
    require(digest(encode(view)) == seal and view['record_sha256'] == record['content_sha256'], 'Recorded view changed', 'corrupt_result')
    view['content_sha256'] = seal
    return view


def native_run(binary, model, request, root, cancelled, timeout_s=300):
    """Bound output and lifetime; never silently rerun an uncertain native process."""
    with tempfile.TemporaryDirectory(prefix='.cyclic-input-', dir=root) as tmp:
        tmp = Path(tmp)
        (tmp/'model.json').write_bytes(encode(model))
        (tmp/'request.json').write_bytes(encode(request))
        with (tmp/'stdout.json').open('w+b') as out, (tmp/'stderr.log').open('w+b') as err:
            proc = subprocess.Popen([str(Path(binary).resolve()), str(tmp/'model.json'), str(tmp/'request.json')], stdout=out, stderr=err, start_new_session=True)
            start = time.monotonic()
            try:
                while proc.poll() is None:
                    require(not cancelled(), 'Cyclic run cancelled; no result published', 'cancelled')
                    require(time.monotonic()-start < timeout_s, 'Cyclic native run exceeded wall-time bound; no result published', 'timeout')
                    require(out.seek(0, 2) <= TOTAL and err.seek(0, 2) <= 1024*1024, 'Native output exceeds bound', 'capacity')
                    try:
                        proc.wait(timeout=.1)
                    except subprocess.TimeoutExpired:
                        pass
                require(proc.returncode in (0, 2, 3), 'Native process failed; no result published', 'worker_failure')
                out.seek(0)
                return decode(out.read(TOTAL+1), TOTAL)
            finally:
                try:
                    if proc.poll() is None:
                        proc.terminate()
                        try:
                            proc.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            proc.kill(); proc.wait()
                finally:
                    # The native companion owns this isolated group. Even a
                    # normally exited leader must not leave descendants alive.
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass


def execute(app, command, args):
    ws = app.ws
    if command == 'compare_cyclic_frames':
        from .diagnostics import compare
        from .localization import localize
        coarse,fine=read_record(ws,args['coarse_request_id']),read_record(ws,args['fine_request_id'])
        result=compare(coarse,fine);result['localization']=localize(coarse,fine)
        return result
    if command == 'read_cyclic_frame':
        return read(ws, args['request_id'])
    if command == 'read_cyclic_frame_sample':
        record = read_record(ws, args['request_id'])
        index = args['sample_index']
        samples = record['result'].get('samples', [])
        require(type(index) is int and 0 <= index < len(samples), 'Stored sample index unavailable')
        return dict(sample_index=index, full_order=record['result']['full_order'], sample=samples[index],
                    experiment_sha256=record['experiment_sha256'], record_sha256=record['content_sha256'])
    raw = encode(args['scene']) if command == 'author_cyclic_frame' else ws.read(args['path'])
    scene = decode(raw)
    validation = validate(scene)
    if command == 'validate_cyclic_frame':
        return validation
    if command == 'author_cyclic_frame':
        identifier(args['request_id'])
        require(args['path'].startswith('experiments/'), 'Author under experiments/')
        receipt = dict(schema='structural_sim_cyclic_frame_receipt_v1', request_id=args['request_id'], path=args['path'], experiment_sha256=digest(raw))
        receipt_path = 'experiment_requests/' + args['request_id'] + '.json'
        for path, data in [(args['path'], raw), (receipt_path, encode(receipt))]:
            if ws.path(path).exists():
                require(ws.read(path) == data, 'Author request or experiment differs', 'conflict')
        ws.directory('experiments'); ws.directory('experiment_requests')
        ws.ensure(receipt_path, encode(receipt)); ws.ensure(args['path'], raw)
        return dict(**receipt, validation=validation)
    require(command == 'run_cyclic_frame', 'Unsupported cyclic command')
    rid = args['request_id']; root = _root(ws, rid)
    ws.directory('cyclic_frame_runs/' + rid)
    # Advisory lock automatically releases on interruption; the lock inode is never unlinked.
    run_ws = Workspace(root)
    lockpath = run_ws.path('run.lock')
    require(not lockpath.is_symlink(), 'Unsafe lock path')
    import os
    with os.fdopen(os.open(lockpath, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600), 'r+b') as lock:
        require(stat.S_ISREG(os.fstat(lock.fileno()).st_mode), 'Lock must be a regular file')
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise Refusal('busy', 'This cyclic request is already running') from error
        run_ws.ensure('experiment.json', raw)
        if (root/'view.json').exists():
            return read(ws, rid)
        if (root/'history-result.json').exists():
            record = read_record(ws, rid)
        else:
            from slack_braces import binding
            from brace_gravity.author import identity as gravity_identity
            from ss4.engine import host_identity
            require(not app.cancelled(), 'Cyclic run cancelled', 'cancelled')
            native = binding(args['slack_native'])
            gravity = gravity_identity(args['gravity_native'])
            intent = dict(experiment_sha256=digest(raw), native=native, gravity_native=gravity, workbench_sha256=host_identity(), workflow_sha256=workflow_identity())
            run_ws.ensure('intent.json', encode(intent))
            model, request = prepare(scene, args['gravity_native'])
            result = native_run(args['slack_native'], model, request, root, app.cancelled, timeout_s=1800 if scene.get('integrator','newmark')!='newmark' else (1200 if 'accuracy' in scene else 300))
            require(not app.cancelled(), 'Cyclic run cancelled before publication', 'cancelled')
            require(binding(args['slack_native']) == native and gravity_identity(args['gravity_native']) == gravity, 'Native inputs changed during run', 'identity_mismatch')
            require(host_identity() == intent['workbench_sha256'] and workflow_identity() == intent['workflow_sha256'], 'Workflow inputs changed during run', 'identity_mismatch')
            record = dict(experiment=scene, experiment_json=raw.decode(), experiment_sha256=digest(raw),
                                model_text=encode(model).decode(), request_text=encode(request).decode(),
                                scene_sha256=digest(encode(model)), request_sha256=digest(encode(request)),
                                native=native, gravity_native=gravity, workbench_sha256=intent['workbench_sha256'], workflow_sha256=intent['workflow_sha256'], result=result)
            record['content_sha256'] = digest(record_bytes(record))
            publish_case(root, 'history', record)
        view = _seal(dict(schema='structural_sim_cyclic_frame_view_v1', request_id=rid, experiment_sha256=digest(raw),
                          record_sha256=record['content_sha256'], diagnostics=assess(scene, record['result'], json.loads(record['model_text']), json.loads(record['request_text']))))
        run_ws.ensure('view.json', encode(view))
        return read(ws, rid)
