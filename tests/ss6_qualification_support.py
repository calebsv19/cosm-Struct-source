"""Local qualification bookkeeping; numerical work stays in NativeSession/core."""
import hashlib
import importlib.metadata
import json
import math
from pathlib import Path
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from ss4.native import NativeSession, identity
from ss4.contracts import Refusal


class Qualification:
    def __init__(self, binary, output, scope):
        self.binary = Path(binary).resolve()
        self.output = Path(output).resolve()
        if self.output.exists():
            raise ValueError('Select a fresh qualification report path')
        self.native_identity = identity(self.binary)
        self.scope = scope
        self.checks = 0
        self.rows = []
        self.inputs = []
        paths = list((ROOT / 'tests').glob('*ss6*.py'))
        paths += [ROOT / 'config/ss6_baseline.json']
        paths += list((ROOT / 'tests').glob('*reference*.py'))
        paths += list((ROOT / 'tests').glob('*qualification_models.py'))
        self.sources = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}

    def __enter__(self):
        self.temp = tempfile.TemporaryDirectory(prefix='ss6-qualification-')
        self.root = Path(self.temp.name)
        self.session = NativeSession(self.binary, self.root)
        return self

    def __exit__(self, *args):
        self.session.close()
        self.temp.cleanup()

    def check(self, condition, message):
        self.checks += 1
        if not condition:
            raise AssertionError(message)

    def close(self, actual, expected, floor=1e-10, relative=1e-6):
        self.check(math.isfinite(actual) and math.isfinite(expected) and
                   abs(actual - expected) <= floor + relative * abs(expected),
                   f'{actual} differs from {expected}; floor={floor}, relative={relative}')

    def solve(self, model, name):
        raw = json.dumps(model, sort_keys=True, allow_nan=False).encode()
        path = self.root / 'model.json'
        path.write_bytes(raw)
        result = self.session.solve(path)
        self.check(result['status'] == 'ok', name + ' accepted')
        metrics = result.get('diagnostics', result)
        self.check(metrics['relative_residual'] < 1e-8, name + ' backward error')
        self.close(2 * metrics['strain_energy_j'], metrics['external_work_j'], 1e-12)
        self.check(metrics['force_balance_n'] <= 1e-6, name + ' force balance')
        self.check(metrics['moment_balance_nm'] <= 1e-5, name + ' moment balance')
        self.check(self.session.call('read_result', dict(expected_revision=self.session.revision))
                   == result, name + ' accepted readback')
        self.inputs.append(dict(name=name, model=model,
                                sha256=hashlib.sha256(raw).hexdigest(),
                                result_sha256=hashlib.sha256(json.dumps(result, sort_keys=True,
                                    allow_nan=False).encode()).hexdigest()))
        return result

    def refuse(self, model, name, statuses):
        path = self.root / 'model.json'
        path.write_text(json.dumps(model, allow_nan=False))
        try:
            self.session.solve(path)
        except Refusal as error:
            self.check(error.status in statuses, (name, error.status, error.message))
            self.rows.append(dict(case=name, refused_status=error.status))
        else:
            raise AssertionError(name + ' unexpectedly solved')

    def publish(self, references):
        self.check(identity(self.binary) == self.native_identity, 'Native identity after qualification')
        self.check(all(hashlib.sha256(Path(p).read_bytes()).hexdigest() == h
                       for p, h in self.sources.items()), 'Qualification source drift')
        self.output.parent.mkdir(parents=True, exist_ok=True)
        report = dict(schema='structural_sim_ss6_slice_qualification_v1', scope=self.scope,
                      status='pass', ss6_qualified=False, checks=self.checks,
                      native_identity=self.native_identity, qualification_sources=self.sources,
                      references=references, cases=self.rows, inputs=self.inputs)
        with self.output.open('x') as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
            stream.write('\n')
        print(f'{self.scope}: {self.checks} checks; {len(self.rows)} cases pass', flush=True)


def reference_identity():
    import numpy
    import scipy
    import skfem
    import openseespymac
    assert numpy.__version__ == '2.3.5'
    assert scipy.__version__ == '1.15.3'
    assert skfem.__version__ == '11.0.0'
    assert importlib.metadata.version('openseespymac') == '3.8.0.0'
    assert openseespymac.version() == '3.8.0'
    native_modules = list(Path(openseespymac.__file__).parent.glob('*.so'))
    return dict(python=sys.version, numpy=numpy.__version__, scipy=scipy.__version__,
                skfem=skfem.__version__, openseespymac='3.8.0.0', opensees_runtime='3.8.0',
                native_reference_modules={str(p): hashlib.sha256(p.read_bytes()).hexdigest()
                                          for p in native_modules},
                modules={str(Path(module.__file__).resolve()): hashlib.sha256(
                    Path(module.__file__).read_bytes()).hexdigest()
                    for module in [numpy, scipy, skfem, openseespymac]},
                usage='Optional internal validation only; never runtime dependencies')
