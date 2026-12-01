"""Validate an immutable TS9 observation snapshot with its native owner."""
import os
import select
import subprocess
import time
from pathlib import Path
from ss4.contracts import require, closed, decode, encode, digest, HASH

THERMAL_LIMIT = 16 * 1024 * 1024

class ThermalValidator:
 def __init__(self, binary):
  require(binary is not None, 'Configure --thermal-native for TS9 validation', 'unsupported')
  self.binary = Path(binary).resolve(strict=True)
  self.binary_sha256 = digest(self.binary.read_bytes())
  self.p = subprocess.Popen([str(self.binary)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                            stderr=subprocess.DEVNULL, bufsize=0)
  self.meta = {}
 def call(self, op, args):
  self.p.stdin.write(encode(dict(op=op, args=args, **self.meta))); self.p.stdin.flush()
  end = time.monotonic() + 30; raw = b''
  while not raw.endswith(b'\n'):
   left = end - time.monotonic()
   require(left > 0 and select.select([self.p.stdout], [], [], max(0, left))[0],
           'Thermal validator timed out', 'worker_failure')
   chunk = os.read(self.p.stdout.fileno(), min(65536, THERMAL_LIMIT + 1 - len(raw)))
   require(chunk, 'Thermal validator exited', 'worker_failure'); raw += chunk
   require(len(raw) <= THERMAL_LIMIT, 'Thermal validator response bound', 'capacity')
  require(raw.count(b'\n') == 1, 'Thermal response framing', 'worker_failure')
  reply = decode(raw, THERMAL_LIMIT)
  require(reply.get('ok') is True, 'Native TS9 observation validation refused', 'invalid_model')
  self.meta = {k: reply[k] for k in ('instance', 'revision')}
  return reply
 def close(self):
  if self.p.poll() is None:
   self.p.stdin.close()
   try: self.p.wait(timeout=5)
   except subprocess.TimeoutExpired:
    self.p.kill(); self.p.wait(timeout=5)
  self.p.stdout.close()

def validate(raw, binary, root, expected):
 value = decode(raw, THERMAL_LIMIT)
 closed(value, ('schema','payload','checksum_fnv1a64'))
 require(value.get('schema') == 'thermal-assembly-result-v2-observations-only',
         'Complete TS9 v2 observations required', 'unsupported')
 closed(value['payload'], ('trace','reference'))
 trace = value['payload']['trace']
 closed(trace, ('scenario','engine','samples','scenario_digest_fnv1a64','spatial','next_step'))
 require(isinstance(expected['engine'], str) and HASH.fullmatch(expected['engine']), 'Invalid thermal engine hash')
 require(trace['engine'] == expected['engine'] and
         trace['scenario_digest_fnv1a64'] == expected['scenario_digest_fnv1a64'],
         'Thermal scenario or engine differs from explicit mapping', 'input_changed')
 path = Path(root) / 'thermal-source.json'; path.write_bytes(raw)
 owner = ThermalValidator(binary)
 try:
  current = owner.call('inspect', {})['state']['engine']
  require(current == expected['engine'], 'Validator engine differs from recorded producer', 'identity_mismatch')
  owner.call('result_replay', {'path': str(path)})
  require(path.read_bytes() == raw and digest(owner.binary.read_bytes()) == owner.binary_sha256,
          'Thermal snapshot or validator changed', 'input_changed')
  return trace, dict(engine=current, binary_sha256=owner.binary_sha256,
                     validation='native result_replay on immutable snapshot; same producer engine')
 finally: owner.close()
