"""Read-only identity adapter for a manifest-bound relocated native bundle."""
from pathlib import Path
from .contracts import require,digest

def verify(binary,record):
 root=Path(binary).resolve().parent.parent
 require(record.get('schema')=='structural_sim_portable_native_identity_v1','Unknown native package identity','identity_mismatch')
 for name,h in record['inputs'].items():
  relative=Path(name)
  require(not relative.is_absolute() and '..' not in relative.parts,'Unsafe native package identity','identity_mismatch')
  path=root/relative
  require(path.is_file() and not path.is_symlink() and digest(path.read_bytes())==h,'Native package input differs from build identity','identity_mismatch')
 require((root/'core_structural/VERSION').read_text().strip()==record['core_version'],'Native core version identity mismatch','identity_mismatch')
 return record['core_version']
