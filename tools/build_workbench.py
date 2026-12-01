"""Generate repository-linked launchers bound to host source bytes; no package/install."""
import argparse
import os
import shlex
from pathlib import Path
from ss4.engine import host_identity

p=argparse.ArgumentParser();p.add_argument('--build-dir',type=Path,required=True);a=p.parse_args();root=Path(__file__).resolve().parent;directory=a.build_dir.resolve()/'bin';directory.mkdir(parents=True,exist_ok=True)
for name,script in [('structural_sim_workbench','structural_workbench.py'),('structural_sim_worker','structural_worker.py'),('structural_sim_reader','structural_reader.py')]:
 args=['python3','-B',str(root/script)]
 if name!='structural_sim_reader':args+=['--native',str(directory/'structural_sim')]
 text='#!/bin/sh\nexport PYTHONDONTWRITEBYTECODE=1\nexport STRUCTURAL_WORKBENCH_SOURCE_SHA256='+shlex.quote(host_identity())+'\nexec '+shlex.join(args)+' "$@"\n';dest=directory/name
 if not dest.exists() or dest.read_text()!=text:dest.write_text(text);dest.chmod(0o755)
