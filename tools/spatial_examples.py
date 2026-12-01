#!/usr/bin/env python3
"""Create and run the documented spatial workbench examples in a fresh workspace."""
import argparse
from pathlib import Path
from ss8.examples import create
from ss4.contracts import encode
p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--native',type=Path,required=True);a=p.parse_args();print(encode(create(a.workspace,a.native)).decode(),end='')
