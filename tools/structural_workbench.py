#!/usr/bin/env python3
"""Repository-linked Structural Sim study CLI/MCP entry point."""
import argparse
import json
import sys
from pathlib import Path
from ss4.contracts import Refusal,decode,encode
from ss4.dispatch import Workbench
from ss4.transport import serve

def main():
 p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--native',type=Path,required=True);p.add_argument('--thermal-native',type=Path);p.add_argument('command');p.add_argument('--arguments',default='{}');a=p.parse_args()
 try:
  app=Workbench(a.workspace,a.native,a.thermal_native)
  if a.command in ('agent-stdio','mcp-stdio'):serve(app,a.command=='mcp-stdio');return 0
  result=app.execute(a.command,decode(a.arguments.encode()));sys.stdout.buffer.write(encode(result));return 0
 except Refusal as e:sys.stderr.buffer.write(encode(e.json()));return 2
 except (OSError,KeyError,TypeError,ValueError):sys.stderr.buffer.write(encode(dict(status='invalid_argument',message='Malformed input or inaccessible artifact')));return 2
if __name__=='__main__':raise SystemExit(main())
