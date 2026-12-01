#!/usr/bin/env python3
"""Revision-bound static design tradeoffs and explicit thermal interface inputs."""
import argparse
import json
from pathlib import Path
from design_comparison.run import prepare, read, run, sources
from ss4.contracts import Refusal, decode


def main():
    p = argparse.ArgumentParser(description=__doc__); commands = p.add_subparsers(dest='command', required=True)
    v = commands.add_parser('validate'); v.add_argument('request', type=Path)
    v = commands.add_parser('run'); v.add_argument('request', type=Path); v.add_argument('--binary', type=Path, required=True); v.add_argument('--output', type=Path, required=True)
    v = commands.add_parser('read'); v.add_argument('output', type=Path)
    a = p.parse_args()
    try:
        if a.command == 'run': result = run(a.request, a.binary, a.output)
        elif a.command == 'read': result = read(a.output)
        else:
            d = decode(a.request.read_bytes()); prepare(d, sources(d, a.request.resolve().parent))
            result = dict(status='valid_description', native_admission='not_run')
        print(json.dumps(result, allow_nan=False)); return 0
    except Refusal as e:
        print(json.dumps(dict(ok=False, error=e.json()))); return 2
    except (OSError, ValueError, KeyError, TypeError) as e:
        print(json.dumps(dict(ok=False,error=dict(status='invalid_document_or_io',message=str(e))))); return 2


if __name__ == '__main__': raise SystemExit(main())
