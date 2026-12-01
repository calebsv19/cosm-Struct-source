#!/usr/bin/env python3
"""Create a new, explicitly authored slender thermal-history bridge example."""
import argparse
from ss9.examples import create
from ss4.contracts import encode, Refusal
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--workspace',required=True);p.add_argument('--thermal-native',required=True);a=p.parse_args()
try:print(encode(create(a.workspace,a.thermal_native)).decode(),end='')
except (Refusal,OSError,ValueError) as e:p.exit(2,str(e)+'\n')
