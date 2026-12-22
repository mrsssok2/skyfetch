#!/usr/bin/env python3
"""Print ONLY the ids of a suite (space-separated), never its content. usage: s7_ids.py SUITE.yaml"""
import sys

import yaml

d = yaml.safe_load(open(sys.argv[1]))
print(" ".join(str(x["id"]) for x in (d.get("scenarios") or d.get("cases") or [])))
