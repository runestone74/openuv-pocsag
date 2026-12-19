#!/usr/bin/env python3
"""Writes an OpenUV app builder bundle (.app.txt): every source in pocsag/manifest.json,
then the manifest itself, each after a "//@file NAME" line.
Usage: python3 tools/make_bundle.py POCSAG.app.txt"""
import json, os, sys

d = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'pocsag')


def read(n):
    with open(os.path.join(d, n), encoding='utf-8') as f:
        t = f.read().replace('\r', '')
    return t if t.endswith('\n') else t + '\n'


def bundle():
    m = json.loads(read('manifest.json'))
    return '\n'.join('//@file ' + n + '\n' + read(n) for n in m['sources'] + ['manifest.json']) + '\n'


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else 'POCSAG.app.txt'
    data = bundle()
    with open(out, 'w', encoding='utf-8') as f:
        f.write(data)
    print(f"Wrote {out} ({len(data.encode('utf-8'))} bytes)")
