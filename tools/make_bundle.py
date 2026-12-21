#!/usr/bin/env python3
"""Writes an OpenUV app builder bundle (.app.txt): every source in pocsag/manifest.json,
then the manifest itself, each after a "//@file NAME" line.
Usage: python3 tools/make_bundle.py [-D NAME=VALUE ...] POCSAG.app.txt
-D puts "#define NAME VALUE" at the top of store.h (build-time defaults such as
POCSAG_DEFAULT_RIC / POCSAG_DEFAULT_MSG) for a personal bundle; the sources are not changed."""
import json, os, sys

d = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'pocsag')


def read(n):
    with open(os.path.join(d, n), encoding='utf-8') as f:
        t = f.read().replace('\r', '')
    return t if t.endswith('\n') else t + '\n'


def bundle(defines=()):
    m = json.loads(read('manifest.json'))
    pre = ''.join('#define %s %s\n' % tuple(d.split('=', 1)) for d in defines)

    def body(n):
        return pre + read(n) if n == 'store.h' and pre else read(n)
    return '\n'.join('//@file ' + n + '\n' + body(n) for n in m['sources']) + '\n'


if __name__ == '__main__':
    args, defines = sys.argv[1:], []
    while len(args) >= 2 and args[0] == '-D':
        defines.append(args[1])
        args = args[2:]
    out = args[0] if args else 'POCSAG.app.txt'
    data = bundle(defines)
    with open(out, 'w', encoding='utf-8') as f:
        f.write(data)
    print(f"Wrote {out} ({len(data.encode('utf-8'))} bytes)")
