#!/usr/bin/env python3
"""Consulta sinais de um dump FST/VCD por ciclo (depuração).

Uso: tb/wave.py arquivo.fst 'regex_sinal' ['regex' ...] [--from C] [--to C] [--hex]
  Os nomes completos que casam com as regex são impressos uma coluna por sinal,
  uma linha por ciclo (o simulador grava em tempo = 2*ciclo).
"""
import argparse, re, subprocess, sys

ap = argparse.ArgumentParser()
ap.add_argument('file')
ap.add_argument('pats', nargs='+')
ap.add_argument('--from', dest='frm', type=int, default=0)
ap.add_argument('--to', type=int, default=1 << 62)
ap.add_argument('--list', action='store_true', help='só lista os sinais que casam')
a = ap.parse_args()

src = subprocess.Popen(['fst2vcd', a.file], stdout=subprocess.PIPE, text=True) \
    if a.file.endswith('.fst') else None
lines = src.stdout if src else open(a.file)

pats = [re.compile(p) for p in a.pats]
scope, ids = [], {}          # id -> [nomes]
names = []
for ln in lines:
    t = ln.split()
    if not t:
        continue
    if t[0] == '$scope':
        scope.append(t[2])
    elif t[0] == '$upscope':
        scope.pop()
    elif t[0] == '$var':
        ref = '.'.join(scope + [t[4]])
        if any(p.search(ref) for p in pats):
            ids.setdefault(t[3], []).append(ref)
            names.append(ref)
    elif t[0] == '$enddefinitions':
        break

if a.list or not names:
    print('\n'.join(names) if names else 'nenhum sinal casou')
    sys.exit(0)

cur = {n: 'x' for n in names}
def show(cyc):
    if a.frm <= cyc <= a.to:
        print(f"{cyc:8d} " + ' '.join(f"{'.'.join(n.split('.')[-2:]) if '[' in n.split('.')[-2] else n.split('.')[-1]}={cur[n]}" for n in names))

last = None
for ln in lines:
    if ln[0] == '#':
        t = int(ln[1:])
        if last is not None and t // 2 != last:
            show(last)
        last = t // 2
        if last > a.to:
            break
        continue
    if ln[0] in 'bB':
        v, i = ln[1:].split()
        val = v
    elif ln[0] in '01xzXZ':
        val, i = ln[0], ln[1:].strip()
    else:
        continue
    if i in ids:
        try:
            h = hex(int(val, 2))
        except ValueError:
            h = val
        for n in ids[i]:
            cur[n] = h
if last is not None:
    show(last)
