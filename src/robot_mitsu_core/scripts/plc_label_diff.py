#!/usr/bin/env python3
"""Identifiers used in plc_v3_4.st but not in plc.st (comments stripped), and the other way round.
Devices (D100, M210, X0, U1, G4300, K1, H0100, Z0 ...) and ST keywords / instructions are not labels."""
import re, sys
def idents(path):
    s = open(path, encoding='utf-8', errors='replace').read()
    s = re.sub(r'\(\*.*?\*\)', ' ', s, flags=re.S)
    s = re.sub(r'//[^\n]*', ' ', s)
    s = re.sub(r"'[^'\n]*'", ' ', s)
    return set(re.findall(r'[A-Za-z_][A-Za-z0-9_]*', s))
DEVICE = re.compile(r'^(?:[DMXYZKHGUTCSBWRL]|SD|SM|ST|CN|TN|TS|CS)[0-9A-Fa-f]*$|^E[+-]?\d+$')
KEYWORDS = set('IF THEN ELSE ELSIF END_IF AND OR NOT XOR TRUE FALSE MOV DMOV EMOV FOR TO DO END_FOR BY WHILE END_WHILE CASE OF END_CASE '
               'RETURN EXIT REPEAT UNTIL END_REPEAT MOD SET RST OUT'.split())
old, new = idents(sys.argv[1]), idents(sys.argv[2])
flt = lambda xs: sorted(x for x in xs if not DEVICE.match(x) and x.upper() not in KEYWORDS)
added, removed = flt(new - old), flt(old - new)
print(f'NEW in {sys.argv[2]} ({len(added)}):'); print(' '.join(added))
print(f'ONLY in {sys.argv[1]} ({len(removed)}):'); print(' '.join(removed))
print('other tokens new in the file (devices / keywords):', ' '.join(sorted((new - old) - set(added))))
