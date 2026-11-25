#!/usr/bin/env python3
"""check_web.py - static check of the web UI over HTTP.

Fetch index.html and every stylesheet / module it references (recursively:
static imports, re-exports, dynamic imports) with curl; check HTTP 200,
non-empty body, a JavaScript / CSS content type, no bare module specifier and
no external (CDN) reference.

usage:  check_web.py http://127.0.0.1:8099      (robot_mitsu_webdev, the core,
                                                 or python3 -m http.server in web/)
exit code 0 = every file is fine."""
import re, subprocess, sys, urllib.parse

base = sys.argv[1].rstrip('/') + '/'
seen, queue, bad = {}, ['index.html'], 0

def fetch(url):
    # '|' as separator: the core sends "text/html; charset=utf-8" (a space inside the content type)
    out = subprocess.run(['curl', '-s', '-o', '/dev/stdout', '-w', '\n%{http_code}|%{content_type}|%{size_download}', url],
                         capture_output=True)
    body, _, tail = out.stdout.rpartition(b'\n')
    code, ctype, size = (tail.decode().split('|') + ['', ''])[:3] if tail else ('000', '', '0')
    return int(code), ctype, int(size), body.decode('utf-8', 'replace')

IMPORT_RE = re.compile(r'''(?:import|export)\s+(?:[^'";]*?\s+from\s+)?['"]([^'"]+)['"]|import\(\s*['"]([^'"]+)['"]\s*\)''')
while queue:
    path = queue.pop(0)
    if path in seen:
        continue
    code, ctype, size, body = fetch(base + path)
    kind = 'html' if path.endswith('.html') else 'css' if path.endswith('.css') else 'js'
    ok = code == 200 and size > 0 and (
        (kind == 'js' and 'javascript' in ctype) or (kind == 'css' and 'css' in ctype) or (kind == 'html' and 'html' in ctype))
    if not ok and code == 404 and path.startswith('js/mock/'):
        # the core never serves the mock backend (API.md 2: /js/mock/* -> 404); main.js imports it only in mock mode
        print(f"ok   {code} {'':>8} {'(mock: not served by the core)':<28} {path}")
        seen[path] = True
        continue
    seen[path] = ok
    print(f"{'ok  ' if ok else 'FAIL'} {code} {size:>8} {ctype:<28} {path}")
    bad += 0 if ok else 1
    refs = []
    if kind == 'html':
        refs += re.findall(r'<link[^>]+href="([^"]+)"', body) + re.findall(r'<script[^>]+src="([^"]+)"', body)
    elif kind == 'js':
        # strip comments so commented-out examples are not followed
        code_only = re.sub(r'/\*.*?\*/', '', body, flags=re.S)
        code_only = re.sub(r'^\s*//.*$', '', code_only, flags=re.M)
        for a, b in IMPORT_RE.findall(code_only):
            ref = a or b
            if ref.startswith('.') or ref.startswith('/'):
                refs.append(ref)
            else:
                print(f"FAIL bare module specifier '{ref}' in {path}")
                bad += 1
    for ref in refs:
        if re.match(r'^[a-z]+://', ref):
            print(f"FAIL external reference {ref} in {path}"); bad += 1; continue
        nxt = urllib.parse.urljoin(base + path, ref)[len(base):]
        if nxt not in seen and nxt not in queue:
            queue.append(nxt)
print(f"{len(seen)} files, {bad} problems")
sys.exit(1 if bad else 0)
