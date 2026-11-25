#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Differential test: the C++ store validators (robot_mitsu_core/store) against
the Python validators of the old GUI (gui/program_ui.py, gui/points.py,
gui/variables.py) - the code that is proven on the machine.

The Python side of every verdict comes from the REAL functions of the GUI
(load_program_file / parse_program / program_path, load_json_strict +
parse_points, parse_variables); nothing of them is re-implemented here.

What "the same" means, per file:
  * the same stage: ok / rejected while reading JSON ("json") / rejected by
    the validator ("validator") / cannot be read ("io");
  * validator stage: the same MESSAGE, character for character;
  * ok: the same file content after a save - the text the core writes equals
    the text json.dump(..., indent=1) of the old GUI writes (plus the unknown
    fields the core keeps, OPEN_ISSUES B17); for points also the same notes.

The few places where the core is stricter BY CONTRACT are not hidden: every
one is computed by expected_cpp() below from a named rule (DIVERGENCES), is
counted, and is listed in the fixture with its reason.

Commands
  gen     write the static fixture test/store/data/crosscheck.json (read by
          the gtest CrossCheck.* - no Python needed to run the tests)
  verify  regenerate the fixture in memory and compare with the file on disk
          (run it when gui/*.py changed: a difference = the reference moved)
  live    run the C++ validators (the gtest binary in its "live" mode) on
          freshly generated files and compare with Python, file by file:
            --fuzz N --seed S   N random mutations of valid documents
            --real              the real files of programs/ and variable/
  Needs PyQt5 (the GUI modules import it); QT_QPA_PLATFORM=offscreen is set
  here. Nothing of the GUI is started, no file of the workspace is written.

Examples
  crosscheck_python.py gen
  crosscheck_python.py verify
  crosscheck_python.py live --bin $B/build/robot_mitsu_core/rmc_test_store --work $B/xcheck --fuzz 20000 --real
"""

import argparse
import copy
import json
import math
import os
import random
import shutil
import struct
import subprocess
import sys
import tempfile
import unicodedata

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))      # .../src/robot_mitsu_core
WS = os.path.dirname(os.path.dirname(PKG))                         # workspace root
FIXTURE = os.path.join(PKG, 'test', 'store', 'data', 'crosscheck.json')

sys.path.insert(0, WS)
import gui.program_ui as pu          # noqa: E402
import gui.points as pts             # noqa: E402
import gui.variables as var          # noqa: E402
from gui.PLC import JOINT_LIMITS, RAD2DEG   # noqa: E402

STEP_KEYS = ['type', 'name', 'joints', 'pos', 'euler', 'speed', 'delay_ms', 'target', 'io_index', 'io_state',
             'timeout_ms', 'offset', 'bend_angle', 'point_ref', 'off_pos', 'off_rot', 'off_frame', 'repeat',
             'var_index', 'var_op', 'var_value', 'if_src', 'cmp_op']
FLOAT_LISTS = ('joints', 'pos', 'euler', 'offset', 'off_pos', 'off_rot')
CPP_MAX_DEPTH = 200          # store/fs_util.hpp kJsonMaxDepth
CPP_MAX_OBJECT_KEYS = 256    # store/fs_util.hpp kJsonMaxObjectKeys
CPP_NAME_MAX_BYTES = 200     # store/validate.hpp
INT32_MAX = 2147483647
FIXTURE_MAX_CASE_BYTES = 16 * 1024

# The rules by which the core may differ from the old GUI. Each is the
# contract of a header (or a documented limit), never an accident.
DIVERGENCES = {
    'version': "validate.hpp: a 'version' that is present must be a whole number 1..2147483647 "
               "(the old GUI never looks at it)",
    'overflow': "fs_util.hpp: loadJsonStrict refuses a number that overflows a double (1e999, 400 digits); "
                "json.load turns it into inf / a huge int and the GUI only notices where a validator looks",
    'bigint': "a whole number beyond 64 bits is a float for the core's JSON parser: same accept / reject, "
              "but the number is shown / written as a float (1e+30) instead of digit by digit",
    'depth': "fs_util.hpp: containers nested deeper than 200 levels are refused (the old GUI gives up near "
             "1000 with RecursionError)",
    'keys': "fs_util.hpp: an object with more than 256 members is refused (the order-preserving document "
            "of the core finds a key by a linear search; a step has 23 members)",
    'surrogate': "a lone \\uD800 escape is not a character: the core's parser refuses the file, json.load "
                 "accepts it",
    'name_length': "validate.hpp: a program name longer than 200 bytes is refused",
    'link_loop': "a symbolic link that points to itself: realpath() of the old GUI gives up and returns the "
                 "path (the open then fails); the core refuses the name",
    'extras': "OPEN_ISSUES B17: unknown fields and a newer version are KEPT by the core (the old GUI drops "
              "them on save) - compared against a Python model of that rule",
}


# ───────────────────────── helpers ─────────────────────────
def fnv1a64(data: bytes) -> str:
    h = 0xcbf29ce484222325
    for b in data:
        h ^= b
        h = (h * 0x100000001b3) & 0xFFFFFFFFFFFFFFFF
    return f"{h:016x}"


def max_nesting(raw: bytes) -> int:
    """Deepest '[' / '{' nesting outside strings (what the core counts)."""
    depth = deepest = 0
    in_string = escaped = False
    for c in raw:
        if in_string:
            if escaped:
                escaped = False
            elif c == 0x5C:
                escaped = True
            elif c == 0x22:
                in_string = False
        elif c == 0x22:
            in_string = True
        elif c in (0x5B, 0x7B):
            depth += 1
            deepest = max(deepest, depth)
        elif c in (0x5D, 0x7D):
            depth = max(0, depth - 1)
    return deepest


def too_many_keys(raw: bytes) -> bool:
    """True when one object has more than CPP_MAX_OBJECT_KEYS members, counted
    the way the core does: ':' outside strings, per open '{' (the scan of the
    core stops at the depth limit - a text that deep is refused anyway)."""
    stack = []
    in_string = escaped = False
    for c in raw:
        if in_string:
            if escaped:
                escaped = False
            elif c == 0x5C:
                escaped = True
            elif c == 0x22:
                in_string = False
        elif c == 0x22:
            in_string = True
        elif c in (0x5B, 0x7B):
            if len(stack) >= CPP_MAX_DEPTH:
                return False
            stack.append(0 if c == 0x7B else -1)
        elif c in (0x5D, 0x7D):
            if stack:
                stack.pop()
        elif c == 0x3A and stack and stack[-1] >= 0:
            stack[-1] += 1
            if stack[-1] > CPP_MAX_OBJECT_KEYS:
                return True
    return False


def walk(v):
    yield v
    if isinstance(v, dict):
        for k, x in v.items():
            yield k
            yield from walk(x)
    elif isinstance(v, list):
        for x in v:
            yield from walk(x)


def is_real_int(v):
    return isinstance(v, int) and not isinstance(v, bool)


def quirks_of(raw: bytes):
    """What in this text the core treats differently BY CONTRACT (see
    DIVERGENCES). -> (set of rule names, the document as json.load reads it
    or None)."""
    q = set()
    if max_nesting(raw) > CPP_MAX_DEPTH:
        q.add('depth')
    if too_many_keys(raw):
        q.add('keys')
    try:
        doc = json.loads(raw.decode('utf-8'))
    except (ValueError, RecursionError):
        return q, None
    for v in walk(doc):
        if isinstance(v, float) and not math.isfinite(v):
            q.add('overflow')                      # 1e999 (NaN / Infinity literals parse too: json.loads default)
        elif is_real_int(v) and not -2 ** 63 <= v <= 2 ** 64 - 1:
            try:
                q.add('bigint' if math.isfinite(float(v)) else 'overflow')
            except OverflowError:
                q.add('overflow')
        elif isinstance(v, str) and any(0xD800 <= ord(ch) <= 0xDFFF for ch in v):
            q.add('surrogate')
    return q, doc


def as_float_list(v):
    return [float(x) for x in v]


# ───────────────────────── the Python reference ─────────────────────────
def py_program(folder, ident):
    """Verdict of the old GUI for <folder>/<ident>.json (load_program_file)."""
    pu.PROGRAMS_DIR = folder
    fname = ident + '.json'
    try:
        steps = pu.load_program_file(ident)
    except pu.ProgramFileError as ex:
        msg = str(ex)
        if msg.startswith(fname + ': cannot read ('):
            return {'stage': 'io', 'msg': msg}
        if msg.startswith(fname + ': not valid JSON ('):
            return {'stage': 'json', 'msg': msg}
        return {'stage': 'validator', 'msg': msg}
    # what _save_program writes for these steps
    dump = json.dumps({'version': 21, 'steps': [s.to_dict() for s in steps]}, indent=1, allow_nan=False)
    return {'stage': 'ok', 'dump': dump, 'steps': steps}


def py_points(path):
    try:
        data = pts.load_json_strict(path)
    except OSError as ex:
        return {'stage': 'io', 'msg': str(ex)}
    except (ValueError, RecursionError) as ex:
        return {'stage': 'json', 'msg': str(ex)}
    try:
        points, notes = pts.parse_points(data)
    except pts.DataFileError as ex:
        return {'stage': 'validator', 'msg': str(ex)}
    dump = json.dumps({'version': 1, 'points': [p.to_dict() for p in points]}, indent=1, allow_nan=False)
    return {'stage': 'ok', 'dump': dump, 'notes': notes, 'points': points}


def py_variables(path):
    try:
        data = pts.load_json_strict(path)
    except OSError as ex:
        return {'stage': 'io', 'msg': str(ex)}
    except (ValueError, RecursionError) as ex:
        return {'stage': 'json', 'msg': str(ex)}
    try:
        values = var.parse_variables(data)
    except pts.DataFileError as ex:
        return {'stage': 'validator', 'msg': str(ex)}
    return {'stage': 'ok', 'dump': json.dumps({'version': 1, 'values': values}, indent=1), 'values': values}


def py_name(root, name):
    pu.PROGRAMS_DIR = root
    real_root = os.path.realpath(root)
    try:
        path = pu.program_path(name)
    except pu.ProgramFileError as ex:
        return {'ok': False, 'msg': str(ex).replace(real_root, '<ROOT>')}
    return {'ok': True, 'base': os.path.basename(path)}


# ───────────────────────── what the core must answer ─────────────────────────
def core_program_dump(doc):
    """Python model of ProgramStore::save for a document the validators
    accepted: every ProgramStep field (floats as floats), then the unknown
    fields in file order; version = max(file, 21); unknown top-level keys."""
    raw_steps = doc['steps'] if isinstance(doc, dict) else doc
    steps = []
    for d in raw_steps:
        out = pu.ProgramStep.from_dict(d).to_dict()
        for key in FLOAT_LISTS:
            out[key] = as_float_list(out[key])
        out['bend_angle'] = float(out['bend_angle'])
        for key, value in d.items():
            if key not in out:
                out[key] = value
        steps.append(out)
    version = 21
    top = {}
    if isinstance(doc, dict):
        version = max(doc.get('version', 21), 21)
        top = {k: v for k, v in doc.items() if k not in ('version', 'steps')}
    return json.dumps({'version': version, 'steps': steps, **top}, indent=1, allow_nan=False)


def core_points_dump(points):
    return json.dumps({'version': 1, 'points': [
        {'name': p.name, 'joints': as_float_list(p.joints), 'pos': as_float_list(p.pos),
         'euler': as_float_list(p.euler), 'kind': p.kind} for p in points]}, indent=1, allow_nan=False)


MSG_EXACT_MAX = 300      # a longer message holds a value the core shows cut after 400 bytes ("..."):
MSG_PREFIX_LEN = 200     # then only this much of it is compared


def with_message(msg):
    if msg is not None and len(msg) > MSG_EXACT_MAX:
        return {'stage': 'validator', 'msg': None, 'msg_prefix': msg[:MSG_PREFIX_LEN]}
    return {'stage': 'validator', 'msg': msg}


def expected_cpp(kind, ident, raw, py):
    """-> (expected verdict of the core, [names of the DIVERGENCES used]).
    The expected verdict has: stage; msg (validator stage, None = any text;
    msg_prefix when the message is long); dump (ok stage, None = not
    compared); notes (points)."""
    q, doc = quirks_of(raw)
    used = []
    prefix = f"{ident}.json: " if kind == 'program' else ''

    # the core's reader refuses these before any validator runs
    for rule in ('depth', 'keys', 'overflow', 'surrogate'):
        if rule in q and py['stage'] in ('ok', 'validator'):
            return {'stage': 'json'}, [rule]
    if py['stage'] in ('io', 'json'):
        return {'stage': py['stage']}, used
    if py['stage'] == 'validator':
        if 'bigint' in q:
            return {'stage': 'validator', 'msg': None}, ['bigint']
        return with_message(py['msg']), used

    # the old GUI accepted the file
    if kind == 'program':
        if isinstance(doc, dict) and 'version' in doc:
            v = doc['version']
            if not (is_real_int(v) and 1 <= v <= INT32_MAX):
                why = ['version'] + (['bigint'] if 'bigint' in q else [])
                msg = None if 'bigint' in q else \
                    f"{prefix}field 'version' must be a whole number 1..{INT32_MAX}, not {v!r}"
                return with_message(msg), why
        if 'bigint' in q:
            return {'stage': 'ok', 'dump': None}, ['bigint']
        dump = core_program_dump(doc)
        if dump != py['dump']:
            # the only allowed reasons: kept unknown fields / newer version, or
            # whole numbers in float fields (the GUI writes them back as ints)
            used.append('extras')
        return {'stage': 'ok', 'dump': dump}, used
    if kind == 'points':
        if 'bigint' in q:
            return {'stage': 'ok', 'dump': None, 'notes': None}, ['bigint']
        return {'stage': 'ok', 'dump': core_points_dump(py['points']), 'notes': py['notes']}, used
    return {'stage': 'ok', 'dump': py['dump']}, used


def expected_cpp_name(name, py):
    if py['ok'] and len(name.encode('utf-8')) > CPP_NAME_MAX_BYTES:
        return {'ok': False, 'msg': f"program name {name!r} is not allowed - it is longer than "
                                    f"{CPP_NAME_MAX_BYTES} bytes"}, ['name_length']
    if py['ok'] and name == 'loop':
        return {'ok': False, 'msg': "program 'loop' is not a file inside <ROOT>"}, ['link_loop']
    return dict(py), []


def make_names_root(root):
    """The directory the name rule is tried in (the gtest builds the same)."""
    os.makedirs(os.path.join(root, 'sub'))
    for rel in ('real.json', os.path.join('sub', 'x.json')):
        with open(os.path.join(root, rel), 'w') as f:
            f.write('{"version": 21, "steps": []}')
    os.symlink('real.json', os.path.join(root, 'inside.json'))
    os.symlink('/etc/hostname', os.path.join(root, 'outside.json'))
    os.symlink('../other.json', os.path.join(root, 'updir.json'))
    os.symlink('sub/x.json', os.path.join(root, 'intosub.json'))
    os.symlink('sub', os.path.join(root, 'dirlink'))
    os.symlink('loop.json', os.path.join(root, 'loop.json'))


# ───────────────────────── building documents ─────────────────────────
def full_step(type_='MOVEJ', name='P001', **kw):
    d = pu.ProgramStep(type=type_, name=name).to_dict()
    d.update(kw)
    return d


def program_doc(*steps, version=21):
    return {'version': version, 'steps': list(steps)}


class Raw:
    """A literal JSON token to splice into a dumped document (NaN, 1e999...)."""
    _n = 0

    def __init__(self, token):
        Raw._n += 1
        self.token = token
        self.mark = f"@@RAW{Raw._n}@@"


def dumps(doc, **kw):
    """json.dumps with Raw tokens spliced in."""
    raws = []

    def default(o):
        if isinstance(o, Raw):
            raws.append(o)
            return o.mark
        raise TypeError(type(o))
    kw.setdefault('indent', None)
    limit = sys.getrecursionlimit()       # the pure-Python encoder (used with `default`) needs ~3 frames
    sys.setrecursionlimit(max(limit, 4000))   # per level: room for the 150-deep documents built here
    try:
        text = json.dumps(doc, default=default, **kw)
    finally:
        sys.setrecursionlimit(limit)
    for r in raws:
        text = text.replace(json.dumps(r.mark), r.token)
    return text


def handmade_programs():
    """(id, bytes, note) - valid and broken program files."""
    out = []

    def add(ident, doc, note='', **kw):
        raw = doc if isinstance(doc, bytes) else (doc if isinstance(doc, str) else dumps(doc, **kw)).encode('utf-8')
        out.append((ident, raw, note))

    j_ok = [0.02199114857512855, -0.7000515629749255, 2.5600489468252827, -0.054105206811824215,
            1.485100660521975, 0.02356194490192345]
    # ---- valid ----
    add('ok_empty', program_doc())
    add('ok_bare_list', [full_step('DELAY', 'D1')], 'top level is the bare step list')
    add('ok_bare_empty_list', [])
    add('ok_all_types', program_doc(*[full_step(t, f"S{i}") for i, t in enumerate(pu.STEP_TYPES)]), indent=1)
    add('ok_minimal_old_file', {'steps': [
        {'type': 'MOVEJ', 'name': 'P1', 'joints': j_ok, 'speed': 30},
        {'type': 'HOME', 'name': 'H', 'joints': [0, 0, 0, 0, 0, 0]},
        {'type': 'MOVEL', 'name': 'L1', 'pos': [0.9, -0.01, 1.36], 'euler': [0, 0.0, -0.28]},
        {'type': 'DELAY', 'name': 'D1', 'delay_ms': 250}, {'type': 'COMMENT', 'name': 'only a name'},
        {'type': 'LABEL', 'name': 'L', 'target': 'LOOP'}, {'type': 'JUMP', 'name': 'J', 'target': 'LOOP'}]},
        'old files lack the newer fields: defaults')
    add('ok_ints_in_float_fields', program_doc(full_step('MOVEL', 'L', joints=[0, 1, -1, 2, 0, 3], pos=[1, 2, 3],
                                                         euler=[0, 0, 0], bend_angle=3, offset=[0, 0, 150])))
    add('ok_negative_zero', program_doc(full_step('MOVEL', 'L', pos=[-0.0, 0.0, -0.0], bend_angle=-0.0)))
    add('ok_thai_utf8', program_doc(full_step('COMMENT', 'หยิบชิ้นงาน', target='จุด ๑')), ensure_ascii=False)
    add('ok_thai_escaped', program_doc(full_step('COMMENT', 'หยิบชิ้นงาน', point_ref='จุด ๑')))
    add('ok_astral_escaped', program_doc(full_step('COMMENT', 'ok 😀 \U0001F916')))
    add('ok_text_edge_cases', program_doc(full_step('COMMENT', "it's \"q\" \\ / \t\n\r\b\f \x7f    ",
                                                    target='', point_ref='<last point>')))
    add('ok_empty_name', program_doc(full_step('DELAY', '')))
    add('ok_duplicate_labels', program_doc(full_step('LABEL', 'A', target='LOOP'), full_step('LABEL', 'B', target='LOOP'),
                                           full_step('JUMP', 'J', target='LOOP')), 'labels are a run-time matter')
    add('ok_duplicate_step_names', program_doc(full_step('DELAY', 'same'), full_step('DELAY', 'same')))
    add('ok_bounds', program_doc(full_step('COMMENT', 'b', speed=1, delay_ms=0, timeout_ms=86400000, io_index=15,
                                           repeat=9999, var_index=15, var_value=-32768, bend_angle=2 * math.pi,
                                           var_op='-=', cmp_op='!=', if_src='var', off_frame='tool'),
                                 full_step('COMMENT', 'b2', speed=100, delay_ms=86400000, timeout_ms=0, io_index=0,
                                           repeat=1, var_index=0, var_value=32767, bend_angle=-2 * math.pi,
                                           var_op='+=', cmp_op='<=', io_state=False)))
    for i, (lo, hi) in enumerate(JOINT_LIMITS):
        for tag, lim, sign in (('lo', lo, -1.0), ('hi', hi, 1.0)):
            j = [0.0] * 6
            j[i] = lim
            add(f'ok_limit_j{i + 1}_{tag}_exact', program_doc(full_step('MOVEJ', 'P', joints=j)))
            j = [0.0] * 6
            j[i] = lim + sign * 0.04 / RAD2DEG
            add(f'ok_limit_j{i + 1}_{tag}_in_tolerance', program_doc(full_step('HOME', 'P', joints=j)))
            j = [0.0] * 6
            j[i] = lim + sign * 0.06 / RAD2DEG
            add(f'bad_limit_j{i + 1}_{tag}', program_doc(full_step('MOVEJ', 'P', joints=j)))
            add(f'ok_limit_j{i + 1}_{tag}_bound_to_point',
                program_doc(full_step('MOVEJ', 'P', joints=j, point_ref='A3')), 'bound to a point: not checked')
            add(f'ok_limit_j{i + 1}_{tag}_movel', program_doc(full_step('MOVEL', 'P', joints=j)))
    add('bad_limit_huge', program_doc(full_step('HOME', 'P', joints=[0, 0, 0, 1e307, 0, 0])))
    add('ok_huge_finite_pos', program_doc(full_step('MOVEL', 'L', pos=[1e30, -1e308, 5e-324])))
    add('ok_bigint_in_pos', program_doc(full_step('MOVEL', 'L', pos=[10 ** 25, 0, 0])), 'int beyond 64 bits')
    add('ok_uint64_in_pos', program_doc(full_step('MOVEL', 'L', pos=[2 ** 64 - 1, -2 ** 63, 2 ** 63])))
    add('ok_whitespace', b' \t\r\n{ "version" :\n21 ,"steps":[ ] }\r\n')
    add('ok_exponent_forms', b'{"steps":[{"type":"MOVEL","name":"L","pos":[1E0,1e+1,-1.5e-3],"euler":[0,0,0]}]}')
    add('ok_minus_zero_int', b'{"steps":[{"type":"DELAY","name":"D","delay_ms":-0,"var_value":-0}]}')
    add('ok_duplicate_keys_last_wins',
        b'{"steps":[{"type":"DELAY","name":"first","name":"second","speed":0,"speed":7}],"steps":[{"type":"COMMENT","name":"X","name":"Y"}]}')
    add('ok_escaped_solidus', b'{"steps":[{"type":"COMMENT","name":"a\\/b \\u0041"}]}')
    add('ok_300_steps', {'steps': [{'type': 'DELAY', 'name': f"D{i}", 'delay_ms': i} for i in range(300)]})
    # ---- kept by the core (B17) ----
    add('ok_unknown_step_fields', program_doc(
        {**full_step('MOVEL', 'L003'), 'zone': {'mm': 5, 'blend': [1.5, None, 'x', True]}, 'blend': 0.25,
         'accel': 80, 'ชื่อ': 'ไทย', 'empty': {}, 'list': []},
        {'type': 'DELAY', 'name': 'D', 'future': -0.0}))
    add('ok_unknown_top_level', {'version': 21, 'meta': {'author': 'สมชาย', 'n': [1, 2.5]}, 'steps': [],
                                 'cycle_time': 12.5, 'flag': None})
    add('ok_newer_version', {'version': 22, 'steps': [{**full_step('DELAY', 'D'), 'new_field': 1}]})
    add('ok_older_version', {'version': 7, 'steps': [full_step('DELAY', 'D')]})
    add('ok_version_first_or_last', b'{"steps": [], "version": 21}')
    add('ok_nested_150_in_unknown', program_doc({**full_step('DELAY', 'D'), 'deep': nested(150)}))
    # the member limit of the core's reader (DIVERGENCES 'keys'): 23 known + 233 unknown = 256 is the most
    add('ok_256_members', program_doc({**full_step('DELAY', 'D'), **{f'k{i}': i for i in range(233)}}))
    add('keys_257_members', program_doc({**full_step('DELAY', 'D'), **{f'k{i}': i for i in range(234)}}),
        'valid for the old GUI; the core refuses an object with more than 256 members')
    add('ok_float_forms_in_unknown', program_doc({**full_step('DELAY', 'D'), 'f': [1e16, 1e15, 1.5e-7, 0.0001, 1e22,
                                                                                 123456789.125, 5e-324, 2.5e+300]}))
    # ---- broken: shape ----
    for ident, text in (('bad_top_empty_object', '{}'), ('bad_top_null', 'null'), ('bad_top_number', '5'),
                        ('bad_top_string', '"steps"'), ('bad_top_true', 'true'),
                        ('bad_steps_object', '{"steps": {}}'), ('bad_steps_null', '{"steps": null}'),
                        ('bad_steps_string', '{"steps": "x"}'), ('bad_steps_number', '{"version": 21, "steps": 3}'),
                        ('bad_step_number', '[1]'), ('bad_step_string', '{"steps": ["x"]}'),
                        ('bad_step_null', '{"steps": [null]}'), ('bad_step_list', '{"steps": [[]]}'),
                        ('bad_step_bool', '{"steps": [true]}')):
        add(ident, text)
    add('bad_third_step', program_doc(full_step('DELAY', 'a'), full_step('DELAY', 'b'), 7))
    for ident, t in (('missing', None), ('null', None), ('number', 5), ('unknown', 'MOVEC'), ('lowercase', 'movej'),
                     ('empty', ''), ('list', ['MOVEJ']), ('object', {'t': 1}), ('bool', True), ('float', 1.5),
                     ('padded', ' MOVEJ')):
        d = full_step()
        if ident == 'missing':
            del d['type']
        else:
            d['type'] = t
        add(f'bad_type_{ident}', program_doc(d))
    # ---- broken: required ----
    for t, key in (('COMMENT', 'name'), ('MOVEJ', 'name'), ('MOVEJ', 'joints'), ('HOME', 'joints'), ('MOVEL', 'pos'),
                   ('MOVEL', 'euler')):
        d = full_step(t)
        del d[key]
        add(f'bad_required_{t}_{key}', program_doc(d))
    d = full_step('MOVEL')
    del d['joints']
    add('ok_movel_without_joints', program_doc(d))
    d = full_step('DELAY')
    for key in ('joints', 'pos', 'euler'):
        del d[key]
    add('ok_delay_without_pose', program_doc(d))
    # ---- broken: every field, on a COMMENT step (checked whatever the type) ----
    bad_values = {
        'name': [5, None, ['x'], {}, True, 1.5],
        'joints': [[0] * 5, [0] * 7, [0, 0, 0, 0, 0, '0'], [0, 0, 0, 0, 0, True], [0, 0, 0, 0, 0, None],
                   [0, 0, 0, 0, 0, [0]], '0 0 0 0 0 0', {}, None, 0, [], Raw('[0,0,0,0,0,NaN]'),
                   Raw('[0,0,0,0,0,Infinity]'), Raw('[-Infinity,0,0,0,0,0]'), Raw('[0,0,1e999,0,0,0]'),
                   Raw('[0,0,-1e999,0,0,0]'), Raw('[' + '9' * 400 + ',0,0,0,0,0]')],
        'pos': [[0.0, 0.0], [0] * 4, None, 'x', [0, 0, '0'], [0, 0, False], Raw('[0,NaN,0]'), Raw('[1e400,0,0]')],
        'euler': [[0] * 4, [0, 0], 0.5, [None] * 3],
        'offset': [None, [1, 2], [1, 2, 'x'], 3],
        'off_pos': [[1, 2, '3'], [1], {}],
        'off_rot': [0.5, [0, 0, 0, 0], [0, 0, {}]],
        'speed': [0, 101, 50.0, Raw('5e1'), '50', True, None, -1, 2 ** 64 - 1, 2 ** 64, 10 ** 30, [50], 1.5,
                  Raw('1e999')],
        'delay_ms': [-1, 86400001, 1.5, '0', None, False],
        'timeout_ms': [-1, 86400001, None, 2.0, []],
        'target': [7, None, [], {}, False],
        'io_index': [16, -1, 1.0, '1', None, True],
        'io_state': [1, 0, 'true', None, [], 1.0],
        'bend_angle': [6.3, -6.3, 7, -7, '1', True, None, [0.0], math.nextafter(2 * math.pi, 10),
                       Raw('NaN'), Raw('1e999'), 10 ** 30],
        'point_ref': [0, None, [], True],
        'off_frame': ['base', 'World', '', 5, None, ['world'], True],
        'repeat': [0, 10000, 1.0, '1', None, -1],
        'var_index': [16, -1, 0.0, None, '0'],
        'var_op': ['*=', '', 5, None, ['='], '=='],
        'var_value': [32768, -32769, 1.0, '1', None, True, 10 ** 25],
        'if_src': ['plc', 'Input', '', 0, None, []],
        'cmp_op': ['=', '<>', '', 5, None, '+='],
    }
    for key, values in bad_values.items():
        for n, v in enumerate(values):
            d = full_step('COMMENT', 'P001')
            d[key] = v                    # also 'name' (a keyword of full_step)
            add(f'bad_{key}_{n}', program_doc(d))
    add('bad_order_first_field_wins', program_doc(full_step('COMMENT', 'c', cmp_op='x', speed=0, joints=1)))
    add('bad_order_first_step_wins', program_doc(full_step(), full_step(speed=0), full_step(type='X')))
    add('bad_name_repr_quotes', program_doc(full_step('DELAY', "it's", speed=0)))
    add('bad_name_repr_both_quotes', program_doc(full_step('DELAY', "it's \"x\"", speed=0)))
    add('bad_name_repr_thai', program_doc(full_step('DELAY', 'หยิบ', speed=0)), ensure_ascii=False)
    add('bad_name_repr_controls', program_doc(full_step('DELAY', 'a\tb\nc\\d\x00\x1f\x7f\x85 ​\U000e0001',
                                                        speed=0)))
    add('bad_name_repr_astral', program_doc(full_step('DELAY', '😀', speed=0)))
    add('bad_value_repr_nested', program_doc(full_step('DELAY', 'D', target={'b': [1, 2.5, None, True, 'x'], 'a': {}})))
    add('bad_value_repr_floats', program_doc(full_step('DELAY', 'D', target=[1e16, 1e15, 1e-5, 0.0001, -0.0, 1e22,
                                                                          123456789012345680.0, 5e-324, 0.1])))
    # ---- version (the old GUI ignores it) ----
    for n, v in enumerate([0, -1, 1.0, '21', True, None, [21], {}, 2 ** 31, 2 ** 31 - 1, 1, Raw('1e999'), 10 ** 30,
                           21.5]):
        add(f'version_{n}', {'version': v, 'steps': [full_step('DELAY', 'D')]})
    add('version_bad_and_step_bad', {'version': 'x', 'steps': [1]}, 'the step is reported, by both')
    # ---- numbers the reader refuses, where no validator looks ----
    add('overflow_in_unknown_field', program_doc({**full_step('DELAY', 'D'), 'future': Raw('1e999')}))
    add('overflow_in_unknown_top', {'version': 21, 'steps': [], 'x': Raw('-1e999')})
    add('overflow_digits_in_unknown', program_doc({**full_step('DELAY', 'D'), 'future': Raw('9' * 400)}))
    add('nan_in_unknown_field', program_doc({**full_step('DELAY', 'D'), 'future': Raw('NaN')}))
    add('infinity_in_unknown_top', {'version': 21, 'steps': [], 'x': Raw('Infinity')})
    add('bigint_in_unknown_field', program_doc({**full_step('DELAY', 'D'), 'future': 10 ** 30}))
    # ---- not JSON ----
    good = dumps(program_doc(full_step('DELAY', 'D')))
    for ident, raw in (
            ('json_empty_file', b''), ('json_whitespace_only', b' \n\t '), ('json_truncated', good[:-7].encode()),
            ('json_truncated_in_string', good[:30].encode()), ('json_trailing_comma_object', b'{"steps": [],}'),
            ('json_trailing_comma_list', b'{"steps": [1,]}'), ('json_single_quotes', b"{'steps': []}"),
            ('json_comment', b'// c\n{"steps": []}'), ('json_block_comment', b'{"steps": [] /* c */}'),
            ('json_trailing_garbage', (good + ' x').encode()), ('json_two_documents', (good + good).encode()),
            ('json_bom', b'\xef\xbb\xbf' + good.encode()), ('json_utf16', good.encode('utf-16')),
            ('json_utf16le_nobom', good.encode('utf-16-le')), ('json_latin1_in_string', b'{"steps": [], "x": "caf\xe9"}'),
            ('json_bad_utf8_in_key', b'{"steps": [], "\xff": 1}'), ('json_overlong_utf8', b'{"steps": [], "x": "\xc0\xaf"}'),
            ('json_utf8_surrogate', b'{"steps": [], "x": "\xed\xa0\x80"}'),
            ('json_truncated_utf8', b'{"steps": [], "x": "\xe0\xb8"}'),
            ('json_control_char_in_string', b'{"steps": [], "x": "a\nb"}'),
            ('json_nul_in_string', b'{"steps": [], "x": "a\x00b"}'), ('json_nul_byte', b'{"steps": []}\x00'),
            ('json_bad_escape', b'{"steps": [], "x": "\\q"}'), ('json_short_unicode_escape', b'{"steps": [], "x": "\\u12"}'),
            ('json_leading_zero', b'{"steps": [], "x": 01}'), ('json_plus_sign', b'{"steps": [], "x": +1}'),
            ('json_bare_dot', b'{"steps": [], "x": .5}'), ('json_trailing_dot', b'{"steps": [], "x": 1.}'),
            ('json_hex', b'{"steps": [], "x": 0x10}'), ('json_missing_colon', b'{"steps" []}'),
            ('json_unquoted_key', b'{steps: []}'), ('json_python_literals', b'{"steps": [], "x": None}'),
            ('json_true_caps', b'{"steps": [], "x": True}'), ('json_nan_top', b'NaN'),
            ('json_nested_5000', b'{"steps": [], "x": ' + b'[' * 5000 + b']' * 5000 + b'}'),
            ('json_nested_5000_objects', b'{"steps": [], "x": ' + b'{"a":' * 5000 + b'1' + b'}' * 5000 + b'}'),
            ('json_unbalanced_5000', b'[' * 5000),
            ('json_lone_high_surrogate', b'{"steps": [{"type": "COMMENT", "name": "\\ud800"}]}'),
            ('json_lone_low_surrogate', b'{"steps": [], "x": "\\udc00 tail"}'),
            ('ok_surrogate_pair_escape', b'{"steps": [{"type": "COMMENT", "name": "\\ud83d\\ude00"}]}'),
            ('ok_brackets_in_string', b'{"steps": [], "x": "' + b'[{' * 400 + b'"}'),
            ('ok_u2028_raw', '{"steps": [], "x": "a b"}'.encode()),
            ('ok_crlf', good.replace(', ', ',\r\n').encode()),
    ):
        add(ident, raw)
    return out


def nested(depth, leaf=1):
    v = leaf
    for i in range(depth):
        v = [v] if i % 2 else {'k': v}
    return v


def point_dict(name='A3', **kw):
    d = {'name': name, 'joints': [6.300638624666665e-05, 0.07619566865874346, 1.5671059844723738,
                                  -0.0021017255105099902, -1.638723313032621, 0.2855522880091343],
         'pos': [0.9028330463603023, -0.013182534452344444, 1.3639636434285736],
         'euler': [-0.000442846777969426, 0.004816167844123685, -0.28563], 'kind': ''}
    d.update(kw)
    return d


def handmade_points():
    out = []

    def add(ident, doc, note='', **kw):
        raw = doc if isinstance(doc, bytes) else (doc if isinstance(doc, str) else dumps(doc, **kw)).encode('utf-8')
        out.append((ident, raw, note))

    def without(d, key):
        d = dict(d)
        del d[key]
        return d

    add('ok_empty', {'version': 1, 'points': []})
    add('ok_no_version', {'points': [point_dict()]})
    add('ok_several', {'version': 1, 'points': [point_dict('homeBend'), point_dict('A3'), point_dict('die 1', kind='die'),
                                                point_dict('จุดหยิบ 1'), point_dict(' padded '), point_dict('<last point>'),
                                                point_dict("it's"), point_dict('a/b')]}, indent=1)
    add('ok_no_kind', {'points': [without(point_dict(), 'kind')]})
    add('ok_other_kind', {'points': [point_dict(kind='anything')]})
    add('ok_unknown_keys_dropped', {'version': 1, 'points': [{**point_dict(), 'note': 'x', 'n': [1, 2]}], 'meta': 1})
    add('ok_ints', {'points': [point_dict(joints=[0, 1, -1, 0, 0, 0], pos=[1, 2, 3], euler=[0, 0, 0])]})
    add('ok_outside_limits_note', {'points': [point_dict('ok'), point_dict('far', joints=[0, 2.0, 0, 0, 0, 0]),
                                              point_dict('far2', joints=[0, 0, 0, 0, -3.0, 0]),
                                              point_dict('huge', joints=[1e307, 0, 0, 0, 0, 0])]})
    add('ok_version_ignored', {'version': 'whatever', 'points': []})
    add('ok_bigint', {'points': [point_dict(pos=[10 ** 25, 0, 0])]})
    for ident, text in (('bad_top_list', '[]'), ('bad_top_empty', '{}'), ('bad_top_null', 'null'),
                        ('bad_points_object', '{"points": {}}'), ('bad_points_null', '{"points": null}'),
                        ('bad_point_number', '{"points": [5]}'), ('bad_point_null', '{"points": [null]}'),
                        ('bad_point_list', '{"points": [[]]}')):
        add(ident, text)
    for n, name in enumerate([None, 5, '', '   ', '\t\n', '　', '   ', ['A'], True]):
        add(f'bad_name_{n}', {'points': [point_dict(name)]})
    add('ok_name_zero_width_space', {'points': [point_dict('​')]}, 'not white space for str.strip()')
    add('bad_name_missing', {'points': [without(point_dict(), 'name')]})
    add('bad_name_twice', {'points': [point_dict('A'), point_dict('B'), point_dict('A')]})
    add('ok_name_case_differs', {'points': [point_dict('A'), point_dict('a')]})
    for key, n in (('joints', 6), ('pos', 3), ('euler', 3)):
        add(f'bad_{key}_missing', {'points': [without(point_dict(), key)]})
        for m, v in enumerate([[0] * (n - 1), [0] * (n + 1), None, 'x', [0] * (n - 1) + ['0'], [0] * (n - 1) + [True],
                               [0] * (n - 1) + [None], Raw('[' + ','.join(['0'] * (n - 1) + ['NaN']) + ']'),
                               Raw('[' + ','.join(['0'] * (n - 1) + ['1e999']) + ']'),
                               Raw('[' + ','.join(['0'] * (n - 1) + ['9' * 400]) + ']')]):
            add(f'bad_{key}_{m}', {'points': [point_dict("it's", **{key: v})]})
    for m, v in enumerate([5, None, [], True]):
        add(f'bad_kind_{m}', {'points': [point_dict(kind=v)]})
    add('bad_second_point', {'points': [point_dict('A'), point_dict('B', pos=[0, 0])]})
    add('overflow_in_unknown_key', {'points': [{**point_dict(), 'x': Raw('1e999')}]})
    add('json_truncated', b'{"version": 1, "points": [')
    add('json_empty', b'')
    add('json_bom', b'\xef\xbb\xbf{"points": []}')
    add('json_bad_utf8', b'{"points": [], "x": "\xff"}')
    add('json_nested_5000', b'{"points": [], "x": ' + b'[' * 5000 + b']' * 5000 + b'}')
    return out


def handmade_variables():
    out = []

    def add(ident, doc, note='', **kw):
        raw = doc if isinstance(doc, bytes) else (doc if isinstance(doc, str) else dumps(doc, **kw)).encode('utf-8')
        out.append((ident, raw, note))
    add('ok_real', {'version': 1, 'values': [9230, 18463] + [0] * 14}, indent=1)
    add('ok_bare_list', [1, 2, 3])
    add('ok_empty_list', [])
    add('ok_empty_values', {'values': []})
    add('ok_short', {'version': 1, 'values': [5]})
    add('ok_extremes', {'values': [-32768, 32767] * 8})
    add('ok_extra_keys', {'version': 99, 'values': [1], 'note': 'x'})
    add('ok_minus_zero', b'{"values": [-0]}')
    for ident, text in (('bad_top_object', '{}'), ('bad_top_null', 'null'), ('bad_top_number', '3'),
                        ('bad_top_string', '"values"'), ('bad_values_object', '{"values": {}}'),
                        ('bad_values_null', '{"values": null}'), ('bad_17', json.dumps([0] * 17)),
                        ('bad_17_in_object', json.dumps({'values': [0] * 17})), ('bad_100', json.dumps([1] * 100))):
        add(ident, text)
    for n, v in enumerate([32768, -32769, 1.0, '1', True, None, [1], {}, 2 ** 64, 10 ** 30, 0.5, Raw('1e2'),
                           Raw('NaN'), Raw('1e999'), Raw('9' * 400)]):
        add(f'bad_value_{n}', {'values': [0, 0, v]})
    add('bad_first_of_two', {'values': ['a', 'b']})
    add('json_truncated', b'{"version": 1, "values": [1, 2,')
    add('json_empty', b'')
    add('json_bom', b'\xef\xbb\xbf[1]')
    add('json_garbage', b'\x00\x01\x02')
    return out


NAMES = [
    'real', 'inside', 'outside', 'updir', 'intosub', 'loop', 'missing', 'sub', 'dirlink', 'real.json', 'sub/x',
    'dirlink/x', '../x', '..', '.', '.hidden', '..hidden', '...', '', ' ', 'a/b', 'a/', '/a', '/', '/etc/passwd',
    'a\\b', '\\', '..\\x', 'A3', 'A1-6', 'bendtest', 'x y', ' lead', 'trail ', 'a.b', 'a..b', 'x.', 'v1,2+3',
    '[draft] (old) #2', '~', '~root', '$HOME', '${HOME}', 'a:b', '*', '?', 'a|b', '<x>', '"q"', "it's", 'CON', 'NUL',
    '100%', '%2e%2e%2f', 'tab\tname', 'nl\nname', 'cr\rname', 'nul\x00name', 'bell\x07', 'esc\x1b[0m', 'del\x7f',
    'c1\x80', 'c1\x85', 'c1\x9f', 'nbsp x', 'shy­x', 'zwsp​x', 'zwj‍x', 'lrm‎x',
    'rlo‮x', 'ls x', 'ps x', 'nnbsp x', 'wj⁠x', 'ideo　x', 'bom﻿x', '﻿bom',
    'pua', 'pua2\U000f0000', 'tag\U000e0001', 'unassigned͸', 'unassigned2\U0001fb00', 'nonchar￿',
    'โปรแกรมดัด', 'งานพับ แผ่น 2', 'ปิ๊กอัพ-01', 'ก' * 66, 'ก' * 67, '名前', 'プログラム', '한국어', 'программа',
    'café', 'café', 'Ωmega', 'עברית', 'عربى', '😀', '👨‍👩‍👧', 'a😀b', 'x' * 200, 'x' * 201, 'x' * 250,
    'x' * 300, '-', '--help', '-rf', 'a b c', 'name.json.json', 'ＡＢＣ', '①', '½', 'ำ', 'ํา',
]


# ───────────────────────── evaluation of a set of cases ─────────────────────────
def evaluate_python(cases_by_kind, work):
    """cases_by_kind: {'program': [(id, raw, note)], 'points': [...], 'variables': [...]} -> list of case dicts
    with the Python verdict and the verdict the core must give."""
    out = []
    for kind in ('program', 'points', 'variables'):
        folder = os.path.join(work, kind)
        os.makedirs(folder, exist_ok=True)
        for ident, raw, note in cases_by_kind.get(kind, []):
            path = os.path.join(folder, ident + '.json')
            with open(path, 'wb') as f:
                f.write(raw)
            if kind == 'program':
                py = py_program(folder, ident)
            elif kind == 'points':
                py = py_points(path)
            else:
                py = py_variables(path)
            expect, why = expected_cpp(kind, ident, raw, py)
            out.append({'kind': kind, 'id': ident, 'raw': raw, 'note': note, 'py': py, 'expect': expect, 'why': why})
    return out


def compare(case, cpp):
    """-> None or a text saying how the core's verdict differs from the expected one."""
    exp = case['expect']
    if cpp is None:
        return "the core gave no verdict"
    if cpp['stage'] != exp['stage']:
        return f"stage: expected {exp['stage']}, core says {cpp['stage']} ({cpp.get('msg', '')[:200]!r})"
    if exp['stage'] == 'validator' and exp.get('msg') is not None and cpp.get('msg') != exp['msg']:
        return f"message:\n      expected {exp['msg']!r}\n      core     {cpp.get('msg')!r}"
    if exp['stage'] == 'validator' and exp.get('msg_prefix') is not None \
            and not (cpp.get('msg') or '').startswith(exp['msg_prefix']):
        return f"message start:\n      expected {exp['msg_prefix']!r}\n      core     {cpp.get('msg')!r}"
    if exp['stage'] == 'ok':
        if exp.get('dump') is not None and cpp.get('dump') != exp['dump']:
            a, b = exp['dump'], cpp.get('dump') or ''
            at = next((i for i, (x, y) in enumerate(zip(a, b)) if x != y), min(len(a), len(b)))
            return (f"saved text differs at byte {at}:\n      expected ...{a[max(0, at - 60):at + 60]!r}\n"
                    f"      core     ...{b[max(0, at - 60):at + 60]!r}")
        if exp.get('notes') is not None and cpp.get('notes') != exp['notes']:
            return f"notes: expected {exp['notes']!r}, core {cpp.get('notes')!r}"
    return None


def run_core(binary, work, cases, names):
    """Write the cases where the gtest's live mode reads them, run it, -> its verdicts."""
    for case in cases:
        folder = os.path.join(work, 'live', case['kind'])
        os.makedirs(folder, exist_ok=True)
        with open(os.path.join(folder, case['id'] + '.json'), 'wb') as f:
            f.write(case['raw'])
    live = os.path.join(work, 'live')
    os.makedirs(live, exist_ok=True)
    with open(os.path.join(live, 'names.json'), 'w') as f:
        json.dump(names, f)
    env = dict(os.environ, RMC_STORE_LIVE_DIR=live)
    res = subprocess.run([binary, '--gtest_filter=CrossCheck.LiveVerdicts'], env=env, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, timeout=1800)
    if res.returncode != 0:
        sys.stdout.write(res.stdout.decode('utf-8', 'replace')[-4000:])
        raise SystemExit(f"{binary} failed with exit code {res.returncode}")
    with open(os.path.join(live, 'cpp_verdicts.json')) as f:
        return json.load(f)


# ───────────────────────── the fuzzer ─────────────────────────
POOL = [None, True, False, 0, 1, -1, 2, 15, 16, 50, 100, 101, 9999, 10000, 32767, 32768, -32768, -32769, 86400000,
        86400001, 2 ** 31 - 1, 2 ** 31, 2 ** 63 - 1, 2 ** 63, 2 ** 64 - 1, 2 ** 64, 10 ** 30, 0.0, -0.0, 0.5, 1.5, -2.5,
        6.283185307179586, 6.283185307179587, -6.283185307179586, 1e-7, 1e16, 1e308, 50.0, 1.0,
        '', 'x', 'world', 'tool', 'World', 'input', 'var', '=', '+=', '-=', '*=', '>', '<', '>=', '<=', '==', '!=', '<>',
        'MOVEJ', 'DELAY', 'A3', '<last point>', 'จุด', "it's", 'q"q', 'a\\b', 'tab\t', 'nl\n', 'nbsp ', '😀', '   ',
        [], [0], [0, 0, 0], [0.0] * 3, [0.0] * 6, [0] * 6, [0] * 5, [0] * 7, [0, 0, '0'], [0, 0, None], [0, 0, True],
        [1.5, 2, -3], [[0] * 3], [0.1, 0.2, 0.3, 0.4, 0.5, 0.6], [9, 9, 9, 9, 9, 9], {}, {'a': 1},
        {'k': [1, {'z': None}]}]
RAW_TOKENS = ['NaN', 'Infinity', '-Infinity', '1e999', '-1e999', '9' * 320, '1e-999', '-0', '1E2', '0.10', '1e+2']
UNKNOWN_KEYS = ['blend', 'zone', 'ชื่อ', 'x', 'Type', 'joints_deg', 'speed ', '']


def rnd_value(rng):
    if rng.random() < 0.08:
        return Raw(rng.choice(RAW_TOKENS))
    if rng.random() < 0.03:
        return nested(rng.choice([1, 3, 20, 150, 199, 260, 1500]))
    return copy.deepcopy(rng.choice(POOL))


def rnd_joints(rng):
    j = [rng.uniform(lo, hi) for lo, hi in JOINT_LIMITS]
    if rng.random() < 0.3:      # sit on / next to a limit
        i = rng.randrange(6)
        lo, hi = JOINT_LIMITS[i]
        j[i] = rng.choice([lo, hi]) + rng.choice([0, 0.04, -0.04, 0.049, 0.051, 0.06, -0.06, 1.0, -1.0]) / RAD2DEG
    return j


def rnd_step(rng):
    t = rng.choice(pu.STEP_TYPES)
    if rng.random() < 0.5:
        d = full_step(t, rng.choice(['P001', 'L003', 'หยิบ', "it's", '', 'a b']))
        d['joints'] = rnd_joints(rng)
        d['pos'] = [rng.uniform(-2, 2) for _ in range(3)]
        d['euler'] = [rng.uniform(-3.2, 3.2) for _ in range(3)]
        d['speed'] = rng.randint(1, 100)
        d['delay_ms'] = rng.choice([0, 1, 250, 86400000])
        d['bend_angle'] = rng.choice([0.0, 1.5707963267948966, -0.5, 2 * math.pi, 1])
        d['point_ref'] = rng.choice(['', '', 'A3', '<last point>'])
        d['off_frame'] = rng.choice(['world', 'tool'])
        d['var_op'] = rng.choice(list(var.VAR_OPS))
        d['cmp_op'] = rng.choice(list(var.CMP_OPS))
        d['if_src'] = rng.choice(['input', 'var'])
        d['var_value'] = rng.randint(-32768, 32767)
    else:                       # an old / hand-written file: only what is needed
        d = {'type': t, 'name': rng.choice(['S', 'ก', ''])}
        if t in ('MOVEJ', 'HOME'):
            d['joints'] = rnd_joints(rng)
        if t == 'MOVEL':
            d['pos'] = [rng.uniform(-2, 2) for _ in range(3)]
            d['euler'] = [0, 0.0, rng.uniform(-3, 3)]
    return d


def mutate_program(rng, doc):
    steps = doc['steps'] if isinstance(doc, dict) and isinstance(doc.get('steps'), list) else None
    op = rng.random()
    if steps and op < 0.50:
        d = rng.choice(steps)
        if isinstance(d, dict):
            d[rng.choice(STEP_KEYS)] = rnd_value(rng)
    elif steps and op < 0.60:
        d = rng.choice(steps)
        if isinstance(d, dict) and d:
            d.pop(rng.choice(list(d.keys())))
    elif steps and op < 0.68:
        d = rng.choice(steps)
        if isinstance(d, dict):
            d[rng.choice(UNKNOWN_KEYS)] = rnd_value(rng)
    elif steps and op < 0.74:
        d = rng.choice(steps)
        if isinstance(d, dict) and isinstance(d.get('joints'), list) and len(d['joints']) == 6:
            i = rng.randrange(6)
            lo, hi = JOINT_LIMITS[i]
            d['joints'][i] = rng.choice([lo, hi]) + rng.choice([-0.06, -0.0501, -0.0499, 0, 0.0499, 0.0501, 0.06,
                                                                  5]) / RAD2DEG
    elif steps and op < 0.78:
        steps[rng.randrange(len(steps))] = rnd_value(rng)
    elif op < 0.86 and isinstance(doc, dict):
        doc['version'] = rnd_value(rng)
    elif op < 0.90 and isinstance(doc, dict):
        doc[rng.choice(UNKNOWN_KEYS)] = rnd_value(rng)
    elif op < 0.93 and isinstance(doc, dict):
        doc['steps'] = rnd_value(rng)
    elif op < 0.95 and isinstance(doc, dict):
        doc.pop(rng.choice(list(doc.keys())), None)
    elif op < 0.97 and steps is not None:
        return steps                                  # the bare list form
    elif op < 0.98:
        return rnd_value(rng)
    return doc


def serialise(rng, doc):
    style = rng.random()
    if style < 0.4:
        text = dumps(doc, indent=1)
    elif style < 0.7:
        text = dumps(doc, separators=(',', ':'))
    elif style < 0.9:
        text = dumps(doc, ensure_ascii=False)
    else:
        text = dumps(doc, indent=3, ensure_ascii=False, sort_keys=False)
    raw = text.encode('utf-8', 'surrogatepass')
    if rng.random() < 0.06:                           # damage the bytes
        kind = rng.randrange(8)
        if kind == 0 and raw:
            raw = raw[:rng.randrange(len(raw))]
        elif kind == 1:
            at = rng.randrange(len(raw) + 1)
            raw = raw[:at] + bytes([rng.choice([0xFF, 0xC0, 0x80, 0x00, 0x0A, 0x22, 0x5C, 0x7B, 0x5D, 0x2C])]) + raw[at:]
        elif kind == 2:
            raw = b'\xef\xbb\xbf' + raw
        elif kind == 3:
            raw = raw + rng.choice([b' x', b'\n\n', b',', b'}', b' \t\r\n', b'[]'])
        elif kind == 4 and raw:
            at = rng.randrange(len(raw))
            raw = raw[:at] + raw[at + 1:]
        elif kind == 5:
            raw = b' \r\n\t' + raw + b'\n'
        elif kind == 6:
            raw = raw.replace(b'"name"', b'"name":"dup","name"', 1)
        else:
            raw = raw.replace(b'"steps"', b'"steps":[],"steps"', 1)
    return raw


def fuzz_cases(seed, n):
    rng = random.Random(seed)
    cases = {'program': [], 'points': [], 'variables': []}
    for i in range(n):
        which = rng.random()
        if which < 0.70:
            doc = {'version': 21, 'steps': [rnd_step(rng) for _ in range(rng.choice([0, 1, 1, 2, 3, 5]))]}
            for _ in range(rng.choice([0, 1, 1, 1, 2, 3])):
                doc = mutate_program(rng, doc)
            cases['program'].append((f"f{seed}_{i}", serialise(rng, doc), 'fuzz'))
        elif which < 0.88:
            pl = [point_dict(rng.choice(['A', 'B', 'จุด', ' x ', "it's"]) + str(k), joints=rnd_joints(rng))
                  for k in range(rng.choice([0, 1, 2, 3]))]
            doc = {'version': 1, 'points': pl}
            for _ in range(rng.choice([0, 1, 1, 2])):
                op = rng.random()
                dicts = [d for d in pl if isinstance(d, dict) and d] if pl else []   # an entry may be replaced below
                if dicts and op < 0.6:
                    rng.choice(dicts)[rng.choice(['name', 'joints', 'pos', 'euler', 'kind', 'extra'])] = rnd_value(rng)
                elif dicts and op < 0.7:
                    d = rng.choice(dicts)
                    d.pop(rng.choice(list(d.keys())), None)
                elif pl and op < 0.78:
                    try:
                        pl.append(copy.deepcopy(rng.choice(pl)))      # a name used twice
                    except RecursionError:                            # a 1500-deep value: leave it out
                        pass
                elif pl and op < 0.84:
                    pl[rng.randrange(len(pl))] = rnd_value(rng)
                elif isinstance(doc, dict) and op < 0.92:      # doc may already be a random value
                    doc[rng.choice(['points', 'version', 'x'])] = rnd_value(rng)
                elif op < 0.96:
                    doc = rnd_value(rng)
                    pl = None
            cases['points'].append((f"f{seed}_{i}", serialise(rng, doc), 'fuzz'))
        else:
            vals = [rng.choice([0, 1, -1, 9230, 32767, -32768]) for _ in range(rng.choice([0, 3, 16, 16, 17]))]
            for _ in range(rng.choice([0, 0, 1, 2])):
                if vals:
                    vals[rng.randrange(len(vals))] = rnd_value(rng)
            doc = rng.choice([{'version': 1, 'values': vals}, vals, {'values': vals, 'x': rnd_value(rng)},
                              {'version': rnd_value(rng), 'values': vals}, rnd_value(rng)])
            cases['variables'].append((f"f{seed}_{i}", serialise(rng, doc), 'fuzz'))
    return cases


# ───────────────────────── text helpers pinned in the fixture ─────────────────────────
def float_samples(seed=7, n=3000):
    rng = random.Random(seed)
    vals = [0.0, -0.0, 1.0, -1.0, 0.1, 0.5, 1 / 3, 2 / 3, 1e-5, 1e-4, 0.001, 0.0001, 0.00001234, 123456.789, 1e15,
            1e16, 1e17, 9999999999999998.0, 1e22, 1e23, 5e-324, 2.2250738585072014e-308, 1.7976931348623157e308,
            9007199254740993.0, 123456789012345680.0, 6.283185307179586, 57.29577951308232, 0.017453292519943295,
            4.35, 0.3, 2.675, 1e-7, 1.5e-7, 1e100, 1.2345e-100]
    vals += [10.0 ** e for e in range(-30, 31)]
    vals += [rng.uniform(-6.3, 6.3) for _ in range(n // 3)]
    vals += [rng.uniform(-2, 2) * 10 ** rng.randint(-12, 20) for _ in range(n // 3)]
    while len(vals) < n:
        v = struct.unpack('<d', struct.pack('<Q', rng.getrandbits(64)))[0]
        if math.isfinite(v):
            vals.append(v)
    return [[struct.pack('>d', v).hex(), repr(v)] for v in vals]


def string_samples():
    base = ['', 'P003', "it's", 'say "hi"', "both ' and \"", 'a\\b', 'a\nb\tc\r', 'nul\x00', '\x1b\x7f', '\x80\x9f\xa0\xad',
            'จุดหยิบ', 'ก์ ๑๒๓', 'x​y', 'x y ', 'x　y', '﻿x', '', 'x\U000e0001y',
            '😀', '\U0010ffff', '\U0001fb00', '͸', 'é é', '名前', '  padded\t', ' nbsp ',
            '　ideo　', ' em ', '\x1c\x1d\x1e\x1f sep', ' ', '\t\n\r\x0b\x0c', '​', '\x85x\x85',
            'a' * 50, '\\\\', "'", '"', "''", '""']
    return [{'s': s, 'repr': repr(s), 'printable': s.isprintable(), 'stripped': s.strip()} for s in base]


def codepoint_samples(seed=11, n=4000):
    rng = random.Random(seed)
    cps = set(range(0, 0x300)) | {0x378, 0xE00, 0xE01, 0xE3A, 0xE3B, 0xE3F, 0xE5B, 0xE5C, 0x1680, 0x2000, 0x200A, 0x200B,
                                  0x200F, 0x2028, 0x2029, 0x202F, 0x205F, 0x2060, 0x3000, 0xD7FF, 0xE000, 0xF8FF,
                                  0xFEFF, 0xFFFD, 0xFFFE, 0xFFFF, 0x10000, 0x1F600, 0xE0001, 0xF0000, 0x10FFFF}
    while len(cps) < n:
        cp = rng.randrange(0x110000)
        if not 0xD800 <= cp <= 0xDFFF:
            cps.add(cp)
    return [[cp, chr(cp).isprintable(), chr(cp).isspace()] for cp in sorted(cps)]


def dump_samples(seed=5, n=120):
    rng = random.Random(seed)

    def rnd(depth):
        r = rng.random()
        if depth > 4 or r < 0.35:
            return rng.choice([None, True, False, 0, -1, 12345678901234567, -2 ** 63, 2 ** 64 - 1, 0.0, -0.0, 0.1, 1.5,
                               1e-5, 1e16, 1e15, 2.5e-300, 123456.789, rng.uniform(-10, 10), rng.uniform(-1, 1) * 1e-9,
                               '', 'x', 'ไทย', 'a"b\\c', '\n\t\r\b\f', '\x00\x1f\x7f', 'é ', '😀', '/'])
        if r < 0.65:
            return [rnd(depth + 1) for _ in range(rng.choice([0, 1, 2, 3, 6]))]
        return {rng.choice(['k', 'key 2', 'ชื่อ', '', 'a"b', 'z', 'm', 'x\ny']) + str(i): rnd(depth + 1)
                for i in range(rng.choice([0, 1, 2, 4]))}
    out = []
    for _ in range(n):
        doc = rnd(0)
        out.append({'doc': json.dumps(doc, ensure_ascii=False), 'indent1': json.dumps(doc, indent=1)})
    return out


# ───────────────────────── commands ─────────────────────────
def fixture_case(case):
    raw = case['raw']
    entry = {'kind': case['kind'], 'id': case['id']}
    try:
        text = raw.decode('utf-8')
        json.dumps(text).encode('ascii')
        if '\x00' in text or any(0xD800 <= ord(c) <= 0xDFFF for c in text):
            raise ValueError
        entry['text'] = text
    except ValueError:
        entry['hex'] = raw.hex()
    if case['note']:
        entry['note'] = case['note']
    py = {'stage': case['py']['stage']}
    if 'msg' in case['py']:
        py['msg'] = case['py']['msg']
    entry['py'] = py
    exp = dict(case['expect'])
    if exp.get('dump') is not None:
        data = exp.pop('dump').encode('utf-8')
        exp['dump_fnv'] = fnv1a64(data)
        exp['dump_len'] = len(data)
    else:
        exp.pop('dump', None)
    if exp.get('msg') is None:
        exp.pop('msg', None)
    if exp.get('msg_prefix') is None:
        exp.pop('msg_prefix', None)
    if exp.get('notes') is None:
        exp.pop('notes', None)
    entry['expect'] = exp
    if case['why']:
        entry['diverges'] = case['why']
    return entry


def build_fixture(work):
    handmade = {'program': handmade_programs(), 'points': handmade_points(), 'variables': handmade_variables()}
    fuzz = fuzz_cases(20261119, 400)
    for kind in handmade:
        ids = [c[0] for c in handmade[kind]]
        assert len(ids) == len(set(ids)), f"duplicate id in {kind}"
        # the fuzzer now and then repeats a whole step list into megabytes: keep the
        # fixture small (the live mode still runs such files)
        handmade[kind] += [c for c in fuzz[kind] if len(c[1]) <= FIXTURE_MAX_CASE_BYTES]
    cases = evaluate_python(handmade, work)
    root = os.path.join(work, 'names_root')
    make_names_root(root)
    names = []
    for name in NAMES:
        py = py_name(root, name)
        expect, why = expected_cpp_name(name, py)
        entry = {'name': name, 'py': py, 'expect': expect}
        if why:
            entry['diverges'] = why
        names.append(entry)
    return {
        'meta': {
            'generated_by': 'test/store/tools/crosscheck_python.py gen',
            'python': sys.version.split()[0], 'unicode': unicodedata.unidata_version,
            'reference': ['gui/program_ui.py load_program_file / parse_program / program_path',
                          'gui/points.py load_json_strict / parse_points', 'gui/variables.py parse_variables'],
            'divergences': DIVERGENCES,
        },
        'cases': [fixture_case(c) for c in cases],
        'names': names,
        'floats': float_samples(),
        'strings': string_samples(),
        'codepoints': codepoint_samples(),
        'dumps': dump_samples(),
    }, cases


def summary(cases):
    by = {}
    for c in cases:
        key = (c['kind'], c['py']['stage'], c['expect']['stage'])
        by[key] = by.get(key, 0) + 1
    lines = []
    for (kind, py_stage, cpp_stage), n in sorted(by.items()):
        mark = '' if py_stage == cpp_stage else '   <- core stricter by contract'
        lines.append(f"  {kind:10s} python={py_stage:9s} core={cpp_stage:9s} {n:6d}{mark}")
    rules = {}
    for c in cases:
        for w in c['why']:
            rules[w] = rules.get(w, 0) + 1
    for w, n in sorted(rules.items()):
        lines.append(f"  rule {w:12s} used by {n} cases")
    return "\n".join(lines)


def cmd_gen(args):
    work = tempfile.mkdtemp(prefix='xcheck_', dir=args.work)
    try:
        fixture, cases = build_fixture(work)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    text = json.dumps(fixture, ensure_ascii=True, indent=None, separators=(',', ':'))
    if args.check:
        with open(FIXTURE) as f:
            on_disk = f.read()
        if on_disk.strip() != text:
            a, b = json.loads(on_disk), fixture
            diff = [k for k in b if a.get(k) != b[k]]
            changed = [c['id'] for c, d in zip(b['cases'], a.get('cases', [])) if c != d][:20]
            print(f"FIXTURE DIFFERS from what the Python reference gives today: sections {diff}; first cases {changed}")
            return 1
        print(f"fixture is up to date: {len(fixture['cases'])} files, {len(fixture['names'])} names")
        return 0
    os.makedirs(os.path.dirname(FIXTURE), exist_ok=True)
    with open(FIXTURE, 'w') as f:
        f.write(text + "\n")
    print(f"wrote {FIXTURE}: {len(text) // 1024} KiB, {len(fixture['cases'])} files, {len(fixture['names'])} names, "
          f"{len(fixture['floats'])} floats, {len(fixture['codepoints'])} code points, {len(fixture['dumps'])} documents")
    print(summary(cases))
    return 0


def cmd_live(args):
    os.makedirs(args.work, exist_ok=True)
    work = tempfile.mkdtemp(prefix='xlive_', dir=args.work)
    failures = 0
    try:
        sets = {'program': [], 'points': [], 'variables': []}
        if args.fuzz:
            for kind, items in fuzz_cases(args.seed, args.fuzz).items():
                sets[kind] += items
        if args.real:
            for path in sorted(os.listdir(os.path.join(WS, 'programs'))):
                if path.endswith('.json'):
                    with open(os.path.join(WS, 'programs', path), 'rb') as f:
                        sets['program'].append((f"real{len(sets['program'])}", f.read(), 'real ' + path))
            with open(os.path.join(WS, 'variable', 'global_points.json'), 'rb') as f:
                sets['points'].append(('real_points', f.read(), 'real global_points.json'))
            with open(os.path.join(WS, 'variable', 'variables.json'), 'rb') as f:
                sets['variables'].append(('real_variables', f.read(), 'real variables.json'))
        if args.handmade:
            sets['program'] += handmade_programs()
            sets['points'] += handmade_points()
            sets['variables'] += handmade_variables()
        cases = evaluate_python(sets, os.path.join(work, 'py'))
        root = os.path.join(work, 'live', 'names_root')
        os.makedirs(os.path.join(work, 'live'), exist_ok=True)
        make_names_root(root)
        names = NAMES if args.handmade or args.real else []
        cpp = run_core(args.bin, work, cases, names)
        for case in cases:
            verdict = cpp.get(case['kind'], {}).get(case['id'])
            problem = compare(case, verdict)
            if problem:
                failures += 1
                if failures <= args.show:
                    print(f"MISMATCH {case['kind']} {case['id']} ({case['note']}): {problem}")
                    print(f"      python: {case['py']['stage']} {case['py'].get('msg', '')[:300]!r}")
                    print(f"      file  : {case['raw'][:300]!r}")
                    if args.keep:
                        keep = os.path.join(args.work, f"mismatch_{case['kind']}_{case['id']}.json")
                        with open(keep, 'wb') as f:
                            f.write(case['raw'])
        for name, got in zip(names, cpp.get('names', [])):
            py = py_name(root, name)
            expect, _why = expected_cpp_name(name, py)
            if got != expect:
                failures += 1
                print(f"MISMATCH name {name!r}: expected {expect}, core {got}")
        print(f"compared {len(cases)} files and {len(names)} names with the Python reference")
        print(summary(cases))
        print("RESULT: " + ("all verdicts as expected" if failures == 0 else f"{failures} MISMATCHES"))
    finally:
        if not args.keep:
            shutil.rmtree(work, ignore_errors=True)
    return 1 if failures else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    g = sub.add_parser('gen')
    g.add_argument('--work', default=None, help='directory for temporary files (default: the system temp dir)')
    g.set_defaults(func=cmd_gen, check=False)
    v = sub.add_parser('verify')
    v.add_argument('--work', default=None)
    v.set_defaults(func=cmd_gen, check=True)
    lv = sub.add_parser('live')
    lv.add_argument('--bin', required=True, help='the gtest binary rmc_test_store')
    lv.add_argument('--work', required=True, help='directory for the generated files')
    lv.add_argument('--fuzz', type=int, default=0)
    lv.add_argument('--seed', type=int, default=1)
    lv.add_argument('--real', action='store_true')
    lv.add_argument('--handmade', action='store_true', help='also the hand-made corpus of the fixture')
    lv.add_argument('--show', type=int, default=20, help='print at most this many mismatches')
    lv.add_argument('--keep', action='store_true', help='keep the generated files (and copies of mismatching ones)')
    lv.set_defaults(func=cmd_live)
    args = ap.parse_args()
    sys.exit(args.func(args))


if __name__ == '__main__':
    main()
