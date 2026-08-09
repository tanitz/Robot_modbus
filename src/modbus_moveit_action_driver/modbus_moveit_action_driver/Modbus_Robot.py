# -*- coding: utf-8 -*-
#!/usr/bin/python3
"""
Modbus_Robot.py  —  Modbus TCP client for driving the real robot from the PC.

Design (agreed):
  • PC = Modbus client,  PLC = server.
  • PC computes MoveL (analytic IK) and STREAMS joint waypoints to the PLC,
    which runs in "position-follow" mode (it just chases the latest J1-J6).
  • All numeric values are DINT (signed 32-bit) = 2 PLC 'D' registers each,
    sent as  value = round(degrees * ANGLE_SCALE)   (default 1000 → 0.001°).
  • Register base addresses are configurable here (not hard-coded).
  • Per-joint calibration  cmd = dir*model_deg + offset  and a limit clamp
    are applied before anything is sent.
  • Continuous MoveL streaming has no per-point handshake (a watchdog heartbeat
    protects it).  Discrete point moves use a Seq/Ack handshake.

Works without a PLC: if `pymodbus` is missing, or sim=True, it runs a built-in
loopback so the GUI can be developed/tested.  Install the real backend with:
    pip install pymodbus
"""

import struct
import time
import threading
from dataclasses import dataclass, field

try:
    from pymodbus.client import ModbusTcpClient          # pymodbus 3.x
    HAS_MODBUS = True
except ImportError:
    try:
        from pymodbus.client.sync import ModbusTcpClient  # pymodbus 2.x
        HAS_MODBUS = True
    except ImportError:
        ModbusTcpClient = None
        HAS_MODBUS = False

# pymodbus renamed the unit-id kwarg over time: 2.x = "unit", 3.0-3.7 = "slave",
# 3.8+ = "device_id".  Detect the right name once so calls work across versions.
# (`count` is keyword-only on 3.7+, so we always pass it as count=.)
_UNIT_KW = "slave"
if HAS_MODBUS:
    try:
        import inspect as _inspect
        _params = _inspect.signature(ModbusTcpClient.read_holding_registers).parameters
        for _name in ("device_id", "slave", "unit"):
            if _name in _params:
                _UNIT_KW = _name
                break
    except Exception:
        pass

NUM_JOINTS = 6
_SIM_JOG_DEG_PER_SEC = 20.0   # simulated JOG rate at 100% speed (loopback only)


# ═══════════════════════════════════════════════════════════════
# Configuration  (everything the integrator may need to change)
# ═══════════════════════════════════════════════════════════════
@dataclass
class ModbusConfig:
    # connection
    ip:        str = "192.168.1.10"
    port:      int = 502
    unit_id:   int = 1

    # register base addresses (0-based Modbus holding-register numbers).
    # Each DINT value occupies 2 consecutive registers.
    target_base:   int = 100  # J1..J6 (Float32), speed, accel, decel, movetype, seq, hb (write)
    status_base:   int = 200  # J1..J6 actual (Float32), statusword, alarm, ack, hb, scan_ctr (read)
    cmd_bits_addr: int = 124  # D124 Command Bits (single 16-bit word: servo/start/stop/reset/mode)
    jog_bits_addr: int = 126  # D126 JOG Bits (single 16-bit word)
    coil_base:     int = 0    # general-purpose coil base (IO outputs)
    out_base:      int = 16   # general digital OUTPUT coils (program OUTPUT cmd)
    in_base:       int = 0    # general digital INPUT contacts (program WAIT_IN cmd)
    n_io:          int = 8    # number of general outputs / inputs

    # encoding
    word_order:  str = "low_first"   # "low_first" (Mitsubishi D) or "high_first"
    angle_scale: int = 1000          # deg  → DINT
    # PLC v2.1: Common_Speed (D112) is now a raw PERCENTAGE 0-100,
    # converted to command units INSIDE the PLC (Common_Speed * 20000).
    # Do NOT scale here - send the percentage value as-is.
    speed_scale: int = 1             # %    → DINT  (kept =1 for PLC v2.1)

    # safety / calibration (per joint)
    # dir = single source of truth for joint direction. Applied to point_move
    # & stream (model_to_robot/robot_to_model) AND to jog() bits, so tap,
    # held JOG and program all reverse together.
    # Derivation (do not re-tune by symptom-chasing): the proven reference GUI
    # (Robot_newgui_v2_4/v2_5, which drove this robot correctly) used
    #   ROS_JOINT_SIGN = [1,-1,-1,1,-1,1]  (display fix for the SolidWorks urdf)
    #   dir            = [1,-1, 1,1,-1, 1]  (PLC wire direction), no J3/J5 swap.
    # The URDF in use is the Setup-Assistant-era one with the <axis> sign
    # flipped on J2/J3/J5, which bakes ROS_JOINT_SIGN into the model - so the
    # PLC-facing dir stays exactly the reference's [1,-1,1,1,-1,1].
    # (If the URDF is ever reverted to the raw SolidWorks export, fold the
    # sign in per joint: dir[i] * ROS_JOINT_SIGN[i] -> [1,1,-1,1,1,1].)
    dir:    list = field(default_factory=lambda: [1, -1, 1, 1, -1, 1])  # +1 / -1 per joint
    offset: list = field(default_factory=lambda: [0.0]*NUM_JOINTS)      # deg (home)
    lim_lo: list = field(default_factory=lambda: [-180.0]*NUM_JOINTS)   # deg
    lim_hi: list = field(default_factory=lambda: [ 180.0]*NUM_JOINTS)   # deg
    max_speed: int = 100             # %

    # J3/J5 register-slot swap. The reference GUI that drove this robot maps
    # J1..J6 straight through (no crossing), so this stays False. The earlier
    # "J3/J5 come back swapped" observation was a symptom of a wrong `dir`
    # config (see derivation above), not of crossed PLC registers. Kept as a
    # config knob only in case a future PLC program really does cross them;
    # it is applied symmetrically on both read and write by _swap_j3_j5().
    swap_j3_j5: bool = False

    # timing
    watchdog_ms: int = 500


# Field offsets inside the target block (in 32-bit-slot units; ×2 = register offset)
# J1-J6 are Float32; SPEED..HEARTBEAT are DINT.
# NOTE: slots 12 (D124) & 13 (D126) are the cmd/jog BIT words - skip them.
# FOLLOW_MAX (D128) & KP10 (D130) let the PC tune PLC Follow mode live.
_T = dict(J1=0, J2=1, J3=2, J4=3, J5=4, J6=5,
          SPEED=6, ACCEL=7, DECEL=8, MOVETYPE=9, SEQ=10, HEARTBEAT=11,
          FOLLOW_MAX=14, KP10=15, MAXSPD=16)
_S = dict(J1=0, J2=1, J3=2, J4=3, J5=4, J6=5,
          STATUS=6, ALARM=7, ACK=8, HEARTBEAT=9, SCAN_CTR=10)
# D124 Command Bits (bit positions, not coil numbers)
_B = dict(SERVO=0, START=1, STOP=2, RESET=3, MODE=4, FOLLOW=5)
# D126 JOG Bits: bit (axis*2) = '+' direction, bit (axis*2+1) = '-' direction
# matches PLC v2.1 decode: D126.0/1=J1+/-, .2/3=J2+/-, ... .10/11=J6+/-


# ═══════════════════════════════════════════════════════════════
# Register encode/decode helpers  (pure, testable without pymodbus)
# ═══════════════════════════════════════════════════════════════
def enc_dint(value, word_order="low_first"):
    """signed 32-bit int → [reg0, reg1] (two unsigned 16-bit words)."""
    u = int(value) & 0xFFFFFFFF
    lo = u & 0xFFFF
    hi = (u >> 16) & 0xFFFF
    return [lo, hi] if word_order == "low_first" else [hi, lo]


def dec_dint(regs, word_order="low_first"):
    """[reg0, reg1] → signed 32-bit int."""
    lo, hi = (regs[0], regs[1]) if word_order == "low_first" else (regs[1], regs[0])
    u = ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)
    return u - 0x100000000 if u >= 0x80000000 else u


def enc_float32(value, word_order="low_first"):
    """float → [reg0, reg1] (IEEE 754 single precision, Mitsubishi D-register order)."""
    b = struct.pack('>f', float(value))        # big-endian bytes
    hi = (b[0] << 8) | b[1]                   # bits 31-16
    lo = (b[2] << 8) | b[3]                   # bits 15-0
    return [lo, hi] if word_order == "low_first" else [hi, lo]


def dec_float32(regs, word_order="low_first"):
    """[reg0, reg1] → float (IEEE 754 single precision)."""
    lo, hi = (regs[0], regs[1]) if word_order == "low_first" else (regs[1], regs[0])
    b = bytes([(hi >> 8) & 0xFF, hi & 0xFF, (lo >> 8) & 0xFF, lo & 0xFF])
    return struct.unpack('>f', b)[0]


# ═══════════════════════════════════════════════════════════════
# Robot Modbus client
# ═══════════════════════════════════════════════════════════════
class ModbusRobot:
    def __init__(self, config=None, sim=False):
        self.cfg = config or ModbusConfig()
        self.sim = sim or not HAS_MODBUS         # loopback if no pymodbus
        self._cli = None
        self._connected = False
        self._seq = 0
        self._hb = 0
        self._d124 = 0                           # local mirror of D124 Command Bits word
        self._jogmask = 0                        # local mirror of D126 JOG Bits word
        self._lock = threading.Lock()
        self._sim_regs = {}                      # address → 16-bit value (sim)
        self._sim_jog_t = {}                      # axis_idx → time.time() of last jog step (sim)
        self._sim_jog_speed_pct = 100
        self.last_error = ""

    # ---- connection -------------------------------------------------
    @property
    def connected(self):
        return self._connected

    @property
    def backend(self):
        return "SIM (loopback)" if self.sim else "pymodbus"

    def connect(self):
        if self.sim:
            self._connected = True
            self.last_error = "" if HAS_MODBUS else "pymodbus not installed → SIM mode"
            return True
        try:
            self._cli = ModbusTcpClient(self.cfg.ip, port=self.cfg.port)
            self._connected = bool(self._cli.connect())
            self.last_error = "" if self._connected else "connect() returned False"
            return self._connected
        except Exception as e:
            self.last_error = str(e); self._connected = False
            return False

    def disconnect(self):
        try:
            if self._cli:
                self._cli.close()
        finally:
            self._connected = False

    # ---- low-level register IO -------------------------------------
    # NOTE: self._lock serializes every real-PLC Modbus transaction. A single
    # pymodbus ModbusTcpClient socket is not safe for concurrent request/reply,
    # and this object is now driven from several threads at once (the periodic
    # joint_states publish timer, a live PLC register-monitor poll, and the
    # trajectory-execution action all read/write through here). Locking each
    # transaction keeps individual reads/writes atomic on the wire.
    def _write_regs(self, address, values):
        if self.sim:
            for i, v in enumerate(values):
                self._sim_regs[address+i] = v & 0xFFFF
            return True
        try:
            with self._lock:
                r = self._cli.write_registers(address, values, **{_UNIT_KW: self.cfg.unit_id})
            return not r.isError()
        except Exception as e:
            self.last_error = str(e); return False

    def _read_regs(self, address, count):
        if self.sim:
            return [self._sim_regs.get(address+i, 0) for i in range(count)]
        try:
            with self._lock:
                r = self._cli.read_holding_registers(address, count=count,
                                                     **{_UNIT_KW: self.cfg.unit_id})
            return None if r.isError() else list(r.registers)
        except Exception as e:
            self.last_error = str(e); return None

    def _write_coil(self, idx, on):
        addr = self.cfg.coil_base + idx
        if self.sim:
            self._sim_regs[("coil", addr)] = bool(on); return True
        try:
            with self._lock:
                r = self._cli.write_coil(addr, bool(on), **{_UNIT_KW: self.cfg.unit_id})
            return not r.isError()
        except Exception as e:
            self.last_error = str(e); return False

    def _wr_dint(self, dint_index, value, base=None):
        base = self.cfg.target_base if base is None else base
        addr = base + dint_index*2
        return self._write_regs(addr, enc_dint(value, self.cfg.word_order))

    def _wr_d124(self, bit, on):
        """Set or clear a single bit in D124 Command Bits and write the word."""
        if on:
            self._d124 |= (1 << bit)
        else:
            self._d124 &= ~(1 << bit)
        return self._write_regs(self.cfg.cmd_bits_addr, [self._d124 & 0xFFFF])

    def _wr_d126(self):
        """Write the current D126 JOG Bits mirror word to the PLC."""
        return self._write_regs(self.cfg.jog_bits_addr, [self._jogmask & 0xFFFF])

    # ---- real continuous JOG (PLC v2.1 D126 bits) -------------------
    def jog(self, axis_idx, direction, speed_pct=None):
        """Start/hold continuous JOG on one axis using the real D126 bits.
        axis_idx: 0-5 (J1..J6).  direction: +1, -1, or 0 (stop this axis).
        Call this repeatedly (e.g. every GUI tick) while a jog button is
        HELD DOWN; call jog_stop(axis_idx) on release. This streams real
        JOG bits to the PLC instead of issuing discrete point_move()
        commands, so the servo accelerates smoothly and does not restart
        its accel/decel profile on every tick.
        speed_pct (0-100), if given, is written to Common_Speed (D112)
        before the JOG bits, since the PLC uses Common_Speed as the JOG
        speed for all axes (PLC v2.1 section 7).
        """
        if not self._connected or not (0 <= axis_idx < NUM_JOINTS):
            return False
        # Apply per-joint direction calibration so a reversed joint (dir=-1)
        # jogs the same way the model/point_move/program direction does -
        # single source of truth (jog used to bypass cfg.dir).
        if self.cfg.dir[axis_idx] < 0:
            direction = -direction
        if speed_pct is not None:
            self._sim_jog_speed_pct = max(0, min(100, speed_pct))
            self._wr_dint(_T['SPEED'], round(self._sim_jog_speed_pct))
        bit_plus, bit_minus = axis_idx * 2, axis_idx * 2 + 1
        if direction > 0:
            self._jogmask |= (1 << bit_plus)
            self._jogmask &= ~(1 << bit_minus)
        elif direction < 0:
            self._jogmask |= (1 << bit_minus)
            self._jogmask &= ~(1 << bit_plus)
        else:
            self._jogmask &= ~(1 << bit_plus)
            self._jogmask &= ~(1 << bit_minus)
        ok = self._wr_d126()
        self.tick_heartbeat()
        if self.sim:
            if direction != 0:
                self._sim_jog_step(axis_idx, direction)
            else:
                self._sim_jog_t.pop(axis_idx, None)
        return ok

    def _sim_jog_step(self, axis_idx, direction):
        """SIM only: advance the held axis's target register by elapsed
        real time × jog rate, so loopback read_status() (which decodes
        actual_deg straight from target_base) shows live motion while a
        JOG button is held — mirrors what real continuous JOG would do."""
        now = time.time()
        last = self._sim_jog_t.get(axis_idx, now)
        dt = max(0.0, min(0.25, now - last))      # clamp in case of a long gap
        self._sim_jog_t[axis_idx] = now
        if dt <= 0:
            return
        rate = _SIM_JOG_DEG_PER_SEC * (self._sim_jog_speed_pct / 100.0)
        ta = self.cfg.target_base + axis_idx * 2
        cur = dec_float32([self._sim_regs.get(ta, 0), self._sim_regs.get(ta + 1, 0)],
                           self.cfg.word_order)
        lo, hi = self.cfg.lim_lo[axis_idx], self.cfg.lim_hi[axis_idx]
        new = max(lo, min(hi, cur + direction * rate * dt))
        r = enc_float32(new, self.cfg.word_order)
        self._sim_regs[ta], self._sim_regs[ta + 1] = r[0], r[1]

    def jog_stop(self, axis_idx=None):
        """Clear JOG bit(s). axis_idx=None clears ALL axes (e.g. on button
        release, on disconnect, or as a safety call when switching modes)."""
        if not self._connected:
            return False
        if axis_idx is None:
            self._jogmask = 0
            self._sim_jog_t.clear()
        elif 0 <= axis_idx < NUM_JOINTS:
            self._jogmask &= ~(1 << (axis_idx * 2))
            self._jogmask &= ~(1 << (axis_idx * 2 + 1))
            self._sim_jog_t.pop(axis_idx, None)
        return self._wr_d126()

    # ---- PC-adjustable PLC Follow / speed tuning (live, no PLC re-download) -
    def set_tuning(self, follow_max=None, kp=None, max_speed=None):
        """Write the live-tunable PLC params (PLC v2.1 reads these from
        D128/D130/D132 and overrides its compiled defaults when > 0):
          follow_max : Max_Follow_Speed_Pct, 1-100 (%)          -> D128
          kp         : Kp_Follow, e.g. 2.5 (sent ×10 as DINT)   -> D130
          max_speed  : speed command units at 100% (e.g.        -> D132
                       2000000 = current PLC default; raise to
                       go faster, capped by the module's own
                       [Pr] speed-limit parameter).
        Any field left None is not written (PLC keeps its current value)."""
        if not self._connected:
            return False
        ok = True
        if follow_max is not None:
            ok &= self._wr_dint(_T['FOLLOW_MAX'], round(max(1, min(100, follow_max))))
        if kp is not None:
            ok &= self._wr_dint(_T['KP10'], round(max(1, min(2000, kp * 10))))
        if max_speed is not None:
            ok &= self._wr_dint(_T['MAXSPD'], round(max(1, max_speed)))
        return ok

    # ---- Position-Follow mode (PLC v2.1 D124.5, for MoveJ/MoveL run) -
    def follow_enable(self, on):
        """Turn the PLC's continuous Position-Follow mode on/off
        (D124.5 / M211). While ON, the PLC chases whatever J1-J6 Target
        is currently in the target registers using a proportional
        speed-controlled loop (PLC v2.1 section 21) instead of a
        discrete accel/decel positioning move. Call this ONCE at the
        start of a MoveJ/MoveL/MoveC run (or sequence of them), keep it
        ON while streaming interpolated waypoints via stream_point(),
        and call follow_enable(False) when the program run stops/pauses.
        """
        return self._wr_d124(_B['FOLLOW'], on)

    # ---- PLC J3/J5 register-wiring fixup -----------------------------
    def _swap_j3_j5(self, values6):
        """Swap slots 2 and 4 (J3, J5) if cfg.swap_j3_j5 is set. Self-inverse,
        so the same call fixes up both the write path (logical -> physical
        register order) and the read path (physical -> logical order)."""
        if not self.cfg.swap_j3_j5:
            return list(values6)
        v = list(values6)
        v[2], v[4] = v[4], v[2]
        return v

    # ---- calibration / safety --------------------------------------
    def model_to_robot(self, deg6):
        """Apply dir/offset and clamp to limits. Returns (cmd_deg6, clamped?)."""
        c = self.cfg
        out, clamped = [], False
        for i, d in enumerate(deg6[:NUM_JOINTS]):
            v = c.dir[i]*d + c.offset[i]
            lo, hi = c.lim_lo[i], c.lim_hi[i]
            if v < lo: v = lo; clamped = True
            elif v > hi: v = hi; clamped = True
            out.append(v)
        return out, clamped

    def robot_to_model(self, robot_deg6):
        """Inverse of model_to_robot (no clamp):  model = (robot - offset) / dir."""
        c = self.cfg
        return [(robot_deg6[i] - c.offset[i]) / c.dir[i] for i in range(NUM_JOINTS)]

    # ---- high-level commands ---------------------------------------
    def _sim_mirror(self):
        """SIM only: pretend the PLC echoed targets→actual + set status/ack/hb."""
        if not self.sim:
            return
        # J1-J6 are Float32 — copy raw register pairs directly
        for i in range(NUM_JOINTS):
            ta = self.cfg.target_base + i*2
            sa = self.cfg.status_base + i*2
            self._sim_regs[sa]   = self._sim_regs.get(ta, 0)
            self._sim_regs[sa+1] = self._sim_regs.get(ta+1, 0)
        def wr(off, val):
            a = self.cfg.status_base + off*2
            r = enc_dint(val, self.cfg.word_order)
            self._sim_regs[a], self._sim_regs[a+1] = r[0], r[1]
        wr(_S['STATUS'],   0b0000111)         # module ready + servo ON + stop released
        wr(_S['ALARM'],    0)
        wr(_S['ACK'],      self._seq)
        wr(_S['HEARTBEAT'],self._hb)
        wr(_S['SCAN_CTR'], 0)

    def stream_point(self, deg6):
        """Continuous-follow: write J1-J6 as Float32 (used while running MoveL)."""
        if not self._connected: return False
        cmd, _ = self.model_to_robot(deg6)
        phys = self._swap_j3_j5(cmd)
        regs = []
        for d in phys:
            regs += enc_float32(d, self.cfg.word_order)
        ok = self._write_regs(self.cfg.target_base + _T['J1']*2, regs)
        self.tick_heartbeat()
        self._sim_mirror()
        return ok

    def point_move(self, deg6, speed=50, accel=80, decel=80, move_type=0):
        """Discrete move with Seq/Ack handshake (MoveJ / single point)."""
        if not self._connected: return False
        cmd, _ = self.model_to_robot(deg6)
        phys = self._swap_j3_j5(cmd)
        # J1-J6 as Float32 (one batched write)
        regs = []
        for d in phys:
            regs += enc_float32(d, self.cfg.word_order)
        self._write_regs(self.cfg.target_base + _T['J1']*2, regs)
        self._wr_dint(_T['SPEED'], round(min(speed, self.cfg.max_speed)*self.cfg.speed_scale))
        self._wr_dint(_T['ACCEL'], round(accel*self.cfg.speed_scale))
        self._wr_dint(_T['DECEL'], round(decel*self.cfg.speed_scale))
        self._wr_dint(_T['MOVETYPE'], int(move_type))
        self._seq += 1
        self._wr_dint(_T['SEQ'], self._seq)
        self._wr_d124(_B['START'], True)     # D124.1 = Start Move Request
        self.tick_heartbeat()
        self._sim_mirror()
        return True

    def wait_ack(self, timeout=5.0):
        """Wait until PLC echoes the last sequence number."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            st = self.read_status()
            if st and st['ack'] == self._seq:
                return True
            time.sleep(0.02)
        return False

    def servo(self, on):   return self._wr_d124(_B['SERVO'], on)
    def mode(self, on):    return self._wr_d124(_B['MODE'],  on)   # D124.4 Manual Mode
    def start(self):       return self._wr_d124(_B['START'], True)
    def stop(self):        return self._wr_d124(_B['STOP'],  True)
    def reset_alarm(self): return self._wr_d124(_B['RESET'], True)

    def tick_heartbeat(self):
        self._hb = (self._hb + 1) & 0x7FFFFFFF
        return self._wr_dint(_T['HEARTBEAT'], self._hb)

    # ---- public register readers (used by PlcMappingTable) ---------
    def read_regs(self, base, n_regs):
        """Read n_regs 16-bit holding registers. Returns list[int] or None."""
        if not self._connected: return None
        if self.sim:
            return [self._sim_regs.get(base+i, 0) for i in range(n_regs)]
        return self._read_regs(base, n_regs)

    def read_word(self, addr):
        """Read a single 16-bit holding register. Returns int or None."""
        regs = self.read_regs(addr, 1)
        return regs[0] if regs is not None else None

    # ---- status feedback -------------------------------------------
    def read_status(self):
        """Return dict of actual joints + status, or None on failure."""
        if not self._connected: return None
        if self.sim:
            # loopback: decode Float32 from the target registers we wrote
            # (these are in physical slot order, i.e. already J3/J5-swapped
            # if cfg.swap_j3_j5 - undo it to get back to logical J1..J6)
            actual = []
            for i in range(NUM_JOINTS):
                a = self.cfg.target_base + i*2
                actual.append(dec_float32([self._sim_regs.get(a, 0),
                                           self._sim_regs.get(a+1, 0)],
                                          self.cfg.word_order))
            actual = self._swap_j3_j5(actual)
            return {'actual_deg': actual, 'status': 0b0000111, 'alarm': 0,
                    'ack': self._seq, 'heartbeat': self._hb,
                    'scan_counter': 0, 'moving': False}
        regs = self._read_regs(self.cfg.status_base, _S['SCAN_CTR']*2 + 2)
        if regs is None: return None
        def g(key):
            o = _S[key]*2
            return dec_dint(regs[o:o+2], self.cfg.word_order)
        def gf(key):
            o = _S[key]*2
            return dec_float32(regs[o:o+2], self.cfg.word_order)
        status = g('STATUS')
        # physical register order -> logical J1..J6 (undo the J3/J5 wiring swap)
        actual = self._swap_j3_j5([gf(k) for k in ('J1','J2','J3','J4','J5','J6')])
        return {
            'actual_deg':  actual,
            'status':      status,
            'alarm':       g('ALARM'),
            'ack':         g('ACK'),
            'heartbeat':   g('HEARTBEAT'),
            'scan_counter':g('SCAN_CTR'),
            'moving':      bool(status & (1 << 4)),   # D212.4 = Start Request (move in progress)
        }

    # ---- general digital I/O (program OUTPUT / WAIT_IN) ------------
    def set_output(self, idx, on):
        """Set general digital output coil #idx."""
        return self._write_coil((self.cfg.out_base - self.cfg.coil_base) + idx, on)

    def read_outputs(self, n=None):
        n = n or self.cfg.n_io
        return self.read_coil_states(self.cfg.out_base, n)

    def read_inputs(self, n=None):
        """Read general digital inputs.  (SIM mirrors outputs so WAIT_IN testable.)"""
        n = n or self.cfg.n_io
        if not self._connected:
            return None
        if self.sim:
            return [bool(self._sim_regs.get(("coil", self.cfg.out_base+i), False))
                    for i in range(n)]
        try:
            with self._lock:
                r = self._cli.read_discrete_inputs(self.cfg.in_base, count=n,
                                                   **{_UNIT_KW: self.cfg.unit_id})
            return None if r.isError() else list(r.bits[:n])
        except Exception as e:
            self.last_error = str(e); return None

    def get_input(self, idx):
        ins = self.read_inputs()
        return None if ins is None else (bool(ins[idx]) if idx < len(ins) else False)

    # ---- raw block readers (for the PLC mapping table) -------------
    def read_block(self, base, n_dint):
        """Read n_dint consecutive DINTs starting at `base`. → list[int] or None."""
        if not self._connected:
            return None
        if self.sim:
            regs = [self._sim_regs.get(base+i, 0) for i in range(n_dint*2)]
        else:
            regs = self._read_regs(base, n_dint*2)
            if regs is None:
                return None
        return [dec_dint(regs[i*2:i*2+2], self.cfg.word_order) for i in range(n_dint)]

    def read_coil_states(self, base, n):
        """Read n coils starting at `base`. → list[bool] or None."""
        if not self._connected:
            return None
        if self.sim:
            return [bool(self._sim_regs.get(("coil", base+i), False)) for i in range(n)]
        try:
            with self._lock:
                r = self._cli.read_coils(base, count=n, **{_UNIT_KW: self.cfg.unit_id})
            return None if r.isError() else list(r.bits[:n])
        except Exception as e:
            self.last_error = str(e); return None

    # convenience: decode Status_Word bits (D212, PLC v2.1)
    @staticmethod
    def status_flags(word):
        return {
            'module_ready':  bool(word & (1 << 0)),
            'servo_on':      bool(word & (1 << 1)),
            'stop_released': bool(word & (1 << 2)),
            'manual_mode':   bool(word & (1 << 3)),
            'start_req':     bool(word & (1 << 4)),
            'stop_req':      bool(word & (1 << 5)),
            'reset_req':     bool(word & (1 << 6)),
            'jog_active':    bool(word & (1 << 7)),
        }


# ═══════════════════════════════════════════════════════════════
# Self-test (no PLC needed — uses SIM loopback)
# ═══════════════════════════════════════════════════════════════
def _self_test():
    print("HAS_MODBUS =", HAS_MODBUS)

    print("\n=== DINT encode/decode round-trip ===")
    for v in (0, 1, -1, 45123, -45123, 360000, -360000, 2147483647, -2147483648):
        for wo in ("low_first", "high_first"):
            regs = enc_dint(v, wo)
            back = dec_dint(regs, wo)
            assert back == v, (v, wo, regs, back)
    print("  all round-trips OK (both word orders)")

    print("\n=== SIM loopback: stream + read back ===")
    cfg = ModbusConfig(dir=[1,-1,-1,1,-1,1], offset=[0,0,0,0,0,0],
                       lim_lo=[-185]*6, lim_hi=[185]*6)
    rob = ModbusRobot(cfg, sim=True)
    rob.connect()
    print("  backend:", rob.backend, " connected:", rob.connected)
    target = [10.5, -20.0, 30.25, 0.0, 45.0, -90.0]
    rob.stream_point(target)
    st = rob.read_status()
    print("  sent model deg :", target)
    print("  cmd (dir/off)  :", [round(x,3) for x in rob.model_to_robot(target)[0]])
    print("  read-back deg  :", [round(x,3) for x in st['actual_deg']])

    print("\n=== limit clamp test ===")
    cfg2 = ModbusConfig(lim_lo=[-90]*6, lim_hi=[90]*6)
    rob2 = ModbusRobot(cfg2, sim=True); rob2.connect()
    cmd, clamped = rob2.model_to_robot([200, -200, 0, 0, 0, 0])
    print("  in [200,-200,..] → clamped:", clamped, " out:", cmd[:2])


if __name__ == "__main__":
    _self_test()
