// ======================================================
// Robot 6-Axis Control ST
// FX5U + FX5-80SSC-G + MR-J5-G
// Version 3.4  (set A: STOP latch + E-stop + alarm stop sequencing,
//               set B: PC heartbeat watchdog on all motion,
//               set C: command validation + Last_Reject,
//               set D: pause/resume with feedback, Follow removed)
//
// NOTHING IN THIS FILE HAS BEEN COMPILED OR RUN. Read the VERIFY
// lists (sets C/D directly below, sets A/B further down) before
// the first run on the machine.
//
// ── v3.4 set C: THE PLC VALIDATES EVERY MOTION COMMAND ──
//   C1 CT slot write (Ct_Cmd = 1, section 22) is executed only when
//      1 <= Ct_Slot <= 100, every Ct_Pattern_n is 0 or 3, every
//      Ct_Speed_n is 1 or more, and the target is valid (C2).
//      Otherwise NOTHING is written to the module and Last_Reject
//      gets the code. Ct_Ack still echoes Ct_Seq (the handshake
//      never hangs) - the PC must read Last_Reject after the ack.
//      A slot write rejected while a CT block is running (M212 AND
//      an axis BUSY) also triggers the stop latch on the next scan
//      (M_CtRej_Stop -> M_Stop_Trig, section 3.5), because the
//      module would flow into a slot that still holds an old point.
//      "Running" includes the scans between the arm and the first
//      BUSY bit (M212 AND Ct_Start_Hold): the block is committed
//      to start there as well.
//   C2 Target validation (section 5, every scan, before the
//      REAL_TO_DINT conversion). Step 1 tests the RAW bits of the
//      high word of each target (D101, D103, .. D111, bits 7..E all
//      TRUE = NaN/INF) without any REAL instruction. Step 2, only
//      when step 1 passed, range-checks against the per-axis
//      WIRE-frame limits Tgt_Min_Jn / Tgt_Max_Jn. Result:
//      M_Target_OK. When it is FALSE the conversion is skipped
//      (J*_Target_Cmd keep the last valid values), a classic
//      point_move is refused (Last_Reject = 7, D124.1 cleared,
//      Cmd_Ack NOT advanced - section 15) and a CT slot write is
//      refused with code 4.
//      A refused Cmd_Seq stays refused (M_Cmd_Rej / Cmd_Rej_Seq):
//      because Cmd_Ack is not advanced, a D124.1 set again later
//      with the SAME Cmd_Seq would otherwise start a move to
//      whatever D100-D111 hold by then. It is refused again with
//      code 7 until the PC sends a different Cmd_Seq. The PC must
//      use a new Cmd_Seq for every point_move (it does).
//      The position error Err_J1..6 (section 7.5) is no longer
//      computed: it was a REAL subtraction on the raw target (an
//      operation error on NaN/INF) and only Follow mode read it.
//   C3 CT arm (Ct_Cmd = 2) additionally requires M212 (CT owner
//      bit D124.6) and Alarm_Code = 0. Refused -> Ct_Start_OK = 0
//      and Last_Reject = 5.
//      (final round) It also requires that NO axis is BUSY (NOT
//      M_Any_Busy, this scan's value from section 3.5). Sets C/D had
//      left this condition out on purpose ("consecutive blocks arm
//      while BUSY of the previous block is still settling"), but
//      section 24 cannot tell BUSY of the previous block from BUSY
//      for the new arm: an axis still BUSY at the arm never got its
//      start and the new block ran WITHOUT it - a partial-axis block,
//      i.e. an unexpected path, reported as started (Ct_Start_OK = 1;
//      simulator review P2.1, final round LAD-1). The arm is now
//      refused instead (code 5); the PC waits for D212.D = 0 and
//      arms again.
//   C4 NOT implemented on purpose: when the Ct_Start_Hold of
//      section 24 gives up, nothing is stopped (a zero-travel axis
//      may never show BUSY). Behaviour as before.
//      (final round) While the hold waits for such an axis, section
//      24 no longer raises [Cd.184] again on an axis that has ALREADY
//      shown BUSY since the arm (M_CtSeen1..6): it used to, and an
//      axis that had finished a short block ran the table a second
//      time from No.1. See section 24.
//
//   Last_Reject (D184-D185, DINT, PLC -> PC). Written when the PLC
//   evaluates a CT command (new Ct_Seq) or a classic point_move
//   request; it keeps its value until the next evaluation.
//      0 = last command accepted
//      1 = Ct_Slot out of range (1..100)
//      2 = a Ct_Pattern_n is not 0 / 3
//      3 = a Ct_Speed_n is below 1
//      4 = CT slot write: target not a valid number / outside range
//      5 = CT arm refused by the gate (same moment Ct_Start_OK = 0);
//          final round: also when any axis is still BUSY (D212.D)
//      6 = unknown Ct_Cmd (new Ct_Seq with Ct_Cmd not 1 / 2)
//      7 = classic point_move refused: target invalid
//      8 = classic point_move refused: gate closed (manual mode off,
//          module not ready, forced stop or servo OFF; final round:
//          also a JOG bit set in D126 or the reserved bit D124.5 = 1)
//          - refused, NOT queued, so nothing starts by itself on
//          Servo ON / on JOG release
//          NOT covered: a point_move requested while the CT owner bit
//          D124.6 is set is still HELD BACK (D124.1 and the Cmd_Seq
//          stay pending, no code) and goes out on the scan D124.6
//          falls - the scan section 23 raises its release stop hold,
//          so the module normally refuses that start and the move is
//          acknowledged but lost. It is not refused with 8 because the
//          old GUI can issue the next MOVEJ while its MOVEL worker is
//          still releasing D124.6 (gui/program_ui.py _movel_worker:
//          the result is published before ct_owner(False) has run). A
//          PC must wait for its own CT release before a point_move.
//   It is written BEFORE Ct_Ack moves / in the same scan Cmd_Ack
//   moves, and an accepted command writes 0, so the PC never reads
//   a stale code after an acknowledge.
//   A point_move request that is DROPPED (start inhibit - section
//   13 cancel block - or pause latched - section 13.5; Cmd_Ack :=
//   Cmd_Seq, D124.1 cleared) also clears a code 7 left by an older
//   request, so the drop is not read as a target refusal. The drop
//   shows on D212.A / .B / .C / .8, not in Last_Reject. CT codes
//   are not touched by a drop.
//
// ── v3.4 set D: PAUSE / RESUME WITH FEEDBACK; FOLLOW REMOVED ──
//   D1 Pause (D124.7). New section 13.5 (after section 13). The PLC
//      CONSUMES the request (clears D124.7) on the scan it sees it:
//      it latches M_Pause_Latch only if at least one axis is BUSY,
//      M_Pause_Allow is set and no start inhibit is active;
//      otherwise the request is ignored. While Ct_Start_Hold is
//      TRUE (CT block armed, axes not BUSY yet) the consumed
//      request waits in the internal bit M_Pause_Pend and is
//      decided when the hold has resolved - D212.8 can therefore
//      appear up to Ct_Start_Hold_Cnt (50) scans after the request.
//      M_Pause_Allow = "section 15 / 22 started a positioning and
//      no stop trigger / start inhibit / CT release has aborted it
//      since". [Cd.6] restarts every axis the module still holds
//      in "Stopped", whatever stopped it; without this bit a pause
//      taken on a later JOG could latch and its Resume would
//      restart a move that an EARLIER STOP had aborted.
//      While latched the six [Cd.180]
//      stop bits are held TRUE until Stop_MinHold_Scans elapsed AND
//      every axis feedrate is 0 (M_All_AxStop), then released.
//      D212.8 = latched. D212.9 = latched AND stop bits released
//      AND all axes at rest (plus one more Stop_MinHold_Scans of
//      settle after the release, so the module has seen the stop
//      signal OFF before a restart is written; section 23's
//      CT-release stop hold restarts that settle time).
//   D2 Resume (D124.8). Acted on ONLY when the pause is latched AND
//      ready: K1 is written ONCE to [Cd.6] of all six axes
//      (U1\G4303, 4403, 4503, 4603, 4703, 4803), then the latch and
//      D124.8 are cleared. K0 is not written back. Latched but not
//      ready: the request stays pending and fires when ready. No
//      pause latched: the request is consumed and does nothing - a
//      Resume after STOP can never restart an aborted move.
//   D3 The gates "AND NOT M_Pause_Latch" (JOG M500, classic M501,
//      CT arm) now really block starts during a pause. Any stop
//      trigger / start inhibit (STOP, E-stop, alarm, heartbeat)
//      cancels the pause through set A's cancel block (section 13).
//      That block got two lines: M_Pause_Allow := FALSE, and the
//      Last_Reject clean-up described above. Additions in section
//      13.5:
//        * while M_Start_Inhibit, K0 is written to the six [Cd.6]
//          words, so a restart command the module has not consumed
//          yet cannot survive a stop;
//        * servo OFF while paused (PC request or forced stop M331,
//          neither is a stop trigger) drops the pause latch;
//        * a classic point_move requested while the pause is
//          latched is DROPPED (Cmd_Ack := Cmd_Seq, D124.1 cleared).
//          The M501 gate alone only held it back, and it would
//          have started in the very scan the Resume cleared the
//          latch - together with the [Cd.6] restart.
//   D4 Removed: test bit M999 and the old pause block ("IF M214 AND
//      U1\G31501 <> 0" / "IF M215 OR M999").
//   D5 Removed: Follow mode - section 21 (chase loop), its tuning
//      (Follow_Max_Reg D128, Kp_Reg D130), the feed-forward decode
//      (FF_Reg1..6 D134-D144), M_Follow_Active, M_Follow_Block and
//      Err_J1..6. The heartbeat watchdog (section 20) is KEPT.
//      D124.5 is still decoded as M211 and is still tested in
//      section 15 - RESERVED, the PC writes 0 (a 1 there blocks the
//      classic point_move; final round: it is refused with code 8,
//      it was held back before).
//      The JOG outputs that section 21's ELSE cleared "when NOT
//      M500" are cleared by section 9 on the same condition.
//
// New / changed status bits (PLC -> PC, D212 Status_Word):
//   D212.8 (bit 8)  = PAUSE LATCHED          (M_Pause_Latch)
//   D212.9 (bit 9)  = PAUSED AND READY       (M_Pause_Ready; a
//                     Resume will be accepted)
//   D212.D (bit 13) = ANY AXIS BUSY (U1\G31501 bits 0-5 <> 0). It
//                     shows M_Any_Busy, which is in the label list
//                     below; the bit itself needs no further label.
//   D212.E (bit 14) = PROTOCOL MARKER, always TRUE in this ladder:
//                     Last_Reject, D212.8/.9 and PLC-consumed pause
//                     / resume requests exist. The old ladder never
//                     sets it.
//
// NEW global labels of sets C and D to declare:
//   Last_Reject     : Double Word [Signed], ASSIGN DEVICE D184
//                     (D184-D185, read by the PC)
//   M_Target_OK     : Bit - target D100-D111 valid, all six axes
//   M_Tgt_Raw_OK    : Bit - no target is NaN / INF (raw-bit test)
//   M_Any_Busy      : Bit - any of axes 1-6 BUSY (U1\G31501.0-.5)
//   M_CtRej_Stop    : Bit - one-scan stop request from section 22
//   M_Pause_Rel     : Bit - pause: stop bits have been released
//   M_Pause_Ready   : Bit - paused and ready (D212.9)
//   M_Pause_Pend    : Bit - pause request consumed, not decided yet
//                     (waits for Ct_Start_Hold)
//   M_Pause_Allow   : Bit - a positioning started by section 15 /
//                     22 has not been aborted: a pause may latch
//   M_Cmd_Rej       : Bit - Cmd_Rej_Seq is a refused sequence
//   Cmd_Rej_Seq     : Double Word [Signed] - Cmd_Seq of the last
//                     point_move refused with code 7 or 8
//   Pause_Min_Cnt   : Double Word [Signed] - pause hold / settle
//                     countdown
//   M_CtSeen1 .. M_CtSeen6 : Bit - (final round) axis n has shown
//                     BUSY since the last CT arm (section 24); six
//                     labels, cleared by the arm in section 22
//   Tgt_Min_J1 .. Tgt_Min_J6 : FLOAT [Single Precision] - tunable
//   Tgt_Max_J1 .. Tgt_Max_J6 : FLOAT [Single Precision] - tunable
//   (all non-retained, no device needed except Last_Reject.)
//   Already declared and still used: M_Pause_Latch, M214, M215,
//   M211, M213, Ct_Cleanup_Cnt, Ct_Start_Hold.
//
// Labels / devices now UNUSED (no code reference - may be deleted):
//   M999 (test bit), M_Follow_Active, M_Follow_Block,
//   Follow_Max_Reg (D128), Kp_Reg (D130), Kp_Follow,
//   Max_Follow_Speed_Pct, FF_Reg1..FF_Reg6 (D134-D144),
//   Vff_J1..Vff_J6, Vel_J1..Vel_J6, Err_J1..Err_J6.
//   Unused since earlier versions, if still declared: M_PB1..M_PB6,
//   M_AxStop1..M_AxStop6, Pause_Stop_MinCnt, Pause_Restart_Hold,
//   Pause_Restart_Cnt, Pause_Restart_Pulse, M216.
//   D128-D131 and D134-D145 are no longer read by the PLC.
//
// Tunables of sets C and D:
//   Tgt_Min_Jn / Tgt_Max_Jn (section 5) - WIRE-frame target limits
//      in degree: J1 -186..186, J2 -61..77, J3 -221..151,
//      J4 -361..361, J5 -126..126, J6 -361..361 (= URDF limits
//      through the PC direction signs [+,-,+,-,-,-], +1 deg).
//   Stop_MinHold_Scans (section 3.5, set A) is REUSED as the pause
//      minimum stop hold and as the settle time after the release.
//      Changing it changes all three.
//
// Existing behaviours that changed (sets C and D):
//   * D124.7 is no longer a level the PC holds: the PLC clears it.
//     A PC that keeps re-writing D124.7 = 1 from a shadow copy
//     pauses again after every Resume - the PC must clear its
//     shadow when it sees the request consumed. Use only a GUI
//     that understands D212.E with this ladder.
//   * D124.8 no longer restarts unconditionally: without a latched
//     and ready pause it does nothing (was: K1 to [Cd.6] whenever
//     D124.8 was set).
//   * A pause requested while nothing is BUSY is dropped (D124.7
//     cleared, D212.8 stays 0). This includes the few scans between
//     a classic point_move start pulse and its BUSY.
//   * A pause is also dropped while M_Pause_Allow is FALSE: after
//     any stop / E-stop / alarm / heartbeat trip or a CT release,
//     until the next classic start or CT arm. A JOG alone can no
//     longer be paused in that state.
//   * A pause requested during a JOG (M_Pause_Allow still TRUE from
//     a move that finished normally) stops the JOG (stop bits +
//     JOG lock-out) and stays latched until Resume or STOP.
//   * While paused, JOG is locked out, a CT arm is refused (code 5)
//     and a classic point_move request is DROPPED, not queued:
//     Cmd_Ack := Cmd_Seq and D124.1 is cleared, as during a stop.
//     The PC must not send a point_move while D212.8 is set - the
//     acknowledge it gets then does NOT mean the move started.
//   * A point_move refused with code 7 cannot be re-submitted with
//     the same Cmd_Seq (refused again, whatever the target is now).
//   * CT arm without the CT owner bit (D124.6) or with an alarm
//     present is refused.
//   * A point_move / CT point outside the Tgt_* limits is refused
//     (was: sent to the module unchecked).
//   * A rejected CT point during a running block stops all axes.
//   * D124.5 (Follow) does nothing any more, except that a 1 still
//     blocks the classic point_move (refused with code 8).
//   * (final round) A point_move requested while a JOG bit is set is
//     refused with code 8. It used to wait and start on JOG release.
//   * (final round) Section 24 starts every axis at most once per
//     arm: an axis that has shown BUSY is not started again while
//     the hold waits for the others.
//   * (final round) A CT arm while any axis is BUSY (D212.D = 1) is
//     refused with code 5 (was: accepted, and the BUSY axes were
//     left out of the new block or, with all six BUSY, nothing
//     started although Ct_Start_OK = 1). This includes an axis still
//     decelerating from a JOG or finishing a classic point_move. The
//     PC must wait for D212.D = 0 before it arms.
//
// *** VERIFY on the real machine / in GX Works3 (sets C and D):
//   1. Compile: bit access D101.7 .. D101.E (and D103..D111) on the
//      words that carry the REAL labels J1..J6_Target_Deg (same
//      pattern as D212.x on Status_Word); REAL compare of a REAL
//      label against a REAL label; negative REAL constants;
//      D212.E.
//   2. D101, D103, .. D111 really are the HIGH words (sign +
//      exponent) of the float32 targets. Test from the PC: a NaN
//      and an INF target must give Last_Reject 7 (point_move) / 4
//      (CT point) and NO CPU operation error (ERR LED, SD0).
//   3. Only NaN/INF are caught by the raw-bit test. Check how this
//      FX5 treats -0.0 (H80000000 - the PC can produce it: 0.0
//      times a negative direction sign) and denormalized values as
//      inputs of a REAL instruction. If they raise an operation
//      error, extend step 1 of section 5. (Not new: the old ladder
//      had the same exposure.)
//   4. The Tgt_* limits against the real URDF limits and direction
//      signs; home / park pose and all taught points must be inside,
//      or they are refused with code 7 / 4.
//   5. Ct_Slot 1..100 matches the module's positioning data
//      (10 words per point from 6000 + 1000 x axis).
//   6. Pause mid-MOVEJ and mid-CT (pattern 3): [Cd.180] stops the
//      axes, every [Md.22] Feedrate reads 0, D212.9 comes on; then
//      [Cd.6] = 1 resumes and the rest of the table is executed.
//      Bench-test one paused CT block first.
//   7. [Cd.6] written K1 ONCE (not held) is always taken by the
//      module, and the module resets U1\G4303+100n to 0 by itself
//      - also when it refuses the restart. If a K1 can stay there,
//      a K0 write-back must be added.
//   8. [Cd.6] on an axis that has NO interrupted positioning (it
//      finished before the pause, or zero travel) gives a warning
//      only, no axis error in [Md.23] (an error would trigger the
//      alarm stop). The field-tested v3.2 engine restarted only the
//      axes that were BUSY when the pause engaged.
//   9. Stop_MinHold_Scans is long enough (real scan time!) for the
//      module to sample the stop signal ON, and OFF again before
//      the restart.
//  10. U1\G31501 bit N = axis N+1 BUSY (M_Any_Busy; same assumption
//      as section 24).
//  11. Writing K0 to [Cd.6] every scan while starts are inhibited
//      has no side effect (no warning).
//  12. A bad CT point sent while a block is running stops the
//      robot (D212.B) and shows Last_Reject.
//  13. Modbus/TCP device writes of the PC are applied only in END
//      processing, i.e. D100-D111 (and D124) cannot change between
//      two statements of one scan. Section 5 relies on it: the
//      raw-bit test and the REAL compares / REAL_TO_DINT must see
//      the SAME target. If that does not hold, copy D100-D111 into
//      six internal REAL labels with DMOV at the top of section 5
//      and run step 1, step 2 and the conversion on the copies.
//  14. Resume must never move an axis that an EARLIER stop aborted.
//      Test: point_move, STOP mid-move, JOG one axis, Pause, Resume
//      -> D212.8 must stay 0 and NO axis may move. Same test with a
//      CT block instead of the point_move, and with a Pause sent
//      right after a CT release (D124.6 falling) while BUSY is
//      still ON. Also check that BUSY (U1\G31501) really drops
//      after a STOP inside a continuous-path table (v3.2 note
//      below says a paused table keeps it ON).
//      NOT covered by M_Pause_Allow: an axis that did not take a
//      NEW start (start signal missed / refused by the module)
//      still holds the old "Stopped" data, and [Cd.6] is written
//      to all six axes. If that can happen, restart only the axes
//      that were BUSY when the pause latched (per-axis snapshot,
//      as the v3.2 engine did with M_PB1..6).
//  15. [Cd.180] asserted again on axes that are already paused
//      (section 23's hold after a CT release during a pause) does
//      not discard their restartable state, and the [Cd.6] written
//      after that hold ended (settle time reloaded) is accepted.
//  16. A CT point rejected between the arm and the first BUSY bit
//      (Ct_Start_Hold) stops the robot like item 12, and the axes
//      do not start after the stop latch has released.
//  17. (final round) Section 24 / M_CtSeen1..6: a block in which one
//      axis has zero travel and the others finish within the 50-scan
//      hold must run ONCE (no axis goes back to waypoint 1).
//  18. (final round) A point_move sent while a JOG button is held
//      gives Last_Reject 8 and nothing moves on release.
//  19. (final round) The CT arm is refused (code 5) while any axis
//      is BUSY. BUSY (U1\G31501 bits 0-5, D212.D) must therefore
//      DROP (a) after the normal end of a block (last point pattern
//      0), (b) after a STOP inside a continuous-path table once the
//      stop latch has released (compare item 14 and the v3.2 note:
//      a paused table keeps BUSY ON), (c) after a JOG release and
//      (d) after section 23's release hold. If BUSY stays ON in one
//      of these cases NO CT block can be armed any more until a
//      classic point_move has run (it replaces the stopped
//      operation) - then that case needs its own clean-up before
//      this ladder is used. Also check that D212.D never flickers ON
//      at rest.
// ***
//
// ── v3.4 set A: STOP IS NOW A LATCH; E-STOP (X0) AND ALARM USE IT ──
//
// What changed (set A only):
//   A1 STOP (D124.2) no longer pulses [Cd.180] for one scan. The
//      new section 3.5 latches M_Stop_Latch; section 13 holds the
//      axis-stop bits on all 6 axes while it is set. Release =
//      every axis [Md.22] Feedrate (U1\G2404+100n, both words) is
//      0 AND the minimum hold has elapsed, OR the give-up cap ran
//      out. D124.2 is still cleared by the PLC immediately.
//   A2 While the latch (or the E-stop) is active, pending commands
//      are cancelled every scan: Cmd_Ack := Cmd_Seq, D124.1 :=
//      FALSE, D126 := 0, Ct_Start_Hold := FALSE, D124.7/.8 and the
//      pause latch cleared (section 13).
//   A3 E-stop = input X0 (NC: ON = normal, OFF = pressed). Pressing
//      it triggers the stop latch, clears D124.0 (Servo ON request)
//      every scan while pressed, and turns the servo off once the
//      latch has released (axes at rest) or the servo-off cap ran
//      out (section 6). Nothing restarts when X0 returns - the PC
//      must request Servo ON again. U1\G5950.0 := X0 is unchanged.
//   A4 Alarm_Code <> 0 (rising edge) triggers the stop latch FIRST;
//      servo off follows by the same rule as A3. D124.0 is cleared
//      while the alarm is present (as before).
//   Start refusal: while M_Start_Inhibit (= stop latch OR E-stop)
//      JOG (M500), classic point_move (M501) and CT arm (Ct_Cmd=2
//      -> Ct_Start_OK = 0) are refused. (Follow, also listed here
//      originally, was removed in set D.)
//   ONE trigger point: M_Stop_Trig (section 3.5). Later sets add
//      their trigger (e.g. heartbeat watchdog) to that one line.
//
// ── v3.4 set B: PC HEARTBEAT WATCHDOG GUARDS ALL MOTION ──
//   B1 The PC now writes a new Heartbeat (D122) every 50 ms for
//      as long as it is connected (was: only inside point_move).
//   B2 Heartbeat stale for more than HB_Stale_Limit scans ->
//      M_HB_Trig (one scan) joins M_Stop_Trig: the stop latch
//      stops JOG / point_move / CT. The trip is latched in
//      M_HB_Trip and shown on D212.C; starts stay refused
//      (M_Start_Inhibit) until the heartbeat is back AND the PC
//      acknowledges with STOP (D124.2) or Reset Alarm (D124.3).
//      Servo stays ON on a heartbeat trip (axes hold position).
//   B3 HB_Stale_Count saturates (no more wrap to "alive"), and
//      HB_Stale_Limit: value from the Global Label table (a CONSTANT in this project; was: only the
//      label's initial value).
//   NEW labels: M_HB_Trig, M_HB_Lost_Prev, M_HB_Trip, M_HB_Init : Bit
//   (M_HB_Init must be NON-retained: it re-arms the stale start
//   at every power-up).
//   D212.C (bit 12) = PC heartbeat lost / trip not acknowledged.
//   CHANGED: a client that does not send a changing Heartbeat can
//   no longer move the robot at all. M_Start_Inhibit now also
//   includes NOT M_HB_Alive OR M_HB_Trip.
//   VERIFY: scan time -> HB_Stale_Limit (125 scans = 500 ms only
//   at 4 ms/scan).
//
// New status bits (PLC -> PC, D212 Status_Word):
//   D212.A (bit 10) = E-STOP ACTIVE      (M_EStop)
//   D212.B (bit 11) = STOP LATCH ACTIVE  (M_Stop_Latch)
//   D212.C (bit 12) = PC HEARTBEAT LOST / trip not acked (set B)
//   (Bits 8, 9 and 14: see set D above.)
//
// NEW global labels to declare (sets A and B):
//   M_EStop            : Bit - E-stop pressed (NOT X0)
//   M_EStop_Prev       : Bit - previous-scan M_EStop (edge memory)
//   M_EStop_Trig       : Bit - rising edge of M_EStop
//   M_Alarm_Prev       : Bit - previous-scan (Alarm_Code <> 0)
//   M_Alarm_Trig       : Bit - rising edge of (Alarm_Code <> 0)
//   M_Stop_Trig        : Bit - THE stop-latch trigger (one scan)
//   M_Stop_Latch       : Bit - axis stop being held (D212.B)
//   M_Start_Inhibit    : Bit - start gate: stop latch OR E-stop OR
//                        heartbeat stale / trip not acked (set B)
//   M_All_AxStop       : Bit - all 6 axes [Md.22] Feedrate = 0
//   M_SrvOff_Pend      : Bit - servo-off waiting for axes at rest
//   (M_Follow_Block of set A was removed again in set D.)
//   Stop_MinHold_Scans : Double Word [Signed] - tunable (section 3.5)
//   Stop_GiveUp_Scans  : Double Word [Signed] - tunable (section 3.5)
//   Servo_Off_Cap_Scans: Double Word [Signed] - tunable (section 3.5)
//   Stop_Min_Cnt       : Double Word [Signed] - min-hold countdown
//   Stop_Cap_Cnt       : Double Word [Signed] - give-up countdown
//   Servo_Off_Cnt      : Double Word [Signed] - servo-off countdown
//   (X0 = physical input device, no declaration needed.)
//
// Existing behaviours that changed (sets A and B):
//   * STOP holds [Cd.180] >= Stop_MinHold_Scans scans (was 1 scan).
//   * A STOP now also acknowledges a pending Cmd_Seq (Cmd_Ack :=
//     Cmd_Seq) and clears D124.1; a move/JOG/CT arm sent while
//     D212.B or D212.A is set is dropped, not queued.
//   * Servo off on alarm is DELAYED until the axes are at rest (or
//     cap) instead of the same scan; a PC Servo-OFF request that
//     arrives during that wait is delayed the same way. Servo off
//     by PC request with no alarm/E-stop, and by forced stop
//     (M331), is immediate as before.
//   * Servo ON is refused while X0 is OFF.
//   * (Set A's Follow hold-off / M_Follow_Block no longer applies:
//     Follow mode was removed in set D.)
//   * D124.0 (Servo ON request) is also cleared every scan while a
//     delayed servo off is pending, and on the scan it completes.
//   * Sections 23/24 cancel on M_Stop_Trig / M_Start_Inhibit
//     instead of M124 (same effect for a PC STOP).
//
// *** VERIFY on the real machine (sets A and B):
//   1. X0 polarity (NC) and that X0 is the E-stop input.
//   2. [Md.22] Feedrate reads 0 on every axis at rest, incl. after
//      PLC READY (U1\G5950.0) drops and while an axis is in error
//      - otherwise every stop runs to the give-up cap.
//   3. Scan time, then retune the three *_Scans constants.
//   4. [Cd.5] error reset is accepted while [Cd.180] is still ON.
// ***
//
// NOTE for all older changelog text below (v3.2 and earlier): it
// is HISTORY. Section 25 (old pause engine), M_AxStop1..6,
// M_PB1..6, Pause_Stop_MinCnt and Pause_Restart_Hold/_Cnt described
// there NO LONGER EXIST in this file - pause / resume is section
// 13.5 (set D), and D212.8 / D212.9 have the set D meaning given
// above. Section 21 (Follow), Follow_Max_Reg, Kp_Reg, FF_Reg1..6
// and everything said about "Follow" below is also gone (set D).
//
// ── v3.2: BUSY IS THE WRONG "STOPPED" SIGNAL FOR A PAUSE ──
//
// Field test 14:49 (v3.1b loaded): freeze OK, but 'restart
// ready' STILL never came. Root cause: an axis stopped by
// [Cd.180] in the middle of a CONTINUOUS-PATH table keeps its
// positioning operation ACTIVE - [Md.141] BUSY stays ON until
// the table completes or is aborted (same behavior family as
// section 23's pattern-01 lesson: "halted but active"). So
// every BUSY-based 'all axes stopped' check - v3.1's whole
// word AND v3.1b's six bits - waits forever on a paused MOVEL.
//
// v3.2 keys everything on the axis's PHYSICAL state instead:
// [Md.22] Feedrate (U1\G2404+100n, DINT) is exactly 0 when
// the axis is at rest, no matter how the module accounts the
// halted operation. Changes:
//   * new M_AxStop1..6 := (feedrate == 0), computed per scan
//   * Status_Word.9 / resume gate / restart-confirm all use
//     M_AxStop (+ a 10-scan minimum stop-signal hold,
//     Pause_Stop_MinCnt, so a quick stop can't shrink the
//     [Cd.180] level below the module's sampling cycle)
//   * restart-confirm consumes M_PBn as each axis's feedrate
//     goes non-zero again (can't re-fire [Cd.6] on an axis
//     that restarted and already finished)
//   * freeze stop-bits now assert only on snapshot axes
// BUSY (U1\G31501) is still used ONLY for the engage-time
// snapshot of which axes were executing - a role it performs
// reliably (v2.8-validated).
// New globals: M_AxStop1..M_AxStop6 : Bit,
//              Pause_Stop_MinCnt : Double Word [Signed].
//
// ── v3.1b (superseded by v3.2): axis bits 0-5 only ────────
//
// ── v3.1b: 'ALL AXES STOPPED' NO LONGER TESTS THE WHOLE WORD ─
//
// Field test 14:11 (v3.x loaded): pause froze the arm, but the
// GUI hung at "RESUMING..." - Status_Word.9 (restart ready)
// never turned on. Its condition was 'U1\G31501 = 0', i.e. the
// ENTIRE BUSY word must read zero; only bits 0-5 are our six
// axes on this 8-axis module, and the upper bits are not
// guaranteed to be 0. Both the .9 status and the resume gate
// now test ONLY bits 0-5 (matching section 24's per-axis use).
// If the GUI still reports 'restart not ready' after this fix,
// monitor U1\G31501 in GX Works3 while paused: an axis bit
// 0-5 stuck at 1 means the axis genuinely never left BUSY
// after the [Cd.180] stop - check [Md.26] (G2409+100n) and
// [Md.23] error/warning for that axis instead.
//
// ── v3.1: RESUME NOW HELD, NOT PULSED ────────────────────
//
// First field test (2026-07-17): pause froze the arm correctly
// (D212.8/.9 confirmed) but resume never moved it. Two bugs:
//   1. [Cd.6] Restart was written K1 for one scan, K0 the next.
//      The module samples control data on its own operation
//      cycle - the same race that made v2.7's one-scan [Cd.184]
//      start pulse miss ~38% of starts. The K0 could erase the
//      command before the module sampled it. Fix: hold K1 per
//      axis until THAT axis's [Md.141] BUSY confirms the
//      restart (mirror of section 24), bounded by a counter;
//      K0 is always written back on completion/give-up/STOP.
//   2. The trigger demanded the M215 rising edge and all gate
//      conditions in the SAME scan; a blocked scan consumed
//      the edge forever (D124.8 stays 1 -> no new edge). Fix:
//      treat D124.8 as a level-until-consumed request - no
//      edge memory. M216 and Pause_Restart_Pulse are gone;
//      declare Pause_Restart_Hold (Bit) and Pause_Restart_Cnt
//      (Double Word [Signed]) instead.
//
// ── v3.0: PAUSE / RESUME (freeze mid-trajectory) ─────────
//
// New feature: the GUI Pause button can now freeze an
// in-flight MOVEJ (section 15 point_move) or MOVEL (section
// 22 CT block) mid-motion and later resume it from where it
// stopped, using the Simple Motion module's own stop/restart:
//
//   freeze  = [Cd.180] Axis stop signal, U1\G30100.0 +
//             (10 x axis) - the axis decelerates on its stop
//             profile and enters the "Stopped" state; the
//             positioning data it was executing stays valid.
//   resume  = [Cd.6] Restart command, MOV K1 -> U1\G4303 +
//             (100 x axis) - the axis resumes the interrupted
//             positioning data from the current position and
//             continues the rest of the table (CT pattern-3
//             flow included). v3.1: K1 is HELD per axis until
//             that axis's BUSY confirms, then K0 written back
//             (a one-scan pulse raced the module's sampling
//             cycle and was missed - see v3.1 changelog).
//
// New command bits (PC -> PLC, D124):
//   D124.7 = Pause Request  (M214) - LEVEL: GUI sets it and
//            holds it; ladder clears it on resume or STOP.
//   D124.8 = Resume Request (M215) - ladder acts on rising
//            edge, fires the restart pulse, then clears the
//            bit itself (like D124.1-.3; PC must clear its
//            local shadow copy).
//
// New status bits (PLC -> PC, D212 Status_Word):
//   D212.8 = Pause latched  (freezing - stop bits may still
//            be held while axes decelerate)
//   D212.9 = Paused         (latched AND all 6 axes BUSY off
//            -> decel finished, restart is ready)
//
// Behavior / interlocks:
//   * The stop bits are HELD per axis until that axis's own
//     [Md.141] BUSY drops (v2.7/v2.8 lesson: 1-scan pulses
//     race the module's sampling cycle), then released so
//     [Cd.6] restart is accepted (restart is ignored while
//     the stop signal is still ON).
//   * Restart is only pulsed on the axes that were actually
//     BUSY when the pause engaged (M_PB1..6 snapshot) - a
//     restart on an axis with no interrupted positioning
//     would raise a module warning.
//   * A pause that arrives during the section-24 start hold
//     (axes not BUSY yet) waits for the hold to finish
//     before engaging - stopping a not-yet-started axis is
//     a no-op and would strand the block.
//   * STOP (M124, section 13) always cancels a pause: latch
//     and both request bits are cleared, so a resume after
//     STOP does nothing (the aborted move must not restart).
//   * While paused: JOG is blocked (section 8), the classic
//     MoveJ trigger is blocked (section 15), Follow mode is
//     forced off (section 21), and a new CT arm is refused
//     (section 22 gate -> Ct_Start_OK=0) - nothing may start
//     a NEW motion while axes sit in the restartable
//     "Stopped" state, or the interrupted data would be lost.
//
// New globals to declare:
//   M214, M215          : Bit - decode of D124.7 / D124.8
//   M_Pause_Latch       : Bit - pause engaged (drives D212.8)
//   M_PB1..M_PB6        : Bit - per-axis BUSY snapshot taken
//                         when the pause engaged (restart mask)
//   Pause_Restart_Hold  : Bit - [Cd.6] K1 being held, waiting
//                         for the axes to move again (v3.1)
//   Pause_Restart_Cnt   : Double Word [Signed] - bounded hold
//                         give-up counter (v3.1)
//   M_AxStop1..M_AxStop6 : Bit - axis [Md.22] Feedrate == 0,
//                         the pause path's 'stopped' truth (v3.2)
//   Pause_Stop_MinCnt   : Double Word [Signed] - minimum scans
//                         the [Cd.180] stop level is held (v3.2)
//   (M216 / Pause_Restart_Pulse from v3.0 are OBSOLETE - safe
//    to leave declared but nothing references them anymore)
//
// *** VERIFY in GX Works3 / on hardware before production:
//   1. [Cd.6] Restart U1\G4303+100n resumes a positioning
//      interrupted by [Cd.180] axis stop, including operation
//      pattern 3 (continuous path) tables mid-flow, and the
//      module keeps prefetching the remaining slots after the
//      restart (bench-test one paused MOVEL block first!).
//   2. Restart while [Md.26] axis operation status is not
//      "Stopped" is rejected with a warning only (no alarm).
//   3. U1\G31501 bit N = axis N+1 BUSY (same per-axis mapping
//      assumption as sections 24 - already flagged in v2.8).
// ***
//
// ── v2.8: CT START HOLD RELEASED PER AXIS, NOT PER MODULE ─
//
// Bug (found via motion_20260711_093816 events/track pages):
// v2.7's hold released ALL SIX [Cd.184] bits the moment
// U1\G31501 <> 0 - i.e. when the FIRST axis reported BUSY.
// Axes whose module sampling cycle had not yet seen the level
// lost it on the very next scan and silently never started:
// ~6% of MOVEL blocks ran with a SUBSET of axes (e.g. J6
// frozen through all of L009 while J1-J5 completed; 25
// timeouts / 411 streams, every one with Ct_Start_OK=1 and
// all gate bits present). v2.7 shrank the old all-six miss
// (~38%) to this partial-axis miss; the release condition was
// the remaining hole - "once the level is seen every axis
// starts" assumed one axis's BUSY implies all six saw it.
//
// Fix: section 24 now holds each axis's [Cd.184] bit only
// while THAT axis's own BUSY bit is still OFF, and drops the
// latch when all six are BUSY (or on the bounded give-up /
// STOP, as before). A started axis gets its clean falling
// edge immediately; stragglers keep the level until their own
// sampling cycle catches it.
//
// *** VERIFY in GX Works3 device monitor: U1\G31501 bit N =
//     axis N+1 BUSY ([Md.141]) - the per-axis bit mapping this
//     fix (and M_MoveJ_Busy's word test) assumes. ***
//
// ── v2.7: CT START PULSE NOW HELD UNTIL BUSY CONFIRMS ────
//
// Bug: section 22's Ct_Cmd=2 branch raised the [Cd.184]
// positioning-start signals (G30104.0..G30154.0) for exactly
// ONE scan (section 15's ELSE forces them FALSE every other
// scan). The Simple Motion module samples [Cd.184] on its own
// operation cycle, unsynchronized with the CPU scan, so a
// 1-scan pulse is sometimes never seen: the arm/start gate
// passes (Ct_Start_OK=1), yet no axis ever starts - all 6
// freeze together, intermittently (~38% of MOVEL starts in
// motion_20260710_095428/111807.csv; the PC-side CT timeout +
// retry added 2026-07-10 recovers each one at the cost of
// ~5-8 s). Per the Simple Motion manual the start signal
// should be HELD until [Md.141] BUSY acknowledges the start,
// not pulsed.
//
// Fix: section 22 now only latches Ct_Start_Hold; the new
// section 24 (placed LAST so it wins over section 15's
// every-scan FALSE, same reasoning as section 22's placement)
// holds all six [Cd.184] bits TRUE until U1\G31501 ([Md.141]
// BUSY, any axis - same module-wide-word assumption as
// M_MoveJ_Busy, see section 7) turns ON, bounded by a scan
// counter so it can never hold forever. STOP (M124) cancels
// the hold. Section 15's own MOVEJ start pulse has the same
// 1-scan weakness but has not shown the symptom (programs
// here are MOVEL-only); apply the same hold there if MOVEJ
// ever starts timing out.
//
// ── v2.6: CLASSIC POINT_MOVE NOW SELF-RESETS ITS ─────────
// ── POSITIONING-DATA IDENTIFIER (Da.1) EVERY TRIGGER ─────
//
// Bug: classic point_move (section 15, "Positioning Data No.2")
// and the CT engine's Ct_Slot=2 (section 22) are the SAME
// physical Simple Motion registers (Z0 := 10*(Ct_Slot-1) from
// base 6000/7000/.../11000 - see section 22). ct_point() rewrites
// a slot's identifier/operation-pattern word every time it loads
// one, but section 15 only ever wrote slot 2's speed + target
// fields, never its identifier. So any CT (MoveL "CT smooth")
// trajectory with >=2 waypoints left slot 2's identifier at
// "continuous" (H0103) permanently. The next classic jog would
// land on its near-zero-delta hold target, and because the
// identifier still said "continuous" the module auto-flowed into
// slot 3's stale leftover target - every axis twitched, and
// whichever axis's old slot-3 waypoint was furthest away jumped
// hard. Confirmed 2026-07-07: jogging J1 dragged J2-J6 along, J6
// worst (its stale slot-3 target happened to be furthest off).
//
// Fix: force slot 2's identifier to H0100 (control method 01H
// ABS Linear1, operation pattern 00b = single/stop - same b15-b8/
// b1-b0 layout as Ct_Ident_x in section 22) on every single
// trigger, for all 6 axes, right alongside the existing speed/
// target writes. This makes point_move fully self-contained: it
// can no longer inherit a stale pattern from whatever the CT
// engine (or anything else reusing slot 2) left behind.
//
// A Python-side mitigation (gui/PLC.py: PlcServo.ct_owner(False)
// now also force-rewrites slot 2 via ct_point() when CT ownership
// is released) already covers this from the PC side, but this
// ladder fix is the actual root cause and makes the fix hold even
// if a future PC-side change forgets to re-cleanse slot 2.
//
// ── v2.5: HELD XYZ JOG MOVED OFF THE CT RING, ONTO ─────
// ── FOLLOW + VELOCITY FEED-FORWARD (ported from v2.2) ──
//
// Why: v2.4's held Cartesian (XYZ/RxRyRz) jog used a "rolling
// terminator" ring of positioning-data slots (section 22/23) that
// needed a per-point Ct_Seq/Ct_Ack handshake, per-axis identifier
// bit-packing, and a periodic ring re-seat. In practice this gave
// three separate, hard-to-fully-eliminate bug classes: identifier
// bit-layout errors (alarm 1B24H "Control method setting error"),
// [Md.141] BUSY never clearing after a jog (blocking the next JOG),
// and stutter/lag from the blocking Modbus handshake per point.
//
// Cross-checked against a real working smooth-jog reference
// (github.com/ycheng517/ar4_ros_driver): its hardware interface
// streams ONE combined position+velocity setpoint per control-loop
// tick over a single non-blocking round trip - no pre-loaded
// waypoint table with completion flags at all. This project already
// had the equivalent mechanism half-built: v2.2's Position-Follow
// mode with velocity feed-forward (Vel_Jx := Vff_Jx + Err_Jx *
// Kp_Follow), which v2.4 had dropped when it added the CT engine.
//
// v2.5 ports that Follow+Vff mechanism back in (section 21, D134-
// D144 below) and makes it the ONLY path for the held XYZ jog. Each
// tick is a single stream_point() write (target + feed-forward
// velocity, both non-blocking) - the whole CT-ring bug class cannot
// occur on this path because it never touches the positioning-data
// table.
//
// The CT engine (section 22/23) is UNCHANGED and still used for
// MoveL when the GUI's "CT smooth" box is checked - only the JOG
// use of the rolling-terminator ring was removed GUI-side.
//
// ── v2.4: POINT-BY-POINT CONTINUOUS TRAJECTORY ──────────
// This build goes back to the simple v2.0/v2.1 point_move
// mechanism (NO Follow streaming, NO velocity feed-forward)
// and adds "Continuous Trajectory Positioning Control":
//
//   The PC sends a MoveL as a SEQUENCE OF POINTS, one at a
//   time (reusing the point_move data path D100-D111 ->
//   J1..J6_Target_Cmd). Each point is written into its own
//   positioning-data slot (No.1, No.2, ...) with the
//   OPERATION PATTERN ([Da.1], the 2-bit field b15-b14):
//       * a CONTINUOUS point (not the last)  -> pattern 11b = 3
//       * the LAST point of the move         -> pattern 00b = 0
//   After the points are loaded, ONE start ([Cd.184] from
//   No.1) makes the module FLOW through them with no decel
//   stop between points (continuous path) -> smooth, the
//   module builds its own velocity profile in hardware.
//   Each of the 6 axes runs its own table (per axis).
//
//   Identifier word (offset +0 of the 10-word data block):
//       pattern 3 -> H C001  (op11 | accel0 | decel0 | ctrl 01H ABS Linear1)
//       pattern 0 -> H 0001  (op00 | ... | 01H)
//       (v2.4 text. These constants were WRONG and are no longer
//        written: the word is H0100 + pattern = H0103 / H0100, see
//        the FIX note in section 22.)
//
//   NOTE ON "continuous": operation pattern 11 only flows if
//   the NEXT slot exists when the current one finishes, so
//   the PC loads ALL points (one at a time) BEFORE the single
//   start. A lone point with pattern 11 and a stale next slot
//   would NOT be continuous.
//
//   Section 22 (new) does the slot write + start via a
//   Ct_Seq/Ct_Ack handshake on the D128 block. M212 (D124.6)
//   = "CT owns the axes" and blocks the classic point_move
//   trigger (section 15, M501) so the two never fight.
//   Abort = normal STOP (D124.2).
//
//   The Position-Follow section 21 is LEFT IN as a fallback:
//   the GUI uses Continuous Trajectory for MoveL when the
//   "CT smooth" box is ON (the intended v2.4 path); MoveJ /
//   MoveC / HOME, and MoveL with the box OFF, still stream
//   through Follow as before. A tap is still point_move.
//
//   New globals to declare (see D150 map below):
//     M212, Ct_Cmd, Ct_Seq, Ct_Slot,
//     Ct_Pattern_1..6 (DINT, PER AXIS: 3 or 0),
//     Ct_Speed_1..6 (DINT), Ct_Ack,
//     Ct_Start_OK (DINT, D182-183 - 1/0 outcome of the Ct_Cmd=2 arm/start
//     gate; PC must check this, Ct_Ack alone cannot tell success from a
//     silently-refused start - see section 22),
//     Ct_Ident_1..6 (Word, internal per-axis identifier), Z0 (index).
//   *** VERIFY in GX Works3: indexed buffer-memory access
//       "U1\G6004Z0" / DMOV(.., U1\G6006Z0) compiles (else
//       use TO/DTO with a computed address). ***
//
// Changelog from v2.0:
// - Fixed: Default Common_Speed (was writing to J1_Target_Deg)
// - Fixed: JOG speed DMOV now uses Common_Speed for all axes
// - Fixed: Positioning Start bit now pulses via Cmd_Seq/Cmd_Ack
//   handshake instead of relying on a raw edge of D124.1
//   (more tolerant of PC-side bit timing issues)
// - Fixed: Alarm Reset bit now pulses ON then OFF instead of
//   staying latched at 1
// - Fixed: Status_Word / D212 naming made consistent
//   (always written as Status_Word.x)
// - Added: Alarm_Code now reads real per-axis error code
//   *** NOTE: U1\G4302/4402/.../4802 addresses for axis error
//   code are INFERRED from the +100 per-axis offset pattern
//   seen in this file. NOT verified against the FX5-80SSC-G
//   manual. Confirm the correct "Axis error No." buffer memory
//   address before relying on this in production. ***
// - Added: PLC_Scan_Counter as an independent watchdog counter
//   (separate from Heartbeat_Echo) so PC can detect a PLC that
//   has stopped scanning, vs. one that just hasn't received
//   new data.
// - Changed: Common_Speed is now a PERCENTAGE (0-100) instead
//   of a raw command unit value. 100% = 2,000,000 command
//   units. New variable Common_Speed_Cmd holds the converted
//   command-unit value and is used in all DMOV calls to the
//   servo / motion module. Default speed changed from 200000
//   (raw) to 10 (%), which is the same physical speed as before.
//   Input is clamped to 0-100 to guard against bad PC values.
// - NOT changed: U1\G35 forced stop override. Per explicit
//   request this is left as-is. Review before real machine use.
// - Added: Position-Follow Mode (section 21) + Heartbeat
//   Watchdog (section 20) to support Modbus_Robot.py's
//   stream_point() continuous MoveL streaming, which has
//   NO Seq/Ack and NO Start-bit trigger. Previously there
//   was NO PLC logic that reacted to streamed targets at
//   all - the discrete Positioning Start (section 15) only
//   reacts to point_move(), never to stream_point().
//   Follow mode computes a proportional chase speed from
//   (Target - Actual) every scan instead of re-triggering
//   a discrete accel/decel profile per update, to avoid
//   jerking when the PC streams fast.
//
//   New variables required (declare in global variable list):
//     M211                 : Bit  - Follow Mode Request (D124.5)
//     M_Follow_Active       : Bit  - internal, follow mode enabled
//     M_HB_Alive             : Bit  - internal, watchdog OK flag
//     HB_Last_Value          : Double Word [Signed], VAR_GLOBAL
//     HB_Stale_Count         : Double Word [Signed], VAR_GLOBAL
//     HB_Stale_Limit         : Double Word [Signed], VAR_GLOBAL
//                              (set initial value - see tuning
//                              note in section 20; this is a
//                              SCAN COUNT, not milliseconds)
//     Err_J1...Err_J6        : FLOAT [Single Precision], VAR_GLOBAL
//     Vel_J1...Vel_J6        : FLOAT [Single Precision], VAR_GLOBAL
//     Kp_Follow              : FLOAT [Single Precision], VAR_GLOBAL
//                              (initial suggestion: 2.0 - MUST tune)
//     Max_Follow_Speed_Pct   : FLOAT [Single Precision], VAR_GLOBAL
//                              (initial suggestion: 20.0 - MUST tune)
//     FF_Reg1...FF_Reg6      : Double Word [Signed], VAR_GLOBAL   [v2.5]
//                              mapped to D134,D136,D138,D140,
//                              D142,D144 (desired vel x100,
//                              PC-computed, 0 = no feed-forward)
//     Vff_J1...Vff_J6        : FLOAT [Single Precision], VAR_GLOBAL [v2.5]
//
//   PC-SIDE CHANGE REQUIRED (Modbus_Robot.py):
//   stream_point() currently does not set any command bit.
//   Must call _wr_d124(5, True) once before starting a
//   MoveL stream loop, and _wr_d124(5, False) when the
//   stream ends / robot should stop chasing.
//
// - Added: Mode Arbitration (section 7.5) so JOG, MoveJ
//   (point_move/Positioning), and MoveL (Follow/streaming)
//   cannot fight over the same physical output bits
//   (U1\G30101.0 etc.) or speed registers (U1\G4318 etc.)
//   in the same scan. Priority, highest first:
//     1. STOP (M124) - always wins, handled in section 13
//     2. JOG button held (any D126 bit set) - operator
//        input always overrides automatic motion
//     3. MoveJ in progress (busy) - blocks Follow/JOG
//        re-trigger until the discrete move is done
//     4. MoveL Follow (M211) - continuous chase
//   M_MoveJ_Busy now reads the REAL "[Md.141] BUSY signal"
//   at U1\G31501 (confirmed against FX5 Simple Motion
//   manual IB-0300253, page 18-19/364) instead of the
//   earlier tolerance-based fallback. See section 7.5 for
//   the bit-mapping assumption that still needs a quick
//   confirm on real hardware (module-wide word, whole-word
//   <>0 check used since all 6 axes always start/stop
//   together in this program).
//
//   New variables required (declare in global variable list):
//     M_JOG_Active           : Bit  - internal, any JOG button held
//     M_MoveJ_Busy           : Bit  - internal, MoveJ point-move in progress
//
// - CORRECTED (confirmed against manual IB-0300253,
//   page 364/366): two buffer memory addresses guessed
//   in earlier versions were WRONG:
//     1. Alarm Reset (section 14) was writing to
//        U1\G4303+100n, which is actually "[Cd.6] Restart
//        command" - a completely different function. The
//        correct address for "[Cd.5] Axis error reset" is
//        4302+100n. This has been corrected; previous
//        versions may have been pulsing Restart instead
//        of resetting the axis error.
//     2. Alarm_Code (section 18) was reading from
//        U1\G4302+100n (control-data range - wrong table
//        entirely). The correct address for "[Md.23] Axis
//        error No." (monitor data) is 2406+100n. Corrected.
//
// Register Map
//
// PC -> PLC
// D100-D111 = J1-J6 Target REAL / Float32 / Degree
// D112-D113 = Common Speed DINT
// D114-D115 = Accel DINT
// D116-D117 = Decel DINT
// D118-D119 = Move Type DINT
// D120-D121 = Cmd Seq DINT
// D122-D123 = Heartbeat DINT
// D124      = Command Bits
// D126      = JOG Bits
// D128-D129 = UNUSED since v3.4 set D (was Follow_Max_Reg)
// D130-D131 = UNUSED since v3.4 set D (was Kp_Reg)
// D132-D133 = Max_Speed_Reg DINT   (cmd units at 100%, e.g. 2000000, 0=keep) [NEW]
//   Internal: Speed_Per_Pct DINT = Max_Speed_Reg/100 (or 20000 default)
// D134-D145 = UNUSED since v3.4 set D (was FF_Reg1..6, the velocity
//             feed-forward of the removed Follow mode)
// --- Continuous Trajectory engine (section 22) ---              [v2.4]
// D124.6    = M212 CT owner/active bit
// D150-D151 = Ct_Cmd DINT      (0 idle, 1 write-slot, 2 arm/start)
// D152-D153 = Ct_Seq DINT      (handshake; PC increments per command)
// D154-D155 = Ct_Slot DINT     (positioning data No. 1..100 to write)
// D156-D167 = Ct_Pattern_1..6 DINT  (PER AXIS: 3=continuous, 0=stop; the identifier
//             word written is H0100 + pattern = H0103 / H0100, see section 22)
//             D156,158,160,162,164,166
// D168-D179 = Ct_Speed_1..6 DINT  (per-axis [Da.8] cmd speed, x1e-3 deg/min)
//             D168,170,172,174,176,178
// D180-D181 = Ct_Ack DINT      (PLC -> PC echo of Ct_Seq)
// D182-D183 = Ct_Start_OK DINT (PLC -> PC; written on every Ct_Cmd=2:
//             1 = arm/start gate passed and the axis start pulse fired,
//             0 = gate failed, no start pulse - see section 22. Ct_Ack
//             alone cannot tell the PC this: Ct_Ack echoes Ct_Seq
//             unconditionally even when the gate blocks the start, so
//             a refused start looked identical to a successful one.)
//   (the point's 6 joint angles reuse the point_move regs D100-D111
//    -> J1..J6_Target_Cmd, so no separate target registers are needed)
// D184-D185 = Last_Reject DINT (PLC -> PC; 0 = last command accepted,   [v3.4 set C]
//             1 slot, 2 pattern, 3 speed, 4 CT target invalid,
//             5 CT arm refused, 6 unknown Ct_Cmd, 7 point_move target
//             invalid, 8 point_move refused by the gate - see the set C
//             notes at the top)
//

// PLC -> PC
// D200-D211 = J1-J6 Actual REAL / Float32 / Degree
// D212-D213 = Status Word DINT
// D214-D215 = Alarm Code DINT
// D216-D217 = Cmd Ack DINT
// D218-D219 = Heartbeat Echo DINT
// D220-D221 = PLC Scan Counter DINT   (NEW - add to register map / PC side)
//
// Scale
// 1 degree = 100000 command unit
//
// Command Bits D124
// D124.0 = Servo ON Request
// D124.1 = Start Move Request
// D124.2 = Stop Request
// D124.3 = Reset Alarm Request
// D124.4 = Manual Mode Request
// D124.5 = RESERVED, PC writes 0 (M211; was Follow Mode Request)
// D124.6 = CT owner/active (M212)
// D124.7 = Pause Request  (M214) - cleared by the PLC when consumed   [v3.4 set D]
// D124.8 = Resume Request (M215) - cleared by the PLC when consumed   [v3.4 set D]
//
// JOG Bits D126
// D126.0  = J1+
// D126.1  = J1-
// D126.2  = J2+
// D126.3  = J2-
// D126.4  = J3+
// D126.5  = J3-
// D126.6  = J4+
// D126.7  = J4-
// D126.8  = J5+
// D126.9  = J5-
// D126.10 = J6+
// D126.11 = J6-
//
// Status_Word Bits D212
// D212.0 = Module Ready
// D212.1 = Servo ON
// D212.2 = Forced Stop Released
// D212.3 = Manual Mode
// D212.4 = Start Request
// D212.5 = Stop Request
// D212.6 = Reset Request
// D212.7 = JOG Active
// D212.8 = PAUSE LATCHED                               [v3.4 set D]
// D212.9 = PAUSED AND READY (Resume will be accepted)   [v3.4 set D]
// D212.A = E-STOP ACTIVE (X0 OFF)            (bit 10)  [v3.4]
// D212.B = STOP LATCH ACTIVE                 (bit 11)  [v3.4]
// D212.C = PC HEARTBEAT LOST / trip not acked (bit 12)  [v3.4 set B]
// D212.D = ANY AXIS BUSY (M_Any_Busy)        (bit 13)  [v3.4]
// D212.E = PROTOCOL MARKER, always TRUE     (bit 14)  [v3.4 sets C/D]
//
// New internal bit memory used by fixes in this version:
// M127 = previous-scan state of M126 (kept for diagnostics, not
//         used for triggering anymore — see Cmd_Seq/Cmd_Ack)
// M128 = previous-scan state of M125 (edge memory for alarm reset)
// M501 = Start Move trigger (Cmd_Seq/Cmd_Ack mismatch AND M126)
// M502 = rising edge of Alarm Reset request
//
// New global variable used by fixes in this version:
// PLC_Scan_Counter : Double Word [Signed], VAR_GLOBAL_RETAIN, D220
//
// ======================================================
// Speed Scale Change (v2.1 update)
// ------------------------------------------------------
// Common_Speed from the PC is now a PERCENTAGE (0-100),
// NOT a raw command unit value.
//   100%  -> 2,000,000 command units
//   1%    -> 20,000 command units
// Conversion: Common_Speed_Cmd = Common_Speed * 20000
//
// Common_Speed_Cmd (Double Word [Signed], VAR_GLOBAL) is
// the actual command-unit speed used for every DMOV to
// the servo / motion module. Common_Speed itself is left
// untouched as the raw 0-100 percentage from the PC.
// ======================================================


// ======================================================
// 1. Decode Command Bits
// ======================================================

M120 := D124.0;       // Servo ON Request
M126 := D124.1;       // Start Move Request
M124 := D124.2;       // Stop Request
M125 := D124.3;       // Reset Alarm Request
M210 := D124.4;       // Manual Mode Request
M211 := D124.5;       // RESERVED (was Follow Mode Request; Follow removed in v3.4 set D, PC writes 0)
M212 := D124.6;       // Continuous-Trajectory owner/active (v2.4, section 22)
M214 := D124.7;       // Pause Request  (consumed by the PLC in section 13.5, v3.4 set D)
M215 := D124.8;       // Resume Request (consumed by the PLC in section 13.5, v3.4 set D)

// ======================================================
// 2. Decode JOG Bits
// ======================================================

M300 := D126.0;       // J1+
M301 := D126.1;       // J1-
M302 := D126.2;       // J2+
M303 := D126.3;       // J2-
M304 := D126.4;       // J3+
M305 := D126.5;       // J3-
M306 := D126.6;       // J4+
M307 := D126.7;       // J4-
M308 := D126.8;       // J5+
M309 := D126.9;       // J5-
M310 := D126.A;      // J6+
M311 := D126.B;      // J6-


// ======================================================
// 3. PLC Ready / Forced Stop / Module Ready
// ======================================================

U1\G5950.0 := X0;     // PLC Ready command

// Commissioning setting
// U1\G35 = 1 means forced stop invalid.
// *** LEFT UNCHANGED PER REQUEST ***
// Review this again for real machine safety before
// running on actual hardware. This disables the forced
// stop input check at the module level.
U1\G35 := 1;

M320 := U1\G31500.0;        // Motion Module Ready
M330 := (U1\G4231 = 1);     // Forced Stop Released
M331 := (U1\G4231 = 0);     // Forced Stop Active


// ======================================================
// 3.5 Stop Latch / E-stop supervisor  (v3.4)
//
// Runs BEFORE every section that can start or stop motion,
// so the latch decided here is what sections 6-24 see in
// this same scan.
//
// M_Stop_Latch = "hold [Cd.180] axis stop on all 6 axes".
// Section 13 writes the stop bits from it (TRUE while set,
// FALSE otherwise), so the pause block and sections 23/24,
// which rely on running after section 13, work as before.
// ======================================================

// ------------------------------------------------------
// *** TUNABLE CONSTANTS - all are SCAN COUNTS, not ms ***
// scans = time_ms / scan_time_ms. Read the real scan time
// in GX Works3 (PLC diagnostics / scan time monitor).
// Values below assume ~4 ms/scan (same assumption as the
// HB_Stale_Limit note in section 20):
//   Stop_MinHold_Scans   10  -> ~40 ms   minimum time the
//       stop level is held, so the module's own sampling
//       cycle cannot miss it (v2.7/v2.8 lesson).
//       set D: REUSED by the pause (section 13.5) as its minimum
//       stop hold and as the settle time between releasing the
//       stop signal and reporting "ready" (D212.9).
//   Stop_GiveUp_Scans   750  -> ~3 s     longest time the
//       stop level is held if the feedrates never read 0.
//       Must be longer than the slowest deceleration stop.
//   Servo_Off_Cap_Scans 1000 -> ~4 s     longest time servo
//       off is delayed after E-stop / alarm. Keep it larger
//       than Stop_GiveUp_Scans.
// *** If the real scan is FASTER than assumed, these caps get
// shorter in time. A give-up cap that expires during the
// deceleration releases the latch with the axes still moving:
// new starts are accepted again and (E-stop / alarm) section 6
// cuts the servo at that moment. Servo_Off_Cap_Scans is only a
// backstop for a re-triggered latch. Retune BEFORE first run.
// ------------------------------------------------------
// TUNED 2026-11-20 for the MEASURED scan time of this PLC: ~1.43 ms
// (D220 counted ~700 scans/s at idle). Times kept as designed:
// min hold 40 ms, give-up 3 s, servo-off cap 4 s. Use the shortest
// observed scan; if the scan time changes, recompute = ms / scan.
Stop_MinHold_Scans := 30;
Stop_GiveUp_Scans := 2200;
Servo_Off_Cap_Scans := 3000;
// set B: PC heartbeat watchdog limit (scan count, section 20).
//   HB_Stale_Limit 125 -> ~500 ms at 4 ms/scan. The PC sends a
//   new Heartbeat every 50 ms; keep this at 5x that or more, so
//   one delayed Modbus transaction does not trip it.
// NOT assigned here: in this project HB_Stale_Limit is declared as a
// CONSTANT (VAR_GLOBAL_CONSTANT) - writing it gives conversion error
// 0x11041F80. Set its value in the Global Label table (Initial Value
// column): 125 at 4 ms/scan, i.e. 500 ms / scan time; never below
// 250 ms worth of scans.

// E-stop input. X0 is NC: ON = normal, OFF = pressed.
M_EStop := NOT X0;
M_EStop_Trig := M_EStop AND NOT M_EStop_Prev;
M_EStop_Prev := M_EStop;

// Alarm: Alarm_Code is computed in section 18, so this is
// LAST scan's value. Edge only - a persisting alarm must not
// re-trigger the latch every scan (it re-arms only after the
// alarm has cleared, or on a new stop request).
M_Alarm_Trig := (Alarm_Code <> 0) AND NOT M_Alarm_Prev;
M_Alarm_Prev := (Alarm_Code <> 0);

// All six axes at rest: [Md.22] Feedrate (DINT, 2404+100n),
// low word and high word both 0.
M_All_AxStop := (U1\G2404 = 0) AND (U1\G2405 = 0)
AND (U1\G2504 = 0) AND (U1\G2505 = 0)
AND (U1\G2604 = 0) AND (U1\G2605 = 0)
AND (U1\G2704 = 0) AND (U1\G2705 = 0)
AND (U1\G2804 = 0) AND (U1\G2805 = 0)
AND (U1\G2904 = 0) AND (U1\G2905 = 0);

// set C/D: at least one of OUR six axes is BUSY ([Md.141], bits 0-5
// of U1\G31501 only - the upper bits of the word belong to axes 7/8
// of this 8-axis module and are not guaranteed to be 0, v3.1b
// lesson). Used by the pause latch (section 13.5) and the rejected
// CT point stop (section 22).
M_Any_Busy := U1\G31501.0 OR U1\G31501.1 OR U1\G31501.2
OR U1\G31501.3 OR U1\G31501.4 OR U1\G31501.5;

// *** THE ONE STOP TRIGGER POINT ***
// Add any future stop source (e.g. heartbeat watchdog) to
// this line only.
// set B: + PC heartbeat lost (M_HB_Alive is LAST scan's value,
// section 20 runs later - one scan of delay is irrelevant here).
// Edge only: a PC that stays away must not re-trigger the latch.
M_HB_Trig := NOT M_HB_Alive AND NOT M_HB_Lost_Prev;
M_HB_Lost_Prev := NOT M_HB_Alive;

// The trip is LATCHED (D212.C) so the PC can still see it after
// its heartbeat came back, and nothing restarts by itself. It is
// acknowledged by a STOP request (D124.2) or a Reset Alarm
// request (D124.3) arriving while the heartbeat is alive again.
// (At power-up / before the PC connects the heartbeat is stale,
// so the trip is set; the PC acknowledges it once on connect.)
IF M_HB_Trig THEN
M_HB_Trip := TRUE;
END_IF;
IF M_HB_Trip AND M_HB_Alive AND (M124 OR M125) THEN
M_HB_Trip := FALSE;
END_IF;

// set C: + M_CtRej_Stop. Section 22 (late in the scan) raises it
// when a CT slot write was REJECTED while a CT block is running or
// armed (start hold still waiting for BUSY): the
// module would otherwise flow into a slot that still holds an old
// point. It is consumed here on the NEXT scan and cleared right
// after use, so it is a one-scan trigger like the others.
M_Stop_Trig := M124 OR M_EStop_Trig OR M_Alarm_Trig OR M_HB_Trig OR M_CtRej_Stop;
M_CtRej_Stop := FALSE;

// PLC clears the PC's stop request itself, immediately (as before).
IF M124 THEN
D124.2 := FALSE;
END_IF;

IF M_Stop_Trig THEN
M_Stop_Latch := TRUE;
Stop_Min_Cnt := Stop_MinHold_Scans;
Stop_Cap_Cnt := Stop_GiveUp_Scans;
END_IF;

// Release: at rest AND minimum hold elapsed, or give-up cap.
// On the trigger scan the counters are still loaded, so the
// stop level is held for at least Stop_MinHold_Scans scans.
IF M_Stop_Latch THEN
IF (M_All_AxStop AND (Stop_Min_Cnt < 1)) OR (Stop_Cap_Cnt < 1) THEN
M_Stop_Latch := FALSE;
ELSE
IF Stop_Min_Cnt > 0 THEN Stop_Min_Cnt := Stop_Min_Cnt - 1; END_IF;
IF Stop_Cap_Cnt > 0 THEN Stop_Cap_Cnt := Stop_Cap_Cnt - 1; END_IF;
END_IF;
END_IF;

// Start gate used by sections 8, 13, 13.5, 15, 22, 24.
// set B: also while the PC heartbeat is stale or its trip has not
// been acknowledged - JOG (D126 is zeroed by the cancel block in
// section 13), point_move and CT arm are all refused.
M_Start_Inhibit := M_Stop_Latch OR M_EStop OR NOT M_HB_Alive OR M_HB_Trip;


// ======================================================
// 4. Default Common Speed (Percentage Input)
// D112-D113 = Common_Speed (0-100 %)
// Default speed = 10%  (equivalent to old 200000 command
// unit default, under the new 2,000,000 = 100% scale)
// ======================================================

// v3.4 (simulator review): "< 1", not "= 0" - a NEGATIVE value used to
// be clamped to 0 below and reached the module as speed 0.
IF Common_Speed < 1 THEN
Common_Speed := 10;       // Default 10%
END_IF;

// Clamp to valid percentage range 0-100, in case the
// PC sends an out-of-range value.
IF Common_Speed < 0 THEN
Common_Speed := 0;
END_IF;

IF Common_Speed > 100 THEN
Common_Speed := 100;
END_IF;

// PC-adjustable MAX SPEED (command units at 100%).
// D132 = Max_Speed_Reg (DINT, VAR_GLOBAL, mapped to D132).
// When the PC writes a value > 0 it overrides the default
// 2,000,000; otherwise keep 2,000,000. Speed_Per_Pct is the
// per-1% factor (= max / 100) used for the JOG / positioning
// speed. (Internal DINT, declare Speed_Per_Pct.)
// NOTE: the module's own [Pr] speed-limit parameter still caps
// the real speed - raising this above that limit has no effect.
IF Max_Speed_Reg > 0 THEN
Speed_Per_Pct := Max_Speed_Reg / 100;
ELSE
Speed_Per_Pct := 20000;          // 2,000,000 / 100 (default)
END_IF;

// Convert percentage to actual command-unit speed.
Common_Speed_Cmd := Common_Speed * Speed_Per_Pct;


// ======================================================
// 5. Validate Target, then Convert REAL Degree to DINT
//    Command Unit.  Scale: degree * 100000
//
// v3.4 set C (C2): the target D100-D111 is checked EVERY scan
// before it is converted. M_Target_OK = all six axes valid.
//   Step 1 - RAW BITS, no REAL instruction: a float32 whose
//     exponent bits are all ones is NaN or INF. The exponent is
//     bits 7..E of the HIGH word (D101, D103, .. D111; bit F is
//     the sign). FX5 raises an operation error when a REAL
//     instruction gets NaN/INF as input, so this test must come
//     first and must not touch J*_Target_Deg as a REAL.
//   Step 2 - only when step 1 passed: range check against the
//     per-axis WIRE-frame limits below. This also keeps
//     REAL_TO_DINT inside the DINT range (361 deg * 100000).
// Invalid target -> the conversion is SKIPPED, J*_Target_Cmd
// keep their previous (last valid) values, and
//   - section 15 refuses a classic point_move (Last_Reject = 7),
//   - section 22 refuses a CT slot write       (Last_Reject = 4).
// ======================================================

// ------------------------------------------------------
// *** TUNABLE CONSTANTS - target limits, WIRE frame, degree ***
// = URDF joint limits mapped through the PC's direction signs
// [+,-,+,-,-,-], plus 1 deg margin. The WIRE frame is what the
// PC writes into D100-D111 (and what D200-D211 show). If the
// PC's direction signs or the URDF limits change, change these.
// ------------------------------------------------------
Tgt_Min_J1 := -186.0;
Tgt_Max_J1 := 186.0;
Tgt_Min_J2 := -61.0;
Tgt_Max_J2 := 77.0;
Tgt_Min_J3 := -221.0;
Tgt_Max_J3 := 151.0;
Tgt_Min_J4 := -361.0;
Tgt_Max_J4 := 361.0;
Tgt_Min_J5 := -126.0;
Tgt_Max_J5 := 126.0;
Tgt_Min_J6 := -361.0;
Tgt_Max_J6 := 361.0;

// Step 1: raw exponent bits (high word bits 7..E all TRUE = NaN/INF).
M_Tgt_Raw_OK := TRUE;
IF D101.7 AND D101.8 AND D101.9 AND D101.A
AND D101.B AND D101.C AND D101.D AND D101.E THEN
M_Tgt_Raw_OK := FALSE;      // J1 target is NaN / INF
END_IF;
IF D103.7 AND D103.8 AND D103.9 AND D103.A
AND D103.B AND D103.C AND D103.D AND D103.E THEN
M_Tgt_Raw_OK := FALSE;      // J2 target is NaN / INF
END_IF;
IF D105.7 AND D105.8 AND D105.9 AND D105.A
AND D105.B AND D105.C AND D105.D AND D105.E THEN
M_Tgt_Raw_OK := FALSE;      // J3 target is NaN / INF
END_IF;
IF D107.7 AND D107.8 AND D107.9 AND D107.A
AND D107.B AND D107.C AND D107.D AND D107.E THEN
M_Tgt_Raw_OK := FALSE;      // J4 target is NaN / INF
END_IF;
IF D109.7 AND D109.8 AND D109.9 AND D109.A
AND D109.B AND D109.C AND D109.D AND D109.E THEN
M_Tgt_Raw_OK := FALSE;      // J5 target is NaN / INF
END_IF;
IF D111.7 AND D111.8 AND D111.9 AND D111.A
AND D111.B AND D111.C AND D111.D AND D111.E THEN
M_Tgt_Raw_OK := FALSE;      // J6 target is NaN / INF
END_IF;

// Step 2: range check - REAL compares, ONLY inside this IF.
M_Target_OK := FALSE;
IF M_Tgt_Raw_OK THEN
M_Target_OK := TRUE;
IF (J1_Target_Deg < Tgt_Min_J1) OR (J1_Target_Deg > Tgt_Max_J1) THEN M_Target_OK := FALSE; END_IF;
IF (J2_Target_Deg < Tgt_Min_J2) OR (J2_Target_Deg > Tgt_Max_J2) THEN M_Target_OK := FALSE; END_IF;
IF (J3_Target_Deg < Tgt_Min_J3) OR (J3_Target_Deg > Tgt_Max_J3) THEN M_Target_OK := FALSE; END_IF;
IF (J4_Target_Deg < Tgt_Min_J4) OR (J4_Target_Deg > Tgt_Max_J4) THEN M_Target_OK := FALSE; END_IF;
IF (J5_Target_Deg < Tgt_Min_J5) OR (J5_Target_Deg > Tgt_Max_J5) THEN M_Target_OK := FALSE; END_IF;
IF (J6_Target_Deg < Tgt_Min_J6) OR (J6_Target_Deg > Tgt_Max_J6) THEN M_Target_OK := FALSE; END_IF;
END_IF;

// Convert only a valid target; otherwise keep the previous values.
IF M_Target_OK THEN
J1_Target_Cmd := REAL_TO_DINT(J1_Target_Deg * 100000.0);
J2_Target_Cmd := REAL_TO_DINT(J2_Target_Deg * 100000.0);
J3_Target_Cmd := REAL_TO_DINT(J3_Target_Deg * 100000.0);
J4_Target_Cmd := REAL_TO_DINT(J4_Target_Deg * 100000.0);
J5_Target_Cmd := REAL_TO_DINT(J5_Target_Deg * 100000.0);
J6_Target_Cmd := REAL_TO_DINT(J6_Target_Deg * 100000.0);
END_IF;


// ======================================================
// 6. Servo ON / OFF
// ======================================================

// v3.4: E-stop / alarm / pending delayed servo off -> clear the
// Servo ON request every scan (so nothing restarts by itself; the
// PC must request it again AFTER the stop sequence has finished).
// M120 is the already-decoded copy of D124.0 (section 1, this
// scan). M_SrvOff_Pend is last scan's value here, so the request
// is also dropped on the scan the pending servo off completes: a
// Servo ON sent while the axes are still decelerating (alarm
// already reset / X0 already back) cannot turn the delayed servo
// off into a one-scan OFF pulse followed by an automatic ON.
IF M_EStop OR (Alarm_Code <> 0) OR M_SrvOff_Pend THEN
D124.0 := FALSE;        // Clear Servo ON request
M120 := FALSE;
END_IF;

// v3.4: no servo ON while the E-stop is pressed or an alarm is
// present (the alarm case was already forced OFF below before).
IF M120 AND M320 AND M330 AND NOT M_EStop AND (Alarm_Code = 0) THEN
U1\G5951.0 := TRUE;     // All axes servo ON
END_IF;

// v3.4: E-stop / alarm -> if the servo is ON, arm a DELAYED servo
// off. Alarm_Code is last scan's value; section 3.5 already
// triggered the stop latch from the same value in this scan, so
// the stop comes first.
IF M_EStop OR (Alarm_Code <> 0) THEN
IF U1\G5951.0 AND NOT M_SrvOff_Pend THEN
M_SrvOff_Pend := TRUE;
Servo_Off_Cnt := Servo_Off_Cap_Scans;
END_IF;
END_IF;

// Delayed servo off: when the stop latch has released (axes at
// rest, or its give-up cap) or the servo-off cap ran out. Once
// armed it always completes, even if X0 returns / the alarm is
// reset in the meantime.
IF M_SrvOff_Pend THEN
IF NOT M_Stop_Latch OR (Servo_Off_Cnt < 1) THEN
U1\G5951.0 := FALSE;
M_SrvOff_Pend := FALSE;
ELSE
Servo_Off_Cnt := Servo_Off_Cnt - 1;
END_IF;
END_IF;

// Forced stop active, or Servo ON request removed. While a
// delayed servo off is pending the request is already cleared
// (above), so NOT M120 must not cut the servo early. On the scan
// the pending servo off completes M120 is FALSE (cleared above),
// so this line also writes FALSE - same value, no conflict.
IF M331 OR (NOT M120 AND NOT M_SrvOff_Pend) THEN
U1\G5951.0 := FALSE;
END_IF;

// ======================================================
// 7. JOG Speed Update
// Common speed (converted to command units) is used as
// JOG speed for all axes.
// ======================================================

DMOV(Common_Speed_Cmd, U1\G4318);    // Axis #1 JOG speed
DMOV(Common_Speed_Cmd, U1\G4418);    // Axis #2 JOG speed
DMOV(Common_Speed_Cmd, U1\G4518);    // Axis #3 JOG speed
DMOV(Common_Speed_Cmd, U1\G4618);    // Axis #4 JOG speed
DMOV(Common_Speed_Cmd, U1\G4718);    // Axis #5 JOG speed
DMOV(Common_Speed_Cmd, U1\G4818);    // Axis #6 JOG speed


// ======================================================
// 7.5 Mode Arbitration
//
// Computes two interlock flags so JOG / MoveJ / MoveL never
// write to the same output bits in the same scan.
// (v3.4 set D: the shared position error Err_J1..6 that used
// to be computed here was only read by the removed Follow
// mode. It is gone - it was also a REAL instruction on the
// raw PC target, i.e. an operation error on a NaN/INF target.)
//
// FIX (confirmed against FX5 Simple Motion manual
// IB-0300253, page 18-19 + page 364): a real BUSY signal
// exists - "[Md.141] BUSY signal" at buffer memory 31501.
// Per the manual: "[Md.141] BUSY signal turns ON" when a
// positioning start signal turns ON and the axis begins
// moving, and "turns OFF" when positioning completes.
// This replaces the earlier tolerance-based fallback
// (Actual vs Target comparison), which could false-
// trigger "done" during overshoot.
//
// *** ASSUMPTION TO VERIFY ***
// 31501 is listed in the manual without a "+100n" axis
// offset, meaning it is most likely a single MODULE-WIDE
// word (one bit per axis, or a single combined flag),
// not duplicated per-axis like 2400+100n style addresses.
// Since this program always starts/stops all 6 axes
// together (synchronized MoveJ trigger in section 15),
// checking the WHOLE WORD <> 0 ("at least one axis still
// busy") is sufficient and avoids needing to know the
// exact bit-to-axis mapping. Confirm via GX Works3 device
// monitor (jog one axis alone and watch which bit(s) of
// U1\G31501 change) before relying on this for anything
// that depends on a SPECIFIC axis's busy state.
// ======================================================

// --- Any JOG button physically held? Operator input
//     always takes priority over automatic motion. ---
M_JOG_Active := (D126 <> 0);

// --- MoveJ busy: read the real [Md.141] BUSY signal ---
M_MoveJ_Busy := (U1\G31501 <> 0);

IF M124 THEN
M_MoveJ_Busy := FALSE;       // Stop request always clears busy state
END_IF;


// ======================================================
// 8. JOG Master Enable
// JOG is allowed in Manual Mode while servo is ON.
//
// *** FIX: continuous JOG self-blocking ***
// [Md.141] BUSY (U1\G31501, read into M_MoveJ_Busy) turns
// ON whenever an axis is OPERATING - that includes JOG,
// not only positioning. So gating JOG on "NOT M_MoveJ_Busy"
// was self-defeating: the moment a held JOG started moving
// the axis, BUSY went ON -> M500 went FALSE -> section 9
// cleared D126 + the JOG outputs -> the axis stopped after
// one scan. Result: a held button only twitched and never
// jogged continuously.
//
// JOG is operator priority ("JOG always wins"), so when a
// JOG is actually requested (M_JOG_Active = D126<>0) we
// bypass the BUSY gate. The BUSY that matters - a real
// MoveJ positioning move - is still kept out of JOG's way
// because Positioning (section 15) only starts when
// NOT M_JOG_Active, so it already defers to a held JOG
// (final round: such a request is refused with code 8).
// ======================================================

// v3.0: NOT M_Pause_Latch - while a move is frozen by Pause the axes
// sit in the module's restartable "Stopped" state; a JOG start would
// discard the interrupted positioning data and make [Cd.6] Restart
// invalid, so operator jog is locked out until Resume or STOP.
// (v3.4 set D: M_Pause_Latch is last scan's value here - it is
// decided in section 13.5 - so the lock-out starts one scan after
// the pause latched; the axis stop is already held by then.)
// v3.4: NOT M_Start_Inhibit - no JOG while the stop latch holds
// [Cd.180] or the E-stop is pressed (section 9 then clears D126).
M500 := M210
AND M320
AND M330
AND U1\G5951.0
AND NOT M_Pause_Latch
AND NOT M_Start_Inhibit
AND (NOT M_MoveJ_Busy OR M_JOG_Active);


// ======================================================
// 9. JOG Safety
// If JOG is not allowed, clear JOG commands.
// ======================================================

IF NOT M500 THEN

D126 := 0;               // Clear JOG command bit mask

U1\G30101.0 := FALSE;   // J1+
U1\G30102.0 := FALSE;   // J1-

U1\G30111.0 := FALSE;   // J2+
U1\G30112.0 := FALSE;   // J2-

U1\G30121.0 := FALSE;   // J3+
U1\G30122.0 := FALSE;   // J3-

U1\G30131.0 := FALSE;   // J4+
U1\G30132.0 := FALSE;   // J4-

U1\G30141.0 := FALSE;   // J5+
U1\G30142.0 := FALSE;   // J5-

U1\G30151.0 := FALSE;   // J6+
U1\G30152.0 := FALSE;   // J6-

END_IF;


// ======================================================
// 10. Same Axis Direction Interlock
// If same axis + and - are ON together,
// clear both commands for that axis.
// ======================================================

// Axis #1
IF D126.0 AND D126.1 THEN
D126.0 := FALSE;
D126.1 := FALSE;
END_IF;

// Axis #2
IF D126.2 AND D126.3 THEN
D126.2 := FALSE;
D126.3 := FALSE;
END_IF;

// Axis #3
IF D126.4 AND D126.5 THEN
D126.4 := FALSE;
D126.5 := FALSE;
END_IF;

// Axis #4
IF D126.6 AND D126.7 THEN
D126.6 := FALSE;
D126.7 := FALSE;
END_IF;

// Axis #5
IF D126.8 AND D126.9 THEN
D126.8 := FALSE;
D126.9 := FALSE;
END_IF;

// Axis #6
IF D126.A AND D126.B THEN
D126.A := FALSE;
D126.B := FALSE;
END_IF;


// ======================================================
// 11. Re-Decode JOG Bits After Interlock Cleanup
// ======================================================

M300 := D126.0;       // J1+
M301 := D126.1;       // J1-
M302 := D126.2;       // J2+
M303 := D126.3;       // J2-
M304 := D126.4;       // J3+
M305 := D126.5;       // J3-
M306 := D126.6;       // J4+
M307 := D126.7;       // J4-
M308 := D126.8;       // J5+
M309 := D126.9;       // J5-
M310 := D126.A;      // J6+
M311 := D126.B;      // J6-


// ======================================================
// 12. JOG Command Output
// ======================================================

IF M500 THEN

// Axis #1
U1\G30101.0 := M300 AND NOT M301;   // J1+
U1\G30102.0 := M301 AND NOT M300;   // J1-

// Axis #2
U1\G30111.0 := M302 AND NOT M303;   // J2+
U1\G30112.0 := M303 AND NOT M302;   // J2-

// Axis #3
U1\G30121.0 := M304 AND NOT M305;   // J3+
U1\G30122.0 := M305 AND NOT M304;   // J3-

// Axis #4
U1\G30131.0 := M306 AND NOT M307;   // J4+
U1\G30132.0 := M307 AND NOT M306;   // J4-

// Axis #5
U1\G30141.0 := M308 AND NOT M309;   // J5+
U1\G30142.0 := M309 AND NOT M308;   // J5-

// Axis #6
U1\G30151.0 := M310 AND NOT M311;   // J6+
U1\G30152.0 := M311 AND NOT M310;   // J6-

END_IF;


// ======================================================
// 13. STOP Request
//
// v3.4: driven by M_Stop_Latch (section 3.5) instead of the
// one-scan M124, so the axis-stop bits stay TRUE until every
// axis is at rest. The ELSE still writes them FALSE every
// other scan - the pause hold (section 13.5 below) and section
// 23 run AFTER it, so their TRUE wins for the scan.
// ======================================================

IF M_Stop_Latch THEN

// Clear JOG bit mask
D126 := 0;

// Clear positioning start signals
U1\G30104.0 := FALSE;   // Axis #1 Positioning start
U1\G30114.0 := FALSE;   // Axis #2 Positioning start
U1\G30124.0 := FALSE;   // Axis #3 Positioning start
U1\G30134.0 := FALSE;   // Axis #4 Positioning start
U1\G30144.0 := FALSE;   // Axis #5 Positioning start
U1\G30154.0 := FALSE;   // Axis #6 Positioning start

// Clear JOG start signals
U1\G30101.0 := FALSE;   // J1+
U1\G30102.0 := FALSE;   // J1-
U1\G30111.0 := FALSE;   // J2+
U1\G30112.0 := FALSE;   // J2-
U1\G30121.0 := FALSE;   // J3+
U1\G30122.0 := FALSE;   // J3-
U1\G30131.0 := FALSE;   // J4+
U1\G30132.0 := FALSE;   // J4-
U1\G30141.0 := FALSE;   // J5+
U1\G30142.0 := FALSE;   // J5-
U1\G30151.0 := FALSE;   // J6+
U1\G30152.0 := FALSE;   // J6-

// Axis stop command
U1\G30100.0 := TRUE;    // Axis #1 Axis stop
U1\G30110.0 := TRUE;    // Axis #2 Axis stop
U1\G30120.0 := TRUE;    // Axis #3 Axis stop
U1\G30130.0 := TRUE;    // Axis #4 Axis stop
U1\G30140.0 := TRUE;    // Axis #5 Axis stop
U1\G30150.0 := TRUE;    // Axis #6 Axis stop

// v3.0: STOP always cancels a pause - clear the latch, both
// request bits AND their already-decoded copies (M214/M215 were
// read in section 1 THIS scan, so section 13.5 further down
// would otherwise still see them TRUE and re-latch / restart).
// After a STOP the interrupted move is ABORTED: a later Resume
// finds no pause latched and does nothing (section 13.5).
M_Pause_Latch := FALSE;
D124.7 := FALSE;
D124.8 := FALSE;
M214 := FALSE;
M215 := FALSE;

// Clear stop request bit
D124.2 := FALSE;

ELSE

U1\G30100.0 := FALSE;
U1\G30110.0 := FALSE;
U1\G30120.0 := FALSE;
U1\G30130.0 := FALSE;
U1\G30140.0 := FALSE;
U1\G30150.0 := FALSE;

END_IF;

// v3.4: cancel pending commands while the stop latch holds or the
// E-stop is pressed, so nothing queued before/during the stop can
// start by itself when the latch releases / X0 returns. M126 is
// the already-decoded copy of D124.1 (section 15 and the status
// word read it later this scan). JOG outputs are already forced
// off by M500 (sections 8/9); Ct_Start_Hold is also cleared in
// section 24.
// set C: a point_move request that is DROPPED here is not a target
// refusal. A code 7 left in Last_Reject by an OLDER request would
// look like one to the PC ("Last_Reject = 7 AND D124.1 = 0"), so it
// is cleared together with the drop. The drop itself is shown by
// D212.A / .B / .C. CT codes (1-6) are left alone.
// set D: M_Pause_Allow - whatever was running is aborted now; no
// pause may latch (and so no Resume may write [Cd.6]) until section
// 15 / 22 has started a NEW positioning. See section 13.5.
IF M_Start_Inhibit THEN
IF M126 AND (Cmd_Seq <> Cmd_Ack) AND ((Last_Reject = 7) OR (Last_Reject = 8)) THEN
Last_Reject := 0;
END_IF;
Cmd_Ack := Cmd_Seq;     // pending point_move is dropped, not queued
D124.1 := FALSE;
M126 := FALSE;
D126 := 0;
Ct_Start_Hold := FALSE;
M_Pause_Latch := FALSE;
M_Pause_Allow := FALSE;
D124.7 := FALSE;
D124.8 := FALSE;
M214 := FALSE;
M215 := FALSE;
END_IF;


// ======================================================
// 13.5 Pause / Resume with feedback  (v3.4 set D)
//
// Replaces the reduced pause block that stood here (stop bits
// TRUE while D124.7 AND BUSY, restart on D124.8 OR test bit
// M999 - both removed).
//
// Placement: AFTER section 13 and its cancel block, because
//   * section 13's ELSE writes the six axis-stop bits FALSE
//     every scan the stop latch is off - the pause hold below
//     overwrites them TRUE later in the same scan, so its TRUE
//     wins; once the pause is released this block stops
//     writing them and section 13's FALSE stands (the bits
//     fall). Section 23 (later) only ever writes TRUE.
//   * M_Start_Inhibit (section 3.5), M_Any_Busy (3.5) and the
//     servo-ON output (section 6) are final for this scan, and
//     the cancel block above has already cleared the latch,
//     D124.7/.8 and M214/M215 when a stop / E-stop / alarm /
//     heartbeat trip is active.
//
// PAUSE  (D124.7, decoded M214) - the PLC CONSUMES the request
//   on the scan it sees it: D124.7 and M214 are cleared and the
//   request is kept in the internal bit M_Pause_Pend (so a later
//   whole-word D124 write of the PC cannot erase it).
//   - while Ct_Start_Hold is TRUE (CT block armed, axes not
//     BUSY yet - last scan's value, sections 22/24 run later)
//     M_Pause_Pend stays set: latching now would freeze
//     nothing and the hold would start the axes afterwards.
//     It is decided on the first scan the hold has resolved,
//     i.e. D212.8 can appear up to Ct_Start_Hold_Cnt (50) scans
//     after the request - the PC must wait that long before it
//     concludes "not taken".
//   - otherwise the pause is latched only if at least one axis
//     is BUSY, M_Pause_Allow is set, no start inhibit is active
//     and no pause is latched yet. A request that does not
//     latch is dropped (D212.8 stays 0 - that is how the PC
//     sees it was not taken).
//   M_Pause_Allow = "section 15 / 22 has started a positioning
//     and nothing has aborted it since". Set by an accepted
//     classic start and an accepted CT arm; cleared by any start
//     inhibit (section 13 cancel block) and by a CT release
//     (section 23). [Cd.6] restarts EVERY axis the module still
//     holds in "Stopped" - also one that was stopped by an
//     earlier STOP / heartbeat trip / CT release. Without this
//     bit a pause taken on a later JOG (or on a BUSY bit that
//     stayed ON after the stop) would latch, and its Resume
//     would restart the ABORTED move on those axes.
//   A classic point_move requested while the pause is latched is
//   DROPPED (Cmd_Ack := Cmd_Seq, D124.1 cleared), like during a
//   stop. It must not wait in D124.1: the resume scan clears the
//   latch before section 15 runs, and the queued start would go
//   out in the same scan as the [Cd.6] restart.
//   While latched (D212.8): the six [Cd.180] stop bits are held
//   TRUE until Stop_MinHold_Scans have elapsed AND every axis
//   [Md.22] Feedrate is 0 (M_All_AxStop, section 3.5), then
//   released. There is NO give-up cap: if the feedrates never
//   read 0 the stop level stays ON and D212.9 never comes; the
//   way out is STOP (the stop latch has its own cap).
//   D212.9 (M_Pause_Ready) = latched AND stop bits released AND
//   all axes at rest. It is additionally delayed by one more
//   Stop_MinHold_Scans after the release, so the module has
//   sampled the stop signal OFF before a restart can be written
//   (it ignores [Cd.6] while the stop signal is ON), and it is
//   held off while section 23's CT-release hold drives the stop
//   bits (Ct_Cleanup_Cnt, last scan's value). That hold (and
//   the scan D124.6 falls, on which section 23 raises the stop
//   bits later in the scan) also RELOADS the settle countdown,
//   so the settle time passes again after ITS stop bits fell
//   before READY comes back.
//
// RESUME (D124.8, decoded M215):
//   - no pause latched  -> consumed, nothing happens. After a
//     STOP / E-stop / alarm / heartbeat trip the latch is gone,
//     so a Resume can never restart an aborted move.
//   - latched AND ready -> K1 is written ONCE to [Cd.6] of all
//     six axes; the latch and D124.8 are cleared. K0 is NOT
//     written back (the module clears [Cd.6] itself; the old
//     K1-then-K0 pulse raced the module's sampling, v3.1).
//   - latched, not ready -> stays pending and fires on the
//     scan the pause becomes ready.
//
// New labels: M_Pause_Rel, M_Pause_Ready, M_Pause_Pend,
//             M_Pause_Allow : Bit,
//             Pause_Min_Cnt : Double Word [Signed].
// ======================================================

// A stop must never leave a restart command behind it: if a
// Resume was written a moment before the stop and the module
// had not consumed it yet, a K1 still sitting in [Cd.6] could
// restart the axes when the stop signal releases. K0 is written
// while starts are inhibited (the cancel block above has already
// dropped the pause, so no K1 can be written in the same scan).
IF M_Start_Inhibit THEN
MOV(K0, U1\G4303);      // Axis #1 [Cd.6] restart command OFF
MOV(K0, U1\G4403);      // Axis #2
MOV(K0, U1\G4503);      // Axis #3
MOV(K0, U1\G4603);      // Axis #4
MOV(K0, U1\G4703);      // Axis #5
MOV(K0, U1\G4803);      // Axis #6
M_Pause_Pend := FALSE;  // a pause request still waiting is dropped too
END_IF;

// ---- pause request ----
// Consumed on the scan it is seen; M_Pause_Pend carries it. (While
// starts are inhibited the cancel block above has cleared M214.)
IF M214 THEN
M_Pause_Pend := TRUE;
D124.7 := FALSE;        // consumed (also when it is ignored below)
M214 := FALSE;
END_IF;

// Decided as soon as no CT start hold is running (last scan's
// Ct_Start_Hold; it ends after Ct_Start_Hold_Cnt scans at most).
IF M_Pause_Pend AND NOT Ct_Start_Hold THEN
IF M_Any_Busy AND M_Pause_Allow AND NOT M_Start_Inhibit AND NOT M_Pause_Latch THEN
M_Pause_Latch := TRUE;
M_Pause_Rel := FALSE;
Pause_Min_Cnt := Stop_MinHold_Scans;    // minimum stop-level hold
END_IF;
M_Pause_Pend := FALSE;  // taken or ignored - never left waiting
END_IF;

// A classic point_move requested while paused is DROPPED, not
// queued (same as set A's cancel block during a stop). M_Pause_Latch
// is still TRUE here on the resume scan, so a request that arrives
// together with the Resume is dropped as well and cannot start in
// the same scan as the [Cd.6] restart further down. A code 7 left by
// an older request is cleared with it (see the cancel block).
IF M_Pause_Latch AND M126 THEN
IF (Cmd_Seq <> Cmd_Ack) AND ((Last_Reject = 7) OR (Last_Reject = 8)) THEN
Last_Reject := 0;
END_IF;
Cmd_Ack := Cmd_Seq;
D124.1 := FALSE;
M126 := FALSE;
END_IF;

// Servo OFF while paused (PC request or forced stop M331 - neither
// is a stop trigger) ends the pause: the interrupted positioning
// must not be restarted after the servo has been off. A Resume
// sent later finds no latch and does nothing.
IF M_Pause_Latch AND NOT U1\G5951.0 THEN
M_Pause_Latch := FALSE;
END_IF;

// ---- hold the stop level, then release it ----
IF M_Pause_Latch AND NOT M_Pause_Rel THEN
IF M_All_AxStop AND (Pause_Min_Cnt < 1) THEN
// Released: from this scan on the stop bits are no longer
// overwritten here, so section 13's FALSE stands.
M_Pause_Rel := TRUE;
Pause_Min_Cnt := Stop_MinHold_Scans;    // settle time before READY
ELSE
IF Pause_Min_Cnt > 0 THEN Pause_Min_Cnt := Pause_Min_Cnt - 1; END_IF;
U1\G30100.0 := TRUE;    // Axis #1 Axis stop
U1\G30110.0 := TRUE;    // Axis #2 Axis stop
U1\G30120.0 := TRUE;    // Axis #3 Axis stop
U1\G30130.0 := TRUE;    // Axis #4 Axis stop
U1\G30140.0 := TRUE;    // Axis #5 Axis stop
U1\G30150.0 := TRUE;    // Axis #6 Axis stop
END_IF;
ELSIF M_Pause_Latch THEN
IF Pause_Min_Cnt > 0 THEN Pause_Min_Cnt := Pause_Min_Cnt - 1; END_IF;
END_IF;

// Section 23's CT-release hold drives the same six stop bits. While
// it runs (Ct_Cleanup_Cnt, last scan's value) and on the scan it is
// about to start (D124.6 falling: M213 is still LAST scan's M212
// here, section 23 runs later this scan) the settle countdown is
// reloaded, so READY - and with it the [Cd.6] write - comes only
// after those stop bits have been OFF for the settle time as well
// (Stop_MinHold_Scans - 1 scans: the last reload is one scan early).
IF M_Pause_Latch AND M_Pause_Rel
AND ((Ct_Cleanup_Cnt > 0) OR (M213 AND NOT M212)) THEN
Pause_Min_Cnt := Stop_MinHold_Scans;
END_IF;

// ---- paused and ready (D212.9) ----
M_Pause_Ready := M_Pause_Latch AND M_Pause_Rel AND M_All_AxStop
AND (Pause_Min_Cnt < 1)
AND (Ct_Cleanup_Cnt < 1);

// ---- resume request ----
IF M215 THEN
IF NOT M_Pause_Latch THEN
D124.8 := FALSE;        // nothing to resume - consumed, no action
M215 := FALSE;
ELSIF M_Pause_Ready THEN
MOV(K1, U1\G4303);      // Axis #1 [Cd.6] restart command
MOV(K1, U1\G4403);      // Axis #2
MOV(K1, U1\G4503);      // Axis #3
MOV(K1, U1\G4603);      // Axis #4
MOV(K1, U1\G4703);      // Axis #5
MOV(K1, U1\G4803);      // Axis #6
M_Pause_Latch := FALSE;
M_Pause_Rel := FALSE;
M_Pause_Ready := FALSE;
D124.8 := FALSE;
M215 := FALSE;
END_IF;
// latched but not ready: the request stays pending.
END_IF;



// ======================================================
// 14. Alarm Reset (Pulse Version)
//
// FIX (v2.1): previously this bit was MOV(K1, ...) every
// scan while M125 was TRUE, and never cleared back to 0.
// Now it pulses ON for exactly one scan on the rising
// edge of M125, then is forced back to 0.
//
// FIX (confirmed against FX5 Simple Motion manual
// IB-0300253, page 366): the address used here was
// WRONG. U1\G4303+100n is "[Cd.6] Restart command", NOT
// error reset. The correct address for "[Cd.5] Axis
// error reset" is 4302+100n. Corrected below.
// ======================================================

M502 := M125 AND NOT M128;   // Rising edge of reset request
M128 := M125;                 // Previous scan state of M125

IF M502 THEN

MOV(K1, U1\G4302);      // Axis #1 [Cd.5] error reset ON
MOV(K1, U1\G4402);      // Axis #2 [Cd.5] error reset ON
MOV(K1, U1\G4502);      // Axis #3 [Cd.5] error reset ON
MOV(K1, U1\G4602);      // Axis #4 [Cd.5] error reset ON
MOV(K1, U1\G4702);      // Axis #5 [Cd.5] error reset ON
MOV(K1, U1\G4802);      // Axis #6 [Cd.5] error reset ON

D124.3 := FALSE;        // Clear reset alarm request bit

ELSE

MOV(K0, U1\G4302);      // Axis #1 [Cd.5] error reset OFF
MOV(K0, U1\G4402);      // Axis #2 [Cd.5] error reset OFF
MOV(K0, U1\G4502);      // Axis #3 [Cd.5] error reset OFF
MOV(K0, U1\G4602);      // Axis #4 [Cd.5] error reset OFF
MOV(K0, U1\G4702);      // Axis #5 [Cd.5] error reset OFF
MOV(K0, U1\G4802);      // Axis #6 [Cd.5] error reset OFF

END_IF;


// ======================================================
// 15. Move 6 Axis (Sequence-Number Triggered Version)
//
// FIX: previously triggered directly off M126, which
// stays latched TRUE for multiple scans if the PC does
// not pulse D124.1 cleanly. This caused the positioning
// start bit to also stay latched and never re-trigger
// for the next move.
//
// Now the trigger condition is: M126 is requesting a
// move AND Cmd_Seq has not yet been acknowledged
// (Cmd_Seq <> Cmd_Ack). This is tolerant of the PC
// holding D124.1 high, because once Cmd_Ack catches up
// to Cmd_Seq, M501 will not re-trigger until the PC
// sends a new Cmd_Seq value.
//
// Uses Positioning Data No.2
//
// Axis #1 No.2 speed  = U1\G6014   /  target = U1\G6016
// Axis #2 No.2 speed  = U1\G7014   /  target = U1\G7016
// Axis #3 No.2 speed  = U1\G8014   /  target = U1\G8016
// Axis #4 No.2 speed  = U1\G9014   /  target = U1\G9016
// Axis #5 No.2 speed  = U1\G10014  /  target = U1\G10016
// Axis #6 No.2 speed  = U1\G11014  /  target = U1\G11016
// ======================================================

// Trigger only if: a new Cmd_Seq is pending AND the CT engine does
// not own the axes (M212, D124.6 - the request is HELD BACK while it
// is set, see the header note under code 8).
// Final round: "NOT M_JOG_Active" (the operator holds a JOG button -
// JOG always wins) and "NOT M211" (reserved bit D124.5, was Follow
// mode - removed in v3.4 set D) are no longer part of this line. A
// request that meets one of them is REFUSED with code 8 below; it
// used to stay pending and start by itself on JOG release.
// v3.0: AND not paused - starting a new positioning while axes sit
// in the restartable "Stopped" state would discard the interrupted
// move that Resume is supposed to continue.
// v3.4: AND NOT M_Start_Inhibit - refused while the stop latch
// holds or the E-stop is pressed (section 13 has already dropped
// the pending Cmd_Seq in that case; this is the explicit gate).
M501 := M126 AND (Cmd_Seq <> Cmd_Ack) AND NOT M212
AND NOT M_Pause_Latch
AND NOT M_Start_Inhibit;

// v3.4 set C (C2): a point_move whose target is invalid (NaN/INF or
// outside the axis range, M_Target_OK from section 5) is REFUSED:
// Last_Reject = 7, the start request D124.1 is cleared, and Cmd_Ack
// is NOT advanced - the PC sees its Cmd_Seq never acknowledged and
// reads the reason in Last_Reject (D184). Clearing M501 sends this
// scan through the ELSE below (start bits stay FALSE). Nothing is
// written to the positioning data.
// A refused Cmd_Seq stays refused: Cmd_Ack was not advanced, so
// "Cmd_Seq <> Cmd_Ack" remains TRUE and a D124.1 that is set again
// later (the PC re-writing D124 from its shadow copy, e.g. together
// with the CT owner bit) would re-submit the SAME sequence against
// whatever D100-D111 hold by then - an unrequested start. M_Cmd_Rej /
// Cmd_Rej_Seq remember the refused sequence; it is refused again
// (code 7, D124.1 cleared) until the PC sends a different Cmd_Seq.
IF Cmd_Seq <> Cmd_Rej_Seq THEN
M_Cmd_Rej := FALSE;         // a new sequence - the memory is void
END_IF;

IF M501 AND (M_Cmd_Rej OR NOT M_Target_OK) THEN
IF M_Target_OK AND (Last_Reject = 8) THEN
Last_Reject := 8;          // re-submitted sequence that was refused with 8
ELSE
Last_Reject := 7;
END_IF;
D124.1 := FALSE;
M501 := FALSE;
Cmd_Rej_Seq := Cmd_Seq;
M_Cmd_Rej := TRUE;
END_IF;

// v3.4 (simulator review): a request that the gate below cannot start
// NOW (manual mode off, module not ready, forced stop, servo OFF) used
// to stay queued - D124.1 and the unacknowledged Cmd_Seq were kept and
// the move started BY ITSELF on the scan the gate opened, e.g. on
// Servo ON. It is refused instead (Last_Reject = 8), with the same
// bookkeeping as code 7: D124.1 cleared, Cmd_Ack NOT advanced, the
// refused sequence remembered so that it cannot be re-submitted.
// Final round: the same for a request made while a JOG bit is set
// (M_JOG_Active, section 7.5) or while the reserved bit D124.5 (M211)
// is 1 - both used to hold the request back in the M501 line above.
// The CT owner bit (M212) is NOT refused here, see the header.
IF M501 AND (M_JOG_Active OR M211 OR NOT (M210 AND M320 AND M330 AND U1\G5951.0)) THEN
Last_Reject := 8;
D124.1 := FALSE;
M501 := FALSE;
Cmd_Rej_Seq := Cmd_Seq;
M_Cmd_Rej := TRUE;
END_IF;

IF M501 AND M210 AND M320 AND M330 AND U1\G5951.0 THEN

// v3.4 set C: accepted - clear any older reject code so the PC
// never reads a stale one after this Cmd_Ack.
Last_Reject := 0;

// v3.4 set D: a positioning is started - a pause may latch on it
// (section 13.5) until a stop or a CT release aborts it.
M_Pause_Allow := TRUE;

// Clear JOG before positioning
D126 := 0;

// --------------------------------------------------
// Axis #1
// --------------------------------------------------
// v2.6: force No.2's identifier to ABS Linear1 / single-stop
// (H0100 = control method 01H in b15-b8, pattern 00b in b1-b0 -
// same layout as Ct_Ident_x in section 22) EVERY trigger, so a
// stale "continuous" (H0103) left by a past CT run touching
// this same physical slot can never survive into a jog.
MOV(H0100, U1\G6010);               // Axis #1 No.2 identifier (force non-continuous)
DMOV(Common_Speed_Cmd, U1\G6014);   // Axis #1 No.2 command speed
DMOV(J1_Target_Cmd, U1\G6016);      // Axis #1 No.2 target position
MOV(K2, U1\G4300);                  // Axis #1 positioning start No.2

// --------------------------------------------------
// Axis #2
// --------------------------------------------------
MOV(H0100, U1\G7010);               // Axis #2 No.2 identifier (force non-continuous)
DMOV(Common_Speed_Cmd, U1\G7014);   // Axis #2 No.2 command speed
DMOV(J2_Target_Cmd, U1\G7016);      // Axis #2 No.2 target position
MOV(K2, U1\G4400);                  // Axis #2 positioning start No.2

// --------------------------------------------------
// Axis #3
// --------------------------------------------------
MOV(H0100, U1\G8010);               // Axis #3 No.2 identifier (force non-continuous)
DMOV(Common_Speed_Cmd, U1\G8014);   // Axis #3 No.2 command speed
DMOV(J3_Target_Cmd, U1\G8016);      // Axis #3 No.2 target position
MOV(K2, U1\G4500);                  // Axis #3 positioning start No.2

// --------------------------------------------------
// Axis #4
// --------------------------------------------------
MOV(H0100, U1\G9010);               // Axis #4 No.2 identifier (force non-continuous)
DMOV(Common_Speed_Cmd, U1\G9014);   // Axis #4 No.2 command speed
DMOV(J4_Target_Cmd, U1\G9016);      // Axis #4 No.2 target position
MOV(K2, U1\G4600);                  // Axis #4 positioning start No.2

// --------------------------------------------------
// Axis #5
// --------------------------------------------------
MOV(H0100, U1\G10010);              // Axis #5 No.2 identifier (force non-continuous)
DMOV(Common_Speed_Cmd, U1\G10014);  // Axis #5 No.2 command speed
DMOV(J5_Target_Cmd, U1\G10016);     // Axis #5 No.2 target position
MOV(K2, U1\G4700);                  // Axis #5 positioning start No.2

// --------------------------------------------------
// Axis #6
// --------------------------------------------------
MOV(H0100, U1\G11010);              // Axis #6 No.2 identifier (force non-continuous)
DMOV(Common_Speed_Cmd, U1\G11014);  // Axis #6 No.2 command speed
DMOV(J6_Target_Cmd, U1\G11016);     // Axis #6 No.2 target position
MOV(K2, U1\G4800);                  // Axis #6 positioning start No.2

// --------------------------------------------------
// Start all axes in the same scan (pulse ON this scan)
// --------------------------------------------------
U1\G30104.0 := TRUE;                // Axis #1 positioning start
U1\G30114.0 := TRUE;                // Axis #2 positioning start
U1\G30124.0 := TRUE;                // Axis #3 positioning start
U1\G30134.0 := TRUE;                // Axis #4 positioning start
U1\G30144.0 := TRUE;                // Axis #5 positioning start
U1\G30154.0 := TRUE;                // Axis #6 positioning start

// Command acknowledge - tells PC this Cmd_Seq has
// been received and started. Stops M501 from
// re-triggering until PC sends a new Cmd_Seq.
Cmd_Ack := Cmd_Seq;

// Clear start request bit (best-effort; PC should
// also clear it, but Cmd_Ack is now the real guard)
D124.1 := FALSE;

ELSE

// Pulse OFF on every scan that is not the trigger scan
U1\G30104.0 := FALSE;
U1\G30114.0 := FALSE;
U1\G30124.0 := FALSE;
U1\G30134.0 := FALSE;
U1\G30144.0 := FALSE;
U1\G30154.0 := FALSE;

END_IF;

// Keep M127 updated for diagnostics / monitoring only.
// (No longer used to gate the positioning trigger.)
M127 := M126;


// ======================================================
// 16. Actual Position Monitor as REAL Degree
//
// U1\G2400 etc. are command unit DINT.
// Convert to degree REAL:
//
// degree = command unit / 100000.0
//
// Output:
// D200-D211 = REAL / Float32
// Python displays %.4f
// ======================================================

DMOV(U1\G2400, Raw_J1);
DMOV(U1\G2500, Raw_J2);
DMOV(U1\G2600, Raw_J3);
DMOV(U1\G2700, Raw_J4);
DMOV(U1\G2800, Raw_J5);
DMOV(U1\G2900, Raw_J6);

J1_Actual_Deg := DINT_TO_REAL(Raw_J1) / 100000.0;
J2_Actual_Deg := DINT_TO_REAL(Raw_J2) / 100000.0;
J3_Actual_Deg := DINT_TO_REAL(Raw_J3) / 100000.0;
J4_Actual_Deg := DINT_TO_REAL(Raw_J4) / 100000.0;
J5_Actual_Deg := DINT_TO_REAL(Raw_J5) / 100000.0;
J6_Actual_Deg := DINT_TO_REAL(Raw_J6) / 100000.0;


// ======================================================
// 17. Status Word (Consistent Naming)
//
// FIX: previously this section wrote some bits as
// "D212.x" and the variable is also mapped to D212-D213
// as "Status_Word" - same memory, two different names
// used inconsistently. Now always written as Status_Word.x
// ======================================================

Status_Word := 0;

IF M320 THEN
D212.0 := TRUE;   // Module Ready
END_IF;

IF U1\G5951.0 THEN
D212.1 := TRUE;   // Servo ON
END_IF;

IF M330 THEN
D212.2 := TRUE;   // Forced Stop Released
END_IF;

IF M210 THEN
D212.3 := TRUE;   // Manual Mode
END_IF;

IF M126 THEN
D212.4 := TRUE;   // Start Request
END_IF;

IF M124 THEN
D212.5 := TRUE;   // Stop Request
END_IF;

IF M125 THEN
D212.6 := TRUE;   // Reset Request
END_IF;

IF D126 <> 0 THEN
D212.7 := TRUE;   // JOG Active
END_IF;

// v3.4 set D: pause feedback (section 13.5).
IF M_Pause_Latch THEN
D212.8 := TRUE;   // PAUSE LATCHED                 bit 8   [v3.4 set D]
END_IF;

IF M_Pause_Ready THEN
D212.9 := TRUE;   // PAUSED AND READY (Resume will be accepted)  bit 9  [v3.4 set D]
END_IF;

IF M_EStop THEN
D212.A := TRUE;   // E-STOP ACTIVE (X0 OFF)        bit 10  [v3.4]
END_IF;

IF M_Stop_Latch THEN
D212.B := TRUE;   // STOP LATCH ACTIVE             bit 11  [v3.4]
END_IF;

IF M_HB_Trip OR NOT M_HB_Alive THEN
D212.C := TRUE;   // PC HEARTBEAT LOST / trip not acked  bit 12  [v3.4 set B]
END_IF;

// v3.4 sets C/D: PROTOCOL MARKER, always TRUE in this ladder. Tells
// the PC that Last_Reject (D184), the pause bits D212.8 / D212.9 and
// the PLC-consumed pause / resume requests exist. The old ladder
// never sets bit 14.
D212.E := TRUE;   // PROTOCOL MARKER (sets C/D)    bit 14  [v3.4 sets C/D]

// v3.4 (core review): any axis BUSY ([Md.141], M_Any_Busy from section
// 3.5, this scan). The PC had no way to tell "at rest" from "still
// executing" except by watching positions; a start sent while an axis
// is still BUSY is acknowledged by the ladder but ignored by the module
// on that axis. With this bit the PC starts only when the bit is 0.
IF M_Any_Busy THEN
D212.D := TRUE;   // ANY AXIS BUSY                 bit 13  [v3.4]
END_IF;



// ======================================================
// 18. Alarm Code (Real Per-Axis Value)
//
// FIX (confirmed against FX5 Simple Motion manual
// IB-0300253, page 364): the address used here was
// WRONG (previously guessed U1\G4302+100n, which is
// actually control-data range, not monitor data).
// The correct address for "[Md.23] Axis error No." is
// 2406+100n. Corrected below.
//
// Reads the first non-zero axis error code found,
// scanning axis #1 through #6 in order.
// ======================================================

Alarm_Code := 0;

IF U1\G2406 <> 0 THEN
Alarm_Code := U1\G2406;   // Axis #1 [Md.23] error code
ELSIF U1\G2506 <> 0 THEN
Alarm_Code := U1\G2506;   // Axis #2 [Md.23] error code
ELSIF U1\G2606 <> 0 THEN
Alarm_Code := U1\G2606;   // Axis #3 [Md.23] error code
ELSIF U1\G2706 <> 0 THEN
Alarm_Code := U1\G2706;   // Axis #4 [Md.23] error code
ELSIF U1\G2806 <> 0 THEN
Alarm_Code := U1\G2806;   // Axis #5 [Md.23] error code
ELSIF U1\G2906 <> 0 THEN
Alarm_Code := U1\G2906;   // Axis #6 [Md.23] error code
END_IF;


// ======================================================
// 19. Heartbeat Echo + PLC Independent Watchdog Counter
//
// FIX/ADD: Heartbeat_Echo alone only proves the PLC
// received and echoed back whatever the PC last sent -
// it does NOT prove the PLC is still scanning if the PC
// stops sending new Heartbeat values. PLC_Scan_Counter
// increments every scan regardless of PC traffic, so the
// PC can detect a PLC that has actually halted/faulted.
//
// PLC_Scan_Counter must be added to the register map,
// e.g. D220-D221 (Double Word [Signed], VAR_GLOBAL_RETAIN),
// and the PC side must be updated to read it.
// ======================================================

Heartbeat_Echo := Heartbeat;   // Echo PC heartbeat (existing)

PLC_Scan_Counter := PLC_Scan_Counter + 1;

IF PLC_Scan_Counter > 32000 THEN
PLC_Scan_Counter := 0;
END_IF;


// ======================================================
// 20. Heartbeat Watchdog (ALL motion since v3.4 set B)
//
// v3.4 set B: M_HB_Alive no longer guards Follow only. Section
// 3.5 turns a lost heartbeat into a stop-latch trigger and a
// start inhibit, so JOG (D126), point_move and a CT block all
// stop when the PC or the network goes away. HB_Stale_Limit is
// now assigned in the section 3.5 tunables block.
// v3.4 set D: Follow mode (section 21) is REMOVED; this watchdog
// stays - it is the only thing that stops the robot when the PC
// or the network goes away.
// (original note follows - historical, Follow no longer exists)
//
// Position-Follow mode (section 21) has NO per-point
// handshake — the PC just keeps overwriting J1-J6 Target
// continuously via stream_point(). If the PC hangs or
// disconnects, the last target value stays in the
// registers forever and the robot would otherwise keep
// chasing a stale target indefinitely.
//
// This watchdog detects "Heartbeat has not changed for
// N consecutive scans" and uses that to force Follow
// mode off, regardless of what M211 (Follow Mode Request)
// says.
//
// *** TUNING NOTE ***
// HB_Stale_Limit is a SCAN COUNT, not milliseconds.
// Convert from the PC-side watchdog_ms (default 500ms in
// Modbus_Robot.py ModbusConfig.watchdog_ms) using your
// actual PLC scan time. e.g. if scan time ~= 4ms,
// 500ms / 4ms = 125 scans. Confirm actual scan time in
// GX Works3 (PLC diagnostics / scan time monitor) and
// adjust HB_Stale_Limit accordingly before relying on it.
// ======================================================

// set B: start every power-up / RUN as "stale". Without this the
// count starts at 0 and the heartbeat looks alive for the first
// HB_Stale_Limit scans with no PC there at all.
IF NOT M_HB_Init THEN
M_HB_Init := TRUE;
HB_Last_Value := Heartbeat;
HB_Stale_Count := 361;      // = limit + 1 (limit 360, see below)
END_IF;

IF Heartbeat <> HB_Last_Value THEN
HB_Last_Value := Heartbeat;
HB_Stale_Count := 0;
ELSE
// set B: saturate just above the limit. The old unbounded count
// would wrap negative after ~2^31 scans with the PC away and
// report the heartbeat as alive again.
IF NOT (HB_Stale_Count > 360) THEN
HB_Stale_Count := HB_Stale_Count + 1;
END_IF;
END_IF;

// 2026-11-20: the limit is a LITERAL here (360 scans = ~500 ms at the
// measured ~1.4 ms scan). The project's HB_Stale_Limit label is a
// CONSTANT whose value was too small for this PLC (watchdog tripped
// between heartbeats); it is no longer used. Change 360 in THREE
// places in this section (and 361 above) if the scan time changes.
IF HB_Stale_Count > 360 THEN
M_HB_Alive := FALSE;     // PC considered unresponsive
ELSE
M_HB_Alive := TRUE;
END_IF;


// ======================================================
// 21. Position-Follow Mode - REMOVED in v3.4 set D
//
// The proportional chase loop (JOG-bit pseudo-jog toward the
// streamed D100-D111 target), its PC tuning registers
// (Follow_Max_Reg D128, Kp_Reg D130), the velocity feed-forward
// decode (FF_Reg1..6 D134-D144 -> Vff_J1..6) and the bits
// M_Follow_Active / M_Follow_Block are gone. Nothing in this
// file reads D128, D130 or D134-D145 any more.
//
// D124.5 is still decoded as M211 (section 1) and still blocks
// the classic point_move (section 15; final round: refused with
// code 8, no longer held back): it is a RESERVED bit, the PC
// always writes it 0.
//
// The JOG-start outputs (U1\G30101.0 .. U1\G30152.0) that the old
// ELSE branch of this section cleared "when NOT M500" are cleared
// by section 9 on exactly the same condition, every scan, and by
// section 13 while the stop latch is set; section 12 writes them
// only when M500. Nothing else relied on this section.
//
// The heartbeat watchdog (section 20) is KEPT.
// ======================================================


// ======================================================
// 22. Continuous Trajectory Positioning Control  (v2.4)
//
// Point-by-point continuous path built on the point_move
// data path. The PC sends a MoveL as a sequence of points,
// one at a time:
//   - each point's 6 joint angles arrive in D100-D111 and
//     are converted by section 5 to J1..J6_Target_Cmd
//     (degree x 100000 = the [Da.6] position unit), exactly
//     like a normal point_move;
//   - Ct_Cmd=1 + a new Ct_Seq writes that point into
//     positioning-data slot Ct_Slot of ALL 6 axes, with the
//     operation pattern from Ct_Pattern:
//         Ct_Pattern = 3 -> H C001 (continuous path, flow)
//         Ct_Pattern = 0 -> H 0001 (positioning complete, stop)
//     and the per-axis segment speed from Ct_Speed_1..6;
//   - after every point is loaded, Ct_Cmd=2 + a new Ct_Seq
//     starts all 6 axes from data No.1 -> the module flows
//     through the table (continuous path) building its own
//     smooth velocity profile in hardware.
//
// M212 (D124.6) = CT owns the axes; it blocks the classic
// point_move trigger (section 15, M501) so they never fight.
// Abort = normal STOP (D124.2). This section is placed LAST
// so its [Cd.184] start pulse survives section 15's every-
// scan FALSE on the arm scan.
//
// SHARED with the held XYZ JOG (rolling terminator): the same
// Ct_Cmd=1 handshake is used AFTER arming to keep (over)writing
// the upcoming ring slots just ahead of the servo while a jog is
// held - each real point Ct_Pattern=3 (H0103 continuous), with a
// terminator Ct_Pattern=0 (H0100) trailing so the module stops
// cleanly the moment the PC stops feeding (button released/stall).
// Mid-run slot writes are therefore INTENTIONAL (the IF Ct_Cmd=1
// branch is not gated on "not busy"). The module has no hardware
// 99->1 wrap, so the PC re-seats (fresh arm from the current pose)
// before the ring write pointer laps slot No.99 (~ring*seg_time).
//
// v3.4 set C: every CT command is VALIDATED here and its outcome is
// reported in Last_Reject (D184-D185, PLC -> PC): 0 = accepted,
// 1 slot / 2 pattern / 3 speed / 4 target (slot write refused,
// nothing written), 5 = arm refused by the gate, 6 = unknown
// Ct_Cmd. Ct_Ack echoes Ct_Seq in every case. A slot write that is
// refused while a CT block is running raises M_CtRej_Stop, which
// triggers the stop latch on the next scan (section 3.5).
//
// *** VERIFY in GX Works3: indexed buffer-memory access
//     "U1\G6004Z0" / DMOV(.., U1\G6006Z0) compiles. If not,
//     use the TO/DTO instruction with a computed address. ***
// ======================================================

// Build the positioning identifier word for this point - PER AXIS.
// Each axis has its OWN operation pattern (Ct_Pattern_1..6), so an axis
// can be told to flow (11=3) or stop (00=0) independently of the others.
//
// FIX (confirmed against manual IB-0300253, page 497-499 "11.4
// Positioning Data" - the actual "Configuration of positioning
// identifier" diagram): the previous H0001/HC001 constants put the
// operation pattern in b15-b14 and control method in b7-b0, which is
// BACKWARDS. The real layout of this single word is:
//   b15-b8 [Da.2] Control method   (full BYTE, needed since values run
//                                   01H..84H - e.g. 01H = ABS Linear 1)
//   b7-b4  [Da.4] Deceleration time No.  (0-3, we always use 0)
//   b3-b2  [Da.3] Acceleration time No.  (0-3, we always use 0)
//   b1-b0  [Da.1] Operation pattern (00b=0 complete, 11b=3 continuous)
// This is why the old constants never worked: HC001 and H0001 both have
// b1-b0 = "01" (neither 0 nor 3), and the control-method byte ended up
// in the WRONG half of the word - the module read garbage as [Da.2]
// Control method, which is exactly alarm 1B24H "Control method setting
// error". Since Ct_Pattern_x is already 0 or 3 (matches b1-b0 directly)
// and accel/decel No. are always 0, the correct word is simply control
// method 01H (ABS Linear 1) in the high byte plus the pattern in the
// low bits:
Ct_Ident_1 := H0100 + Ct_Pattern_1;
Ct_Ident_2 := H0100 + Ct_Pattern_2;
Ct_Ident_3 := H0100 + Ct_Pattern_3;
Ct_Ident_4 := H0100 + Ct_Pattern_4;
Ct_Ident_5 := H0100 + Ct_Pattern_5;
Ct_Ident_6 := H0100 + Ct_Pattern_6;

IF Ct_Seq <> Ct_Ack THEN

IF Ct_Cmd = 1 THEN
// ---- write ONE point into slot Ct_Slot, all 6 axes ----
// v3.4 set C (C1): validate BEFORE anything is written. The first
// failing check gives the code; 0 = accepted. On a reject NOTHING
// goes to the module buffer memory (Z0 is not even computed, so a
// bad Ct_Slot can never index outside the positioning data).
// Ct_Ack still echoes Ct_Seq below, so the PC handshake never
// hangs - the PC must read Last_Reject (D184) after the ack.
//   1 = Ct_Slot outside 1..100
//   2 = a Ct_Pattern_n that is not 0 or 3
//   3 = a Ct_Speed_n below 1
//   4 = target D100-D111 invalid (M_Target_OK, section 5)
Last_Reject := 0;
IF (Ct_Slot < 1) OR (Ct_Slot > 100) THEN
Last_Reject := 1;
ELSIF ((Ct_Pattern_1 <> 0) AND (Ct_Pattern_1 <> 3))
OR ((Ct_Pattern_2 <> 0) AND (Ct_Pattern_2 <> 3))
OR ((Ct_Pattern_3 <> 0) AND (Ct_Pattern_3 <> 3))
OR ((Ct_Pattern_4 <> 0) AND (Ct_Pattern_4 <> 3))
OR ((Ct_Pattern_5 <> 0) AND (Ct_Pattern_5 <> 3))
OR ((Ct_Pattern_6 <> 0) AND (Ct_Pattern_6 <> 3)) THEN
Last_Reject := 2;
ELSIF (Ct_Speed_1 < 1) OR (Ct_Speed_2 < 1) OR (Ct_Speed_3 < 1)
OR (Ct_Speed_4 < 1) OR (Ct_Speed_5 < 1) OR (Ct_Speed_6 < 1) THEN
Last_Reject := 3;
ELSIF NOT M_Target_OK THEN
Last_Reject := 4;
END_IF;

IF Last_Reject = 0 THEN

Z0 := 10 * (Ct_Slot - 1);          // word offset of this slot in the axis block

// [Da.1..4] identifier (offset +0) - per-axis pattern
U1\G6000Z0  := Ct_Ident_1;         // axis 1 (base 6000)
U1\G7000Z0  := Ct_Ident_2;         // axis 2 (base 7000)
U1\G8000Z0  := Ct_Ident_3;         // axis 3 (base 8000)
U1\G9000Z0  := Ct_Ident_4;         // axis 4 (base 9000)
U1\G10000Z0 := Ct_Ident_5;         // axis 5 (base 10000)
U1\G11000Z0 := Ct_Ident_6;         // axis 6 (base 11000)

// [Da.8] command speed (offset +4, x1e-3 deg/min)
DMOV(Ct_Speed_1, U1\G6004Z0);
DMOV(Ct_Speed_2, U1\G7004Z0);
DMOV(Ct_Speed_3, U1\G8004Z0);
DMOV(Ct_Speed_4, U1\G9004Z0);
DMOV(Ct_Speed_5, U1\G10004Z0);
DMOV(Ct_Speed_6, U1\G11004Z0);

// [Da.6] target position (offset +6) - reuse the point_move
// conversion (degree x 100000) already done in section 5.
DMOV(J1_Target_Cmd, U1\G6006Z0);
DMOV(J2_Target_Cmd, U1\G7006Z0);
DMOV(J3_Target_Cmd, U1\G8006Z0);
DMOV(J4_Target_Cmd, U1\G9006Z0);
DMOV(J5_Target_Cmd, U1\G10006Z0);
DMOV(J6_Target_Cmd, U1\G11006Z0);

ELSE

// Rejected point. If a CT block is running right now (CT owner bit
// AND at least one axis BUSY) the module would flow on into a slot
// that still holds an OLD point - stop instead. One-scan flag,
// consumed by M_Stop_Trig in section 3.5 on the NEXT scan (and
// cleared there). The PC then sees D212.B plus Last_Reject.
// Ct_Start_Hold (last scan's value, section 24 runs later) counts
// as running too: the block is armed and section 24 is holding the
// start bits, but no axis shows BUSY yet. The stop latch then
// clears the hold (section 13 cancel block / section 24).
IF M212 AND (M_Any_Busy OR Ct_Start_Hold) THEN
M_CtRej_Stop := TRUE;
END_IF;

END_IF;

ELSIF Ct_Cmd = 2 THEN
// ---- arm + start all 6 axes from data No.1 ----
// Ct_Start_OK reports the outcome of THIS gate check back to the PC
// (D182-183). Without it, Ct_Ack (below, unconditional) echoes the
// same value whether the gate passed or failed, so a refused start
// (e.g. Forced Stop not released, or Servo not ON yet) looked
// identical to a real one - the PC thought the move started and the
// axes just silently never received the [Cd.184] start pulse.
// v3.0: AND NOT M_Pause_Latch - arming a fresh CT block while
// paused would overwrite [Cd.3] and discard the interrupted
// table; the PC sees Ct_Start_OK=0 (refused), same as any
// other failed gate.
// v3.4: AND NOT M_Start_Inhibit - refused (Ct_Start_OK=0) while
// the stop latch holds or the E-stop is pressed.
// v3.4 set C (C3): AND M212 (the PC must own the axes for CT - also
// what keeps the classic point_move out, section 15) AND
// Alarm_Code = 0 (section 18, this scan's value).
// Final round: AND NOT M_Any_Busy (section 3.5, this scan's value of
// U1\G31501 bits 0-5). Set C had deliberately no such condition
// ("consecutive blocks arm while BUSY of the previous block is still
// settling"), but an axis that is BUSY at the arm never gets a start
// from section 24 (it cannot tell that BUSY from the confirmation of
// the new start), so the new block ran without it while Ct_Start_OK
// said 1. Refused instead: the PC waits for D212.D = 0 and arms
// again. Neither section 23 nor section 24 needs an arm while BUSY.
// v3.4 set D: M_Pause_Latch is this scan's value (section 13.5), so
// an arm on the very scan a pause latched is refused too.
// Refused -> Ct_Start_OK = 0 AND Last_Reject = 5 (same moment);
// accepted -> Ct_Start_OK = 1 AND Last_Reject = 0.
IF M210 AND M320 AND M330 AND U1\G5951.0 AND NOT M_JOG_Active
AND NOT M_Pause_Latch
AND NOT M_Start_Inhibit
AND M212
AND (Alarm_Code = 0)
AND NOT M_Any_Busy THEN
MOV(K1, U1\G4300);             // axis 1 [Cd.3] start from No.1
MOV(K1, U1\G4400);             // axis 2
MOV(K1, U1\G4500);             // axis 3
MOV(K1, U1\G4600);             // axis 4
MOV(K1, U1\G4700);             // axis 5
MOV(K1, U1\G4800);             // axis 6
// v2.7: [Cd.184] is no longer pulsed for one scan here - a
// 1-scan pulse is sampled on the module's own operation cycle
// and was intermittently MISSED (gate passed, no axis moved).
// Latch the request instead; section 24 (runs after section
// 15's every-scan FALSE) holds the six start bits TRUE until
// [Md.141] BUSY confirms the module accepted the start.
Ct_Start_Hold := TRUE;
Ct_Start_Hold_Cnt := 140;      // bounded hold, ~200 ms at the measured 1.43 ms scan (was 50 @ 4 ms)
// Final round: forget which axes showed BUSY for the previous arm
// (section 24 sets these bits again for this one).
M_CtSeen1 := FALSE;
M_CtSeen2 := FALSE;
M_CtSeen3 := FALSE;
M_CtSeen4 := FALSE;
M_CtSeen5 := FALSE;
M_CtSeen6 := FALSE;
Ct_Start_OK := 1;
Last_Reject := 0;
M_Pause_Allow := TRUE;         // set D: a block is started - a pause may latch on it (13.5)
ELSE
Ct_Start_OK := 0;
Last_Reject := 5;              // arm refused by the gate
END_IF;

ELSE
// v3.4 set C: a new Ct_Seq with a Ct_Cmd that is neither 1 nor 2.
// Nothing is done; it is still acknowledged below.
Last_Reject := 6;

END_IF;

// Last_Reject is final BEFORE Ct_Ack moves: the PC reads it only
// after it has seen Ct_Ack = Ct_Seq.
Ct_Ack := Ct_Seq;                      // acknowledge -> PC may send the next
END_IF;


// ======================================================
// 23. Continuous-Trajectory RELEASE cleanup  (v2.4)
//
// BUG FIXED: "after an XYZ (CT) jog, joint JOG 1-6 will not run
// again, and the XYZ jog itself felt laggy/delayed."
//
// Root cause (two parts):
//  (a) The identifier bit-layout bug fixed in section 22 above:
//      the terminator point was written as operation pattern 01
//      ("continuous positioning") instead of 00 ("positioning
//      complete"). Pattern 01 HALTS the axis but leaves the
//      positioning operation ACTIVE - [Md.141] BUSY stays ON and
//      the module never returns to idle, so the next JOG start is
//      refused by the module (an axis that is still "operating"
//      cannot be jogged). The real points were pattern 01 too,
//      which stops at every 0.15 s segment -> the "lag/stutter".
//      Section 22's H0100+pattern fix makes 3 = true continuous
//      path (no stop) and 0 = real positioning complete.
//
//  (b) Belt-and-suspenders (this section): even with (a), if the
//      PC releases CT ownership (M212 1->0) while the module is
//      still BUSY for any reason (e.g. the ring re-seat / timeout
//      path, or a segment still decelerating), hold an axis STOP
//      for a short bounded window so the module is FORCED back to
//      idle before the operator's next JOG/point_move. The servo
//      is already at rest by then (the terminator stopped it), so
//      this adds NO jerk; it only clears the positioning-active
//      latch. The counter bounds the hold so it can never block
//      JOG permanently.
//
// NOTE: the classic point_move ([Cd.3]=No.2, section 15) and the
// CT engine ([Cd.3]=No.1, here) writing the SAME [Cd.3] register
// with different start Nos. is NOT a conflict: M212 gates M501 so
// only one of them ever writes/starts in a given scan, and each
// engine fully rewrites [Cd.3] + its own slot(s) before starting.
// Joint JOG uses the JOG fwd/rev signals, not [Cd.3], so [Cd.3]'s
// leftover value cannot affect it.
//
// CORRECTION (v2.6): the "each engine fully rewrites its own
// slot(s)" claim above was WRONG for section 15 - it rewrote
// slot 2's speed+target every trigger but never its identifier,
// so a CT run that had previously written slot 2 (Ct_Slot=2, any
// trajectory with >=2 waypoints) left a stale "continuous"
// identifier there that a later jog would silently inherit and
// auto-flow past. Section 15 now also force-rewrites slot 2's
// identifier (H0100) every trigger - see the v2.6 changelog at
// the top of this file - so the claim is accurate as of v2.6.
//
// New globals to declare:
//   M213           : Bit  - previous-scan state of M212 (edge mem)
//   Ct_Cleanup_Cnt : Double Word [Signed], VAR_GLOBAL
// ======================================================

IF M213 AND NOT M212 THEN               // falling edge: CT ownership just released
Ct_Cleanup_Cnt := 56;               // hold axis-stop ~80 ms (56 scans at the measured 1.43 ms scan; was 20 @ 4 ms)
// v3.4 set D: whatever was still running is force-stopped by this
// hold = aborted. No pause may latch on it afterwards (its Resume
// would restart the released block) - section 13.5.
M_Pause_Allow := FALSE;
END_IF;
M213 := M212;

// v3.4: M_Stop_Trig (was M124) - any stop trigger, not only the PC's.
// Also M_Stop_Latch: a CT release (D124.6 falling) that arrives
// WHILE the latch is holding must not arm the 20-scan hold - the
// latch already forces the module idle, and the hold would keep
// [Cd.180] TRUE after D212.B has dropped (a start sent then is
// acknowledged but refused by the module).
IF M212 OR M_Stop_Trig OR M_Stop_Latch THEN
Ct_Cleanup_Cnt := 0;                // a new CT run, or STOP (section 13), owns it now
END_IF;

IF Ct_Cleanup_Cnt > 0 THEN
Ct_Cleanup_Cnt := Ct_Cleanup_Cnt - 1;
// Placed AFTER section 13, so these TRUEs win for this scan; once
// the counter reaches 0, section 13's ELSE (next scan) releases them.
U1\G30100.0 := TRUE;                // Axis #1 stop
U1\G30110.0 := TRUE;                // Axis #2 stop
U1\G30120.0 := TRUE;                // Axis #3 stop
U1\G30130.0 := TRUE;                // Axis #4 stop
U1\G30140.0 := TRUE;                // Axis #5 stop
U1\G30150.0 := TRUE;                // Axis #6 stop
END_IF;


// ======================================================
// 24. CT start-signal hold  (v2.7)
//
// Section 22's Ct_Cmd=2 branch used to raise [Cd.184]
// (G30104.0..G30154.0) for ONE scan only - section 15's
// ELSE forces those bits FALSE on every non-MOVEJ-trigger
// scan, so the pulse lived exactly one scan. The module
// samples [Cd.184] on its own operation cycle (not synced
// to the CPU scan), so the pulse was intermittently missed:
// the gate passed, Ct_Start_OK said 1, and all six axes
// silently never started (~38% of MOVEL starts; see the
// motion_20260710_*.csv analysis). The Simple Motion manual
// pattern is to HOLD the start signal until [Md.141] BUSY
// confirms, then release - which is what this section does.
//
// Placement: MUST stay after section 15 in scan order (last
// in the file is safest - same reasoning as section 22's
// placement note). Each scan section 15's ELSE writes FALSE
// first, then this block overwrites TRUE while the hold is
// active; when the hold ends, section 15's ELSE keeps the
// bits FALSE, giving the next start a clean rising edge.
//
// U1\G31501 <> 0 ("any axis BUSY") reuses M_MoveJ_Busy's
// module-wide-word assumption (section 7 - verify per-axis
// bit mapping in GX Works3 device monitor if ever needed).
// All six axes are held together, so once the level is seen
// every axis starts - the old failure was purely the 1-scan
// pulse racing the sampling phase.
//
// Final round (M_CtSeen1..6): the v2.8 per-axis release below looked
// only at the PRESENT BUSY bit, so while the hold was still waiting
// for a straggler (an axis with zero travel may never show BUSY, note
// C4) an axis whose BUSY had dropped again - because it had already
// FINISHED the block - got [Cd.184] raised a second time: a new rising
// edge, the table ran again from No.1 (back to waypoint 1, then on to
// the end). Each axis now remembers that it has shown BUSY since the
// arm (M_CtSeenN, cleared by the arm in section 22). The start bit is
// raised only for axes that have not been seen, and the hold ends
// when every axis has been seen (or the count runs out, as before).
// An axis that was still BUSY from the PREVIOUS block on the arm scan
// would be "seen" at once and get no start for the new block. The arm
// gate of section 22 therefore refuses an arm while any axis is BUSY
// (NOT M_Any_Busy, VERIFY item 19), so every bit set here belongs to
// this arm.
//
// New globals to declare:
//   Ct_Start_Hold     : Bit  - start request latched, waiting on BUSY
//   Ct_Start_Hold_Cnt : Double Word [Signed], VAR_GLOBAL
//   M_CtSeen1 .. M_CtSeen6 : Bit - axis n has shown BUSY since the arm
// ======================================================

// v3.4: M_Start_Inhibit (was M124) - stop latch or E-stop.
IF M_Start_Inhibit THEN
Ct_Start_Hold := FALSE;             // STOP request always cancels the hold
END_IF;

IF Ct_Start_Hold THEN
// v2.8: release PER AXIS. The old `U1\G31501 <> 0` released all six
// bits when the FIRST axis went BUSY, so any axis whose sampling
// cycle hadn't caught the level yet silently never started (partial-
// axis stalls, ~6% of blocks - see v2.8 changelog). Now each axis
// keeps its [Cd.184] held until ITS OWN [Md.141] BUSY bit confirms;
// an axis that has confirmed simply stops being overwritten TRUE, so
// section 15's every-scan FALSE gives it a clean falling edge on the
// next scan while the stragglers stay held.
// Final round: "has confirmed" is remembered per axis for the whole
// hold (M_CtSeenN), it is no longer the present BUSY bit.
IF U1\G31501.0 THEN M_CtSeen1 := TRUE; END_IF;   // axis 1
IF U1\G31501.1 THEN M_CtSeen2 := TRUE; END_IF;   // axis 2
IF U1\G31501.2 THEN M_CtSeen3 := TRUE; END_IF;   // axis 3
IF U1\G31501.3 THEN M_CtSeen4 := TRUE; END_IF;   // axis 4
IF U1\G31501.4 THEN M_CtSeen5 := TRUE; END_IF;   // axis 5
IF U1\G31501.5 THEN M_CtSeen6 := TRUE; END_IF;   // axis 6

IF M_CtSeen1 AND M_CtSeen2 AND M_CtSeen3 AND
M_CtSeen4 AND M_CtSeen5 AND M_CtSeen6 THEN
Ct_Start_Hold := FALSE;         // all six accepted - hold done
ELSIF Ct_Start_Hold_Cnt > 0 THEN
Ct_Start_Hold_Cnt := Ct_Start_Hold_Cnt - 1;
IF NOT M_CtSeen1 THEN U1\G30104.0 := TRUE; END_IF;   // axis 1
IF NOT M_CtSeen2 THEN U1\G30114.0 := TRUE; END_IF;   // axis 2
IF NOT M_CtSeen3 THEN U1\G30124.0 := TRUE; END_IF;   // axis 3
IF NOT M_CtSeen4 THEN U1\G30134.0 := TRUE; END_IF;   // axis 4
IF NOT M_CtSeen5 THEN U1\G30144.0 := TRUE; END_IF;   // axis 5
IF NOT M_CtSeen6 THEN U1\G30154.0 := TRUE; END_IF;   // axis 6
ELSE
Ct_Start_Hold := FALSE;         // bounded give-up - PC-side CT timeout/retry
// (gui/program_ui.py) still covers this case
// v3.4 set C (C4): deliberately NOT a stop. An axis with zero
// travel in this block may legitimately never show BUSY.
END_IF;
END_IF;


