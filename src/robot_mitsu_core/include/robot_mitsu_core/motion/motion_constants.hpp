// robot_mitsu_core/motion/motion_constants.hpp
//
// Tunables of jog / motion / sequencer timing, with the reference values.
// HEADER-ONLY, complete. Sources: gui/Jog_controll.py (CARTJOG_*, JOG_*),
// gui/program_ui.py (PROG_*), gui/gui_main.py (CART_JUMP_ABS_RAD,
// CT_PLAN_START_TOL_DEG), gui/points.py (DieCalibDialog).
#pragma once

#include "robot_mitsu_core/common/units.hpp"

namespace rmc::motion {

// ---- Cartesian jog (Jog_controll.py) ----------------------------------------
inline constexpr double kCartStepM = 0.010;                    ///< CARTJOG_STEP_M waypoint spacing
inline constexpr double kCartStepRad = 2.0 * kDegToRad;        ///< CARTJOG_STEP_RAD rotation waypoint spacing (upper bound)
inline constexpr double kCartMaxDistM = 0.60;                  ///< CARTJOG_MAX_DIST_M line length of one hold segment
inline constexpr double kCartMaxRotRad = 90.0 * kDegToRad;     ///< CARTJOG_MAX_ROT_RAD
inline constexpr int kCartHoldMs = 280;                        ///< CARTJOG_HOLD_MS tap / hold threshold (UI side)
inline constexpr double kCartMaxLinMms = 250.0;                ///< CARTJOG_MAX_LIN_MMS (ISO 10218-1 reduced speed)
inline constexpr double kCartMaxRotDps = 15.0;                 ///< CARTJOG_MAX_ROT_DPS paired reorient speed
inline constexpr double kCartMinRotDps = 0.05;
inline constexpr int kCartExtendDelayMs = 120;                 ///< auto-extend: delay before the fresh line
inline constexpr int kCartJogPrefill = 6;                      ///< ct_jog_stream default prefill
/// Allowed tap steps (UI offers exactly these): mm and deg.
inline constexpr double kCartStepsMm[] = {0.1, 1.0, 10.0, 50.0};
inline constexpr double kCartStepsDeg[] = {0.1, 1.0, 5.0};
/// Largest step a tap may ask for (API `jog.cart.start` mode "step";
/// hello.limits.cart_step_max_mm / _deg). A tap has no deadman
/// (OPEN_ISSUES B4), so it is capped at the largest step the UI offers -
/// NOT at the 600 mm / 90 deg of a hold line.
inline constexpr double kCartStepMaxM = 0.050;
inline constexpr double kCartStepMaxRad = 5.0 * kDegToRad;

// ---- jog deadman (ARCHITECTURE 5) ----------------------------------------------
inline constexpr int kJogKeepalivePeriodMs = 100;  ///< UI sends jog.keepalive this often
inline constexpr int kJogKeepaliveTimeoutMs = 300; ///< core stops the jog when older than this

// ---- planning guards (gui_main.py) ---------------------------------------------
inline constexpr double kCartJumpAbsRad = 15.0 * kDegToRad;  ///< CART_JUMP_ABS_RAD wrist-flip guard
/// CT_PLAN_START_TOL_DEG: a path whose first point is further than this from
/// the PLC actuals on any joint is refused by runCtPath (the block would
/// open with a jump).
inline constexpr double kPlanStartTolDeg = 0.5;
inline constexpr double kFullPathFraction = 0.999;           ///< programmed MOVEL / BEND must reach this
/// ADDED in the integration round (additive): a MOVEL whose target lies this
/// close to the tool pose (FK of the PLC actuals, at rest) is done without
/// moving. move_group answers such a line with ONE point, which the retry
/// ladder took for "workspace edge/obstacle - path too short" and retried for
/// 30 s (a program whose MOVEL targets the pose it already stands on).
inline constexpr double kMoveLAlreadyThereM = 0.0005;
inline constexpr double kMoveLAlreadyThereRad = 0.1 * kDegToRad;
/// verifiedTipPose(): the TF tool pose must agree with FK of the PLC actual
/// joints this closely (TF comes over a ROS topic - ARCHITECTURE 2.4: nothing
/// a third party publishes may steer a motion). TF runs 20-40 ms behind the
/// joints, so a disagreement is re-checked for kPoseAgreeWaitMs before it
/// counts.
inline constexpr double kPoseAgreeM = 0.002;
inline constexpr double kPoseAgreeRad = 0.2 * kDegToRad;
inline constexpr int kPoseAgreeWaitMs = 300;

// ---- program motion (program_ui.py) ----------------------------------------------
inline constexpr double kMoveJTolDeg = 0.3;        ///< PROG_MOVEJ_TOL_DEG
inline constexpr double kMoveJAckS = 2.0;          ///< PROG_MOVEJ_ACK_S
inline constexpr double kMoveJTimeoutS = 120.0;    ///< PROG_MOVEJ_TIMEOUT_S
inline constexpr int kMoveLRetries = 2;            ///< PROG_MOVEL_RETRIES (CT timeouts)
inline constexpr int kMoveLPrefill = 12;           ///< PROG_MOVEL_PREFILL
inline constexpr double kSettleTolDeg = 0.05;      ///< PROG_SETTLE_TOL_DEG
inline constexpr double kSettleTimeoutS = 4.0;     ///< PROG_SETTLE_TIMEOUT_S
inline constexpr double kSettlePollS = 0.1;        ///< PROG_TICK_MS: two readings this far apart
/// START ONLY FROM REST (motion_jobs.hpp COMMON RULES): before a point_move
/// or a CT arm the actuals must not have changed by more than kSettleTolDeg
/// over this long.
inline constexpr int kPreStartSteadyMs = 40;
/// ADDED by the motion review (additive) - see RestDetector in motion_jobs.hpp.
/// kSettleTolDeg over kPreStartSteadyMs is 1.25 deg/s: an axis that finishes a
/// move at 1..3 % speed (0.33..1 deg/s at the default servo max) would count
/// as "at rest" while it is still BUSY, and the next start would be lost on
/// it (OPEN_ISSUES P2.1 / P2.4). So two readings kPreStartSteadyMs apart
/// prove rest only when they differ by less than kRestQuietDeg; a larger
/// difference (still below kSettleTolDeg) is watched against the SAME first
/// reading for kRestSlowWindowMs - an axis at 1 % of the servo max travels
/// 0.067 deg in that time and is seen moving. To tune on the machine (C8).
inline constexpr double kRestQuietDeg = 0.005;
inline constexpr int kRestSlowWindowMs = 200;
inline constexpr int kPlanRetries = 4;             ///< PROG_PLAN_RETRIES
inline constexpr double kPlanBackoffS = 2.0;       ///< PROG_PLAN_BACKOFF_S, doubles per attempt (2, 4, 8, 16)
inline constexpr double kPlanStepShrink = 0.75;    ///< max_step = kCartStepM * 0.75^plan_retry
inline constexpr double kStopWaitS = 5.0;          ///< PROG_STOP_WAIT_S
inline constexpr double kGotoRejectCheckS = 0.2;   ///< GOTO_REJECT_CHECK_MS
/// A classic move whose Cmd_Ack came with the pause latch set
/// (AckResult::flags_at_ack.pause_latched) may have been DROPPED by the
/// ladder. After the pause was resumed: no axis moved for this long and the
/// target is not reached -> the move was dropped (moveJoints).
inline constexpr double kMoveJDropCheckS = 2.0;

// ---- pause / resume (program_ui.py, v3.4 protocol) ----------------------------------
inline constexpr double kPauseLatchS = 1.0;        ///< PROG_PAUSE_LATCH_S
inline constexpr double kPauseNoStatusS = 3.0;     ///< PROG_PAUSE_NOSTATUS_S
inline constexpr double kResumeReadyS = 5.0;       ///< PROG_RESUME_READY_S
inline constexpr double kPausePollS = 0.02;        ///< poll period while paused (reference: 100 ms tick)
inline constexpr double kPauseRepeatS = 0.1;       ///< pause request repeated this often until latched

// ---- MoveIt service timeouts -----------------------------------------------------------
inline constexpr int kServiceWaitMs = 1000;        ///< wait_for_service
inline constexpr int kCartesianTimeoutMs = 10000;
inline constexpr int kIkTimeoutMs = 2000;          ///< call timeout; the IK request itself asks for 0.2 s
inline constexpr int kFkTimeoutMs = 1000;

// ---- die-centre calibration (points.py DieCalibDialog) -----------------------------------
inline constexpr int kCalibMinSamples = 3;
inline constexpr double kCalibWarnAngleDeg = 15.0;  ///< below this spread: refuse to save
inline constexpr double kCalibWarnRmsM = 0.0015;    ///< above this scatter: needs confirmation

}  // namespace rmc::motion
