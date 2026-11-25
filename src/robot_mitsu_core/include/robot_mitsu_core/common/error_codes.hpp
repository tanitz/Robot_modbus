// robot_mitsu_core/common/error_codes.hpp
//
// The stable error-code strings (Status::code, and error.code of the network
// API - docs/API.md section "Error codes" lists the same table). HEADER-ONLY,
// complete. Add a code here AND in docs/API.md, never invent one locally.
#pragma once

namespace rmc::err {

// ---- generic --------------------------------------------------------------
inline constexpr const char* kNotImplemented = "not_implemented";  ///< skeleton stub
inline constexpr const char* kInternal = "internal";               ///< bug / unexpected exception
inline constexpr const char* kBadArgs = "bad_args";                ///< missing / wrong type / out of range
inline constexpr const char* kUnknownCommand = "unknown_command";
inline constexpr const char* kTimeout = "timeout";                 ///< also: a motion-starting command waited too long before dispatch
inline constexpr const char* kAborted = "aborted";                 ///< stopped by STOP / abort flag
inline constexpr const char* kBusy = "busy";                       ///< another job / session is active
/// Issued by server/ only (it includes no common/ header and spells the
/// string itself): frame is not a valid command object / HTTP body invalid.
inline constexpr const char* kBadRequest = "bad_request";

// ---- access (issued by app/ and server/) -----------------------------------
inline constexpr const char* kUnauthenticated = "unauthenticated";
inline constexpr const char* kForbidden = "forbidden";             ///< role too low
inline constexpr const char* kNoControl = "no_control";            ///< control token required
inline constexpr const char* kControlHeld = "control_held";        ///< someone else holds the token
inline constexpr const char* kRateLimited = "rate_limited";
inline constexpr const char* kLastEngineer = "last_engineer";      ///< would leave no enabled engineer account

// ---- core state -------------------------------------------------------------
inline constexpr const char* kBadState = "bad_state";              ///< command not allowed in this core state
inline constexpr const char* kNotConnected = "not_connected";      ///< no PLC link
inline constexpr const char* kMonitorOnly = "monitor_only";        ///< ladder without D212.E
inline constexpr const char* kFault = "fault";                     ///< core is in FAULT, Reset first
inline constexpr const char* kSimOnly = "sim_only";

// ---- PLC --------------------------------------------------------------------
inline constexpr const char* kPlcLost = "plc_lost";                ///< link lost / no status
inline constexpr const char* kPlcIo = "plc_io";                    ///< a Modbus transaction failed
inline constexpr const char* kPlcTimeout = "plc_timeout";          ///< no ack / handshake timeout
inline constexpr const char* kPlcRejected = "plc_rejected";        ///< Last_Reject != 0 / Ct_Start_OK == 0
inline constexpr const char* kEstop = "estop";
inline constexpr const char* kAlarm = "alarm";
inline constexpr const char* kWatchdog = "watchdog";               ///< D212.C heartbeat trip
inline constexpr const char* kStopping = "stopping";               ///< D212.B stop latch active
inline constexpr const char* kPauseLatched = "pause_latched";      ///< D212.8 set, start refused
inline constexpr const char* kTargetLimit = "target_limit";        ///< target outside JOINT_LIMITS / not finite

// ---- motion / planning ------------------------------------------------------
inline constexpr const char* kNoPose = "no_pose";                  ///< no joint state / TF yet
inline constexpr const char* kPlanFailed = "plan_failed";          ///< MoveIt: no / partial path, IK failed
inline constexpr const char* kPlannerUnavailable = "planner_unavailable";
inline constexpr const char* kMotionTimeout = "motion_timeout";    ///< target not reached in time
inline constexpr const char* kMotionFailed = "motion_failed";      ///< CT start refused / block stopped
inline constexpr const char* kJogDeadman = "jog_deadman";          ///< keepalive lost

// ---- data -------------------------------------------------------------------
inline constexpr const char* kNotFound = "not_found";
inline constexpr const char* kExists = "exists";                   ///< name taken, overwrite not set
inline constexpr const char* kBadName = "bad_name";                ///< program / point name not allowed
inline constexpr const char* kInvalidFile = "invalid_file";        ///< file content refused by a validator
inline constexpr const char* kIo = "io_error";                     ///< file system error
inline constexpr const char* kStaleRev = "stale_rev";              ///< program edit with an old revision
inline constexpr const char* kUnsavedChanges = "unsaved_changes";  ///< open / new would discard edits (pass discard)
inline constexpr const char* kProgramError = "program_error";      ///< run-time program error (label, CALL...)
inline constexpr const char* kCalibration = "calibration";         ///< pivot calibration refused (degenerate)

}  // namespace rmc::err
