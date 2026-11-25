// robot_mitsu_plcsim/src/modbus.hpp - Modbus request handling (no sockets).
//
// Device mapping (README): holding registers = D, coils = Y 0..15, discrete
// inputs = X 0..15. FC 01, 02, 03, 05, 06, 15, 16; everything else is
// answered with exception 1.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "plc.hpp"

namespace plcsim {

/// Execute one request PDU (function code + data) against the PLC and
/// return the response PDU (a normal response or fc|0x80 + exception code).
/// The caller holds the PLC lock: one call is atomic with respect to a scan.
std::vector<uint8_t> handlePdu(Plc& plc, const uint8_t* pdu, size_t len);

}  // namespace plcsim
