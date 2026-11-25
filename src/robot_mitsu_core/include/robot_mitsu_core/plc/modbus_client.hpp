// robot_mitsu_core/plc/modbus_client.hpp
//
// Minimal Modbus TCP client: FC01, FC02, FC03, FC05, FC06, FC16. No libmodbus,
// no Boost: plain POSIX sockets (ARCHITECTURE 2.3).
//
// THREADING: NOT thread-safe. Exactly one thread - the PlcDriver I/O thread -
// owns an instance and calls it. One request at a time, strictly
// request -> response (no pipelining).
//
// BEHAVIOUR (binding):
//   * TCP_NODELAY is set on the socket; SO_KEEPALIVE on.
//   * connect() is bounded by connect_timeout_ms (non-blocking connect +
//     poll); every transaction is bounded by response_timeout_ms measured
//     from the moment the request is fully written.
//   * No retries inside the client. A timeout, a short read, a wrong
//     transaction id / unit id / function code or a malformed length CLOSES
//     the socket (the stream cannot be resynchronised) and reports the error;
//     the driver decides about reconnecting.
//   * A Modbus exception response (function | 0x80) keeps the socket open and
//     is reported as ModbusErrc::Exception with the exception code.
//   * Transaction ids increment per request (16 bit, wraps).
//   * Limits are checked before sending: FC01/02 count 1..2000, FC03 count
//     1..125, FC16 count 1..123 -> ModbusErrc::BadArgument, nothing is sent.
//   * No function ever throws; no function sleeps except inside poll().
//
// Port of: the pymodbus ModbusTcpClient usage in gui/PLC.py
// (MODBUS_TIMEOUT_S = 0.3, MODBUS_RETRIES = 0).
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rmc::plc {

enum class ModbusErrc {
  Ok = 0,
  NotConnected,     ///< no open socket
  ConnectFailed,    ///< resolve / connect error or connect timeout
  Timeout,          ///< no complete response within response_timeout_ms (socket closed)
  ConnectionClosed, ///< peer closed / send or recv error (socket closed)
  ProtocolError,    ///< malformed or mismatching response (socket closed)
  Exception,        ///< Modbus exception response; see exception_code (socket stays open)
  BadArgument,      ///< count / address out of the protocol range (nothing sent)
};

struct ModbusError {
  ModbusErrc code{ModbusErrc::Ok};
  uint8_t exception_code{0};  ///< valid when code == Exception (1 illegal function, 2 illegal address, ...)
  std::string message;        ///< operator text incl. errno text where applicable

  bool ok() const { return code == ModbusErrc::Ok; }
  explicit operator bool() const { return ok(); }
};

struct ModbusConfig {
  std::string host{"192.168.3.250"};
  uint16_t port{502};
  uint8_t unit_id{1};
  int connect_timeout_ms{1000};
  int response_timeout_ms{300};
};

class ModbusClient {
 public:
  explicit ModbusClient(ModbusConfig config = {});
  ~ModbusClient();
  ModbusClient(const ModbusClient&) = delete;
  ModbusClient& operator=(const ModbusClient&) = delete;

  const ModbusConfig& config() const;
  /// Only while closed.
  void setConfig(const ModbusConfig& config);

  /// Open the TCP connection (closes an open one first).
  ModbusError connect();
  void close();
  bool isOpen() const;

  /// FC01 Read Coils -> out[i] = coil address+i.
  ModbusError readCoils(uint16_t address, uint16_t count, std::vector<bool>& out);
  /// FC02 Read Discrete Inputs.
  ModbusError readDiscreteInputs(uint16_t address, uint16_t count, std::vector<bool>& out);
  /// FC03 Read Holding Registers.
  ModbusError readHoldingRegisters(uint16_t address, uint16_t count, std::vector<uint16_t>& out);
  /// FC05 Write Single Coil.
  ModbusError writeSingleCoil(uint16_t address, bool on);
  /// FC06 Write Single Register.
  ModbusError writeSingleRegister(uint16_t address, uint16_t value);
  /// FC16 Write Multiple Registers.
  ModbusError writeMultipleRegisters(uint16_t address, const std::vector<uint16_t>& values);
  ModbusError writeMultipleRegisters(uint16_t address, const uint16_t* values, uint16_t count);

  /// Round-trip time of the last completed transaction in microseconds
  /// (0 before the first one), and the number of transactions so far.
  uint32_t lastRoundTripUs() const;
  uint64_t transactionCount() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// ---- frame codec (pure functions; used by ModbusClient and by unit tests) ----
namespace mbap {
/// Build a complete request ADU (MBAP header + PDU).
std::vector<uint8_t> buildReadRequest(uint16_t transaction_id, uint8_t unit_id, uint8_t function,
                                      uint16_t address, uint16_t count);
std::vector<uint8_t> buildWriteSingleCoil(uint16_t transaction_id, uint8_t unit_id, uint16_t address, bool on);
std::vector<uint8_t> buildWriteSingleRegister(uint16_t transaction_id, uint8_t unit_id, uint16_t address,
                                              uint16_t value);
std::vector<uint8_t> buildWriteMultipleRegisters(uint16_t transaction_id, uint8_t unit_id, uint16_t address,
                                                 const uint16_t* values, uint16_t count);
/// Length of the rest of the ADU announced by a 7-byte MBAP header, or -1
/// when the header is invalid (protocol id != 0, length outside 2..254).
int remainingLength(const uint8_t* header7);
/// Validate a complete response ADU against the request (transaction id,
/// unit id, function) and extract the PDU data bytes after the function
/// code into `data`.
ModbusError parseResponse(const std::vector<uint8_t>& adu, uint16_t transaction_id, uint8_t unit_id,
                          uint8_t function, std::vector<uint8_t>& data);
}  // namespace mbap

}  // namespace rmc::plc
