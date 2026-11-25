// robot_mitsu_core/src/plc/modbus_client.cpp
//
// Minimal Modbus TCP client (FC01, FC02, FC03, FC05, FC06, FC16) on plain
// POSIX sockets. See plc/modbus_client.hpp for the binding behaviour:
// strictly request -> response, no retries, every wait bounded, a transport
// or framing error closes the socket, a Modbus exception keeps it open.
#include "robot_mitsu_core/plc/modbus_client.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <utility>

namespace rmc::plc {

namespace {

using Clock = std::chrono::steady_clock;

constexpr uint8_t kFcReadCoils = 0x01;
constexpr uint8_t kFcReadDiscreteInputs = 0x02;
constexpr uint8_t kFcReadHoldingRegisters = 0x03;
constexpr uint8_t kFcWriteSingleCoil = 0x05;
constexpr uint8_t kFcWriteSingleRegister = 0x06;
constexpr uint8_t kFcWriteMultipleRegisters = 0x10;

constexpr int kMbapHeaderSize = 7;

ModbusError makeError(ModbusErrc code, std::string message, uint8_t exception_code = 0) {
  ModbusError e;
  e.code = code;
  e.exception_code = exception_code;
  e.message = std::move(message);
  return e;
}

std::string errnoText(const char* what, int err) {
  char buf[160];
  char ebuf[96];
  // GNU strerror_r returns the message pointer (it may or may not use ebuf).
  const char* text = strerror_r(err, ebuf, sizeof(ebuf));
  std::snprintf(buf, sizeof(buf), "%s: %s (errno %d)", what, text, err);
  return buf;
}

const char* functionName(uint8_t function) {
  switch (function) {
    case kFcReadCoils: return "FC01 read coils";
    case kFcReadDiscreteInputs: return "FC02 read discrete inputs";
    case kFcReadHoldingRegisters: return "FC03 read holding registers";
    case kFcWriteSingleCoil: return "FC05 write single coil";
    case kFcWriteSingleRegister: return "FC06 write single register";
    case kFcWriteMultipleRegisters: return "FC16 write multiple registers";
    default: return "unknown function";
  }
}

const char* exceptionName(uint8_t code) {
  switch (code) {
    case 1: return "illegal function";
    case 2: return "illegal data address";
    case 3: return "illegal data value";
    case 4: return "server device failure";
    case 5: return "acknowledge";
    case 6: return "server device busy";
    case 8: return "memory parity error";
    case 10: return "gateway path unavailable";
    case 11: return "gateway target device failed to respond";
    default: return "unknown exception";
  }
}

void putU16(std::vector<uint8_t>& out, uint16_t v) {
  out.push_back(static_cast<uint8_t>(v >> 8));
  out.push_back(static_cast<uint8_t>(v & 0xFF));
}

uint16_t getU16(const uint8_t* p) { return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]); }

/// MBAP header + function code; the caller appends the rest of the PDU and
/// then fixes the length field with finishAdu().
std::vector<uint8_t> beginAdu(uint16_t transaction_id, uint8_t unit_id, uint8_t function, size_t reserve) {
  std::vector<uint8_t> adu;
  adu.reserve(kMbapHeaderSize + 1 + reserve);
  putU16(adu, transaction_id);
  putU16(adu, 0);  // protocol id
  putU16(adu, 0);  // length, fixed below
  adu.push_back(unit_id);
  adu.push_back(function);
  return adu;
}

void finishAdu(std::vector<uint8_t>& adu) {
  const uint16_t length = static_cast<uint16_t>(adu.size() - 6);  // unit id + PDU
  adu[4] = static_cast<uint8_t>(length >> 8);
  adu[5] = static_cast<uint8_t>(length & 0xFF);
}

int msLeft(Clock::time_point deadline) {
  const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
  if (left <= 0) return 0;
  return left > 60000 ? 60000 : static_cast<int>(left) + 1;  // +1: poll() rounds down
}

}  // namespace

// ============================== frame codec ==================================
namespace mbap {

std::vector<uint8_t> buildReadRequest(uint16_t transaction_id, uint8_t unit_id, uint8_t function,
                                      uint16_t address, uint16_t count) {
  std::vector<uint8_t> adu = beginAdu(transaction_id, unit_id, function, 4);
  putU16(adu, address);
  putU16(adu, count);
  finishAdu(adu);
  return adu;
}

std::vector<uint8_t> buildWriteSingleCoil(uint16_t transaction_id, uint8_t unit_id, uint16_t address, bool on) {
  std::vector<uint8_t> adu = beginAdu(transaction_id, unit_id, kFcWriteSingleCoil, 4);
  putU16(adu, address);
  putU16(adu, on ? 0xFF00 : 0x0000);
  finishAdu(adu);
  return adu;
}

std::vector<uint8_t> buildWriteSingleRegister(uint16_t transaction_id, uint8_t unit_id, uint16_t address,
                                              uint16_t value) {
  std::vector<uint8_t> adu = beginAdu(transaction_id, unit_id, kFcWriteSingleRegister, 4);
  putU16(adu, address);
  putU16(adu, value);
  finishAdu(adu);
  return adu;
}

std::vector<uint8_t> buildWriteMultipleRegisters(uint16_t transaction_id, uint8_t unit_id, uint16_t address,
                                                 const uint16_t* values, uint16_t count) {
  std::vector<uint8_t> adu = beginAdu(transaction_id, unit_id, kFcWriteMultipleRegisters, 5u + 2u * count);
  putU16(adu, address);
  putU16(adu, count);
  adu.push_back(static_cast<uint8_t>(2u * count));
  for (uint16_t i = 0; i < count; ++i) putU16(adu, values != nullptr ? values[i] : 0);
  finishAdu(adu);
  return adu;
}

int remainingLength(const uint8_t* header7) {
  if (header7 == nullptr) return -1;
  if (getU16(header7 + 2) != 0) return -1;  // protocol id
  const int length = getU16(header7 + 4);   // unit id + PDU
  if (length < 2 || length > 254) return -1;
  return length - 1;  // the unit id is the 7th header byte
}

ModbusError parseResponse(const std::vector<uint8_t>& adu, uint16_t transaction_id, uint8_t unit_id,
                          uint8_t function, std::vector<uint8_t>& data) {
  data.clear();
  char buf[160];
  if (adu.size() < static_cast<size_t>(kMbapHeaderSize) + 1) {
    std::snprintf(buf, sizeof(buf), "Modbus response too short (%zu bytes)", adu.size());
    return makeError(ModbusErrc::ProtocolError, buf);
  }
  const int rest = remainingLength(adu.data());
  if (rest < 0) return makeError(ModbusErrc::ProtocolError, "Modbus response with an invalid MBAP header");
  if (adu.size() != static_cast<size_t>(kMbapHeaderSize + rest)) {
    std::snprintf(buf, sizeof(buf), "Modbus response length mismatch (header says %d bytes, got %zu)",
                  kMbapHeaderSize + rest, adu.size());
    return makeError(ModbusErrc::ProtocolError, buf);
  }
  const uint16_t tid = getU16(adu.data());
  if (tid != transaction_id) {
    std::snprintf(buf, sizeof(buf), "Modbus response with transaction id %u, expected %u",
                  static_cast<unsigned>(tid), static_cast<unsigned>(transaction_id));
    return makeError(ModbusErrc::ProtocolError, buf);
  }
  if (adu[6] != unit_id) {
    std::snprintf(buf, sizeof(buf), "Modbus response from unit %u, expected %u", static_cast<unsigned>(adu[6]),
                  static_cast<unsigned>(unit_id));
    return makeError(ModbusErrc::ProtocolError, buf);
  }
  const uint8_t fc = adu[7];
  if (fc == static_cast<uint8_t>(function | 0x80u)) {
    if (rest != 2) return makeError(ModbusErrc::ProtocolError, "malformed Modbus exception response");
    const uint8_t code = adu[8];
    std::snprintf(buf, sizeof(buf), "Modbus exception %u (%s) to %s", static_cast<unsigned>(code),
                  exceptionName(code), functionName(function));
    return makeError(ModbusErrc::Exception, buf, code);
  }
  if (fc != function) {
    std::snprintf(buf, sizeof(buf), "Modbus response with function 0x%02X, expected 0x%02X",
                  static_cast<unsigned>(fc), static_cast<unsigned>(function));
    return makeError(ModbusErrc::ProtocolError, buf);
  }
  data.assign(adu.begin() + kMbapHeaderSize + 1, adu.end());
  return {};
}

}  // namespace mbap

// ================================ client =====================================
struct ModbusClient::Impl {
  ModbusConfig config;
  int fd{-1};
  uint16_t next_tid{0};
  uint32_t last_rtt_us{0};
  uint64_t transactions{0};

  void closeSocket() {
    if (fd >= 0) {
      ::close(fd);
      fd = -1;
    }
  }

  ModbusError fail(ModbusErrc code, std::string message) {
    closeSocket();
    return makeError(code, std::move(message));
  }

  /// Write the whole buffer, bounded by `deadline`.
  ModbusError sendAll(const std::vector<uint8_t>& out, Clock::time_point deadline) {
    size_t sent = 0;
    while (sent < out.size()) {
      const ssize_t n = ::send(fd, out.data() + sent, out.size() - sent, MSG_NOSIGNAL);
      if (n > 0) {
        sent += static_cast<size_t>(n);
        continue;
      }
      if (n < 0 && errno == EINTR) continue;
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        const int wait_ms = msLeft(deadline);
        if (wait_ms <= 0) return fail(ModbusErrc::Timeout, "Modbus request could not be sent in time");
        struct pollfd pfd {};
        pfd.fd = fd;
        pfd.events = POLLOUT;
        const int r = ::poll(&pfd, 1, wait_ms);
        if (r < 0 && errno != EINTR) return fail(ModbusErrc::ConnectionClosed, errnoText("poll", errno));
        continue;
      }
      return fail(ModbusErrc::ConnectionClosed, errnoText("Modbus send failed", n < 0 ? errno : EPIPE));
    }
    return {};
  }

  /// Read exactly `count` bytes, bounded by `deadline`.
  ModbusError recvAll(uint8_t* into, size_t count, Clock::time_point deadline) {
    size_t got = 0;
    while (got < count) {
      const ssize_t n = ::recv(fd, into + got, count - got, 0);
      if (n > 0) {
        got += static_cast<size_t>(n);
        continue;
      }
      if (n == 0) return fail(ModbusErrc::ConnectionClosed, "Modbus connection closed by the PLC");
      if (errno == EINTR) continue;
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        const int wait_ms = msLeft(deadline);
        if (wait_ms <= 0) {
          char buf[96];
          std::snprintf(buf, sizeof(buf), "no Modbus response within %d ms", config.response_timeout_ms);
          return fail(ModbusErrc::Timeout, buf);
        }
        struct pollfd pfd {};
        pfd.fd = fd;
        pfd.events = POLLIN;
        const int r = ::poll(&pfd, 1, wait_ms);
        if (r < 0 && errno != EINTR) return fail(ModbusErrc::ConnectionClosed, errnoText("poll", errno));
        continue;
      }
      return fail(ModbusErrc::ConnectionClosed, errnoText("Modbus receive failed", errno));
    }
    return {};
  }

  /// One request -> response exchange. `data` = PDU bytes after the function
  /// code of a normal response.
  ModbusError transact(const std::vector<uint8_t>& request, uint16_t tid, uint8_t function,
                       std::vector<uint8_t>& data) {
    data.clear();
    if (fd < 0) return makeError(ModbusErrc::NotConnected, "Modbus: not connected");
    const int timeout_ms = config.response_timeout_ms > 0 ? config.response_timeout_ms : 1;
    const auto t0 = Clock::now();
    // The send gets the same budget as the response; a healthy socket takes
    // the whole (<= 260 byte) request at once.
    ModbusError e = sendAll(request, t0 + std::chrono::milliseconds(timeout_ms));
    if (!e) return e;
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);  // from "fully written"

    std::vector<uint8_t> adu(kMbapHeaderSize);
    e = recvAll(adu.data(), kMbapHeaderSize, deadline);
    if (!e) return e;
    const int rest = mbap::remainingLength(adu.data());
    if (rest < 1) return fail(ModbusErrc::ProtocolError, "Modbus response with an invalid MBAP header");
    adu.resize(static_cast<size_t>(kMbapHeaderSize + rest));
    e = recvAll(adu.data() + kMbapHeaderSize, static_cast<size_t>(rest), deadline);
    if (!e) return e;

    e = mbap::parseResponse(adu, tid, config.unit_id, function, data);
    if (e.code == ModbusErrc::ProtocolError) {
      closeSocket();  // the stream cannot be resynchronised
      return e;
    }
    last_rtt_us = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - t0).count());
    ++transactions;
    return e;  // Ok or Exception (socket stays open)
  }

  ModbusError readBits(uint8_t function, uint16_t address, uint16_t count, std::vector<bool>& out) {
    out.clear();
    if (count < 1 || count > 2000 || static_cast<uint32_t>(address) + count > 0x10000u)
      return makeError(ModbusErrc::BadArgument, "Modbus bit read: count must be 1..2000 inside the address range");
    if (fd < 0) return makeError(ModbusErrc::NotConnected, "Modbus: not connected");
    const uint16_t tid = next_tid++;
    std::vector<uint8_t> data;
    ModbusError e = transact(mbap::buildReadRequest(tid, config.unit_id, function, address, count), tid, function,
                             data);
    if (!e) return e;
    const size_t bytes = (static_cast<size_t>(count) + 7) / 8;
    if (data.size() != bytes + 1 || data[0] != bytes)
      return fail(ModbusErrc::ProtocolError, "Modbus bit read: response with a wrong byte count");
    out.resize(count);
    for (uint16_t i = 0; i < count; ++i) out[i] = ((data[1 + i / 8] >> (i % 8)) & 1u) != 0;
    return {};
  }

  ModbusError writeEcho(const std::vector<uint8_t>& request, uint16_t tid, uint8_t function, const char* what) {
    std::vector<uint8_t> data;
    ModbusError e = transact(request, tid, function, data);
    if (!e) return e;
    // FC05 / FC06 echo address + value, FC16 echoes address + count: in every
    // case the 4 bytes that follow the function code of the request.
    if (data.size() != 4 || std::memcmp(data.data(), request.data() + kMbapHeaderSize + 1, 4) != 0)
      return fail(ModbusErrc::ProtocolError, std::string("Modbus ") + what + ": response does not echo the request");
    return {};
  }
};

ModbusClient::ModbusClient(ModbusConfig config) : impl_(new Impl) { impl_->config = std::move(config); }

ModbusClient::~ModbusClient() { impl_->closeSocket(); }

const ModbusConfig& ModbusClient::config() const { return impl_->config; }

void ModbusClient::setConfig(const ModbusConfig& config) {
  if (impl_->fd >= 0) return;  // only while closed
  impl_->config = config;
}

ModbusError ModbusClient::connect() {
  impl_->closeSocket();
  const ModbusConfig& cfg = impl_->config;

  struct addrinfo hints {};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_flags = AI_NUMERICSERV;
  struct addrinfo* list = nullptr;
  char service[16];
  std::snprintf(service, sizeof(service), "%u", static_cast<unsigned>(cfg.port));
  // A numeric address never blocks; a host name may (the PLC is configured
  // by IP address).
  const int gai = ::getaddrinfo(cfg.host.c_str(), service, &hints, &list);
  if (gai != 0 || list == nullptr) {
    return makeError(ModbusErrc::ConnectFailed,
                     "cannot resolve PLC address '" + cfg.host + "': " + (gai != 0 ? gai_strerror(gai) : "no address"));
  }

  const int timeout_ms = cfg.connect_timeout_ms > 0 ? cfg.connect_timeout_ms : 1;
  const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
  std::string last_error = "no usable address";
  int fd = -1;
  for (struct addrinfo* ai = list; ai != nullptr; ai = ai->ai_next) {
    fd = ::socket(ai->ai_family, ai->ai_socktype | SOCK_NONBLOCK | SOCK_CLOEXEC, ai->ai_protocol);
    if (fd < 0) {
      last_error = errnoText("socket", errno);
      continue;
    }
    int rc = ::connect(fd, ai->ai_addr, ai->ai_addrlen);
    if (rc < 0 && errno == EINTR) errno = EINPROGRESS;  // the connect continues asynchronously
    if (rc < 0 && errno != EINPROGRESS) {
      last_error = errnoText("connect", errno);
      ::close(fd);
      fd = -1;
      continue;
    }
    if (rc < 0) {
      bool connected = false;
      for (;;) {
        const int wait_ms = msLeft(deadline);
        if (wait_ms <= 0) {
          char buf[96];
          std::snprintf(buf, sizeof(buf), "connect timed out after %d ms", timeout_ms);
          last_error = buf;
          break;
        }
        struct pollfd pfd {};
        pfd.fd = fd;
        pfd.events = POLLOUT;
        const int r = ::poll(&pfd, 1, wait_ms);
        if (r < 0 && errno == EINTR) continue;
        if (r < 0) {
          last_error = errnoText("poll", errno);
          break;
        }
        if (r == 0) continue;  // deadline is checked at the top
        int so_error = 0;
        socklen_t len = sizeof(so_error);
        if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_error, &len) < 0) so_error = errno;
        if (so_error != 0) {
          last_error = errnoText("connect", so_error);
          break;
        }
        connected = true;
        break;
      }
      if (!connected) {
        ::close(fd);
        fd = -1;
        if (msLeft(deadline) <= 0) break;  // the budget is used up - do not try further addresses
        continue;
      }
    }
    break;  // connected
  }
  ::freeaddrinfo(list);
  if (fd < 0) {
    char where[96];
    std::snprintf(where, sizeof(where), ":%u: ", static_cast<unsigned>(cfg.port));
    return makeError(ModbusErrc::ConnectFailed, "cannot connect to the PLC at " + cfg.host + where + last_error);
  }

  const int one = 1;
  if (::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one)) < 0) {
    const std::string why = errnoText("setsockopt(TCP_NODELAY)", errno);
    ::close(fd);
    return makeError(ModbusErrc::ConnectFailed, why);
  }
  // Keep-alive is a courtesy (the heartbeat / status cycle notice a dead
  // peer much earlier); a failure to set it is not a reason to refuse.
  (void)::setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));

  impl_->fd = fd;
  return {};
}

void ModbusClient::close() { impl_->closeSocket(); }

bool ModbusClient::isOpen() const { return impl_->fd >= 0; }

ModbusError ModbusClient::readCoils(uint16_t address, uint16_t count, std::vector<bool>& out) {
  return impl_->readBits(kFcReadCoils, address, count, out);
}

ModbusError ModbusClient::readDiscreteInputs(uint16_t address, uint16_t count, std::vector<bool>& out) {
  return impl_->readBits(kFcReadDiscreteInputs, address, count, out);
}

ModbusError ModbusClient::readHoldingRegisters(uint16_t address, uint16_t count, std::vector<uint16_t>& out) {
  out.clear();
  if (count < 1 || count > 125 || static_cast<uint32_t>(address) + count > 0x10000u)
    return makeError(ModbusErrc::BadArgument, "Modbus register read: count must be 1..125 inside the address range");
  if (impl_->fd < 0) return makeError(ModbusErrc::NotConnected, "Modbus: not connected");
  const uint16_t tid = impl_->next_tid++;
  std::vector<uint8_t> data;
  ModbusError e = impl_->transact(
      mbap::buildReadRequest(tid, impl_->config.unit_id, kFcReadHoldingRegisters, address, count), tid,
      kFcReadHoldingRegisters, data);
  if (!e) return e;
  if (data.size() != 1u + 2u * count || data[0] != 2u * count)
    return impl_->fail(ModbusErrc::ProtocolError, "Modbus register read: response with a wrong byte count");
  out.resize(count);
  for (uint16_t i = 0; i < count; ++i) out[i] = getU16(data.data() + 1 + 2 * i);
  return {};
}

ModbusError ModbusClient::writeSingleCoil(uint16_t address, bool on) {
  if (impl_->fd < 0) return makeError(ModbusErrc::NotConnected, "Modbus: not connected");
  const uint16_t tid = impl_->next_tid++;
  return impl_->writeEcho(mbap::buildWriteSingleCoil(tid, impl_->config.unit_id, address, on), tid,
                          kFcWriteSingleCoil, "coil write");
}

ModbusError ModbusClient::writeSingleRegister(uint16_t address, uint16_t value) {
  if (impl_->fd < 0) return makeError(ModbusErrc::NotConnected, "Modbus: not connected");
  const uint16_t tid = impl_->next_tid++;
  return impl_->writeEcho(mbap::buildWriteSingleRegister(tid, impl_->config.unit_id, address, value), tid,
                          kFcWriteSingleRegister, "register write");
}

ModbusError ModbusClient::writeMultipleRegisters(uint16_t address, const std::vector<uint16_t>& values) {
  if (values.size() > 123) return makeError(ModbusErrc::BadArgument, "Modbus register write: count must be 1..123");
  return writeMultipleRegisters(address, values.data(), static_cast<uint16_t>(values.size()));
}

ModbusError ModbusClient::writeMultipleRegisters(uint16_t address, const uint16_t* values, uint16_t count) {
  if (values == nullptr || count < 1 || count > 123 || static_cast<uint32_t>(address) + count > 0x10000u)
    return makeError(ModbusErrc::BadArgument, "Modbus register write: count must be 1..123 inside the address range");
  if (impl_->fd < 0) return makeError(ModbusErrc::NotConnected, "Modbus: not connected");
  const uint16_t tid = impl_->next_tid++;
  return impl_->writeEcho(mbap::buildWriteMultipleRegisters(tid, impl_->config.unit_id, address, values, count),
                          tid, kFcWriteMultipleRegisters, "register write");
}

uint32_t ModbusClient::lastRoundTripUs() const { return impl_->last_rtt_us; }

uint64_t ModbusClient::transactionCount() const { return impl_->transactions; }

}  // namespace rmc::plc
