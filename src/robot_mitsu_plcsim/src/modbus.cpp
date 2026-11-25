// robot_mitsu_plcsim/src/modbus.cpp - Modbus request handling.
#include "modbus.hpp"

#include <array>

namespace plcsim {

namespace {

std::vector<uint8_t> exception(uint8_t fc, uint8_t code) {
  return {static_cast<uint8_t>(fc | 0x80u), code};
}

int be16(const uint8_t* p) { return (static_cast<int>(p[0]) << 8) | static_cast<int>(p[1]); }

}  // namespace

std::vector<uint8_t> handlePdu(Plc& plc, const uint8_t* pdu, size_t len) {
  if (len < 1) return exception(0, 1);
  const uint8_t fc = pdu[0];

  switch (fc) {
    case 0x01:    // read coils (Y)
    case 0x02: {  // read discrete inputs (X)
      if (len != 5) return exception(fc, 3);
      const int addr = be16(pdu + 1);
      const int qty = be16(pdu + 3);
      if (qty < 1 || qty > 2000) return exception(fc, 3);
      if (addr + qty > 16) return exception(fc, 2);
      std::array<bool, 16> bits{};
      const int rc = (fc == 0x01) ? plc.readCoils(addr, qty, bits.data()) : plc.readInputs(addr, qty, bits.data());
      if (rc != 0) return exception(fc, static_cast<uint8_t>(rc));
      const int nbytes = (qty + 7) / 8;
      std::vector<uint8_t> out(static_cast<size_t>(2 + nbytes), 0);
      out[0] = fc;
      out[1] = static_cast<uint8_t>(nbytes);
      for (int i = 0; i < qty; ++i) {
        if (bits[static_cast<size_t>(i)]) out[static_cast<size_t>(2 + i / 8)] |= static_cast<uint8_t>(1u << (i % 8));
      }
      return out;
    }
    case 0x03: {  // read holding registers (D)
      if (len != 5) return exception(fc, 3);
      const int addr = be16(pdu + 1);
      const int qty = be16(pdu + 3);
      if (qty < 1 || qty > 125) return exception(fc, 3);
      std::array<uint16_t, 125> regs{};
      const int rc = plc.readHolding(addr, qty, regs.data());
      if (rc != 0) return exception(fc, static_cast<uint8_t>(rc));
      std::vector<uint8_t> out(static_cast<size_t>(2 + 2 * qty));
      out[0] = fc;
      out[1] = static_cast<uint8_t>(2 * qty);
      for (int i = 0; i < qty; ++i) {
        out[static_cast<size_t>(2 + 2 * i)] = static_cast<uint8_t>(regs[static_cast<size_t>(i)] >> 8);
        out[static_cast<size_t>(3 + 2 * i)] = static_cast<uint8_t>(regs[static_cast<size_t>(i)] & 0xFF);
      }
      return out;
    }
    case 0x05: {  // write single coil
      if (len != 5) return exception(fc, 3);
      const int addr = be16(pdu + 1);
      const int value = be16(pdu + 3);
      if (value != 0xFF00 && value != 0x0000) return exception(fc, 3);
      const bool on = value == 0xFF00;
      const int rc = plc.writeCoils(addr, 1, &on);
      if (rc != 0) return exception(fc, static_cast<uint8_t>(rc));
      return std::vector<uint8_t>(pdu, pdu + 5);
    }
    case 0x06: {  // write single register
      if (len != 5) return exception(fc, 3);
      const int addr = be16(pdu + 1);
      const auto value = static_cast<uint16_t>(be16(pdu + 3));
      const int rc = plc.writeHolding(addr, 1, &value);
      if (rc != 0) return exception(fc, static_cast<uint8_t>(rc));
      return std::vector<uint8_t>(pdu, pdu + 5);
    }
    case 0x0F: {  // write multiple coils
      if (len < 6) return exception(fc, 3);
      const int addr = be16(pdu + 1);
      const int qty = be16(pdu + 3);
      const int nbytes = pdu[5];
      if (qty < 1 || qty > 1968 || nbytes != (qty + 7) / 8 || len != static_cast<size_t>(6 + nbytes)) {
        return exception(fc, 3);
      }
      if (addr + qty > 16) return exception(fc, 2);
      std::array<bool, 16> bits{};
      for (int i = 0; i < qty; ++i) bits[static_cast<size_t>(i)] = ((pdu[6 + i / 8] >> (i % 8)) & 1u) != 0;
      const int rc = plc.writeCoils(addr, qty, bits.data());
      if (rc != 0) return exception(fc, static_cast<uint8_t>(rc));
      return std::vector<uint8_t>(pdu, pdu + 5);
    }
    case 0x10: {  // write multiple registers
      if (len < 6) return exception(fc, 3);
      const int addr = be16(pdu + 1);
      const int qty = be16(pdu + 3);
      const int nbytes = pdu[5];
      if (qty < 1 || qty > 123 || nbytes != 2 * qty || len != static_cast<size_t>(6 + nbytes)) {
        return exception(fc, 3);
      }
      std::array<uint16_t, 123> regs{};
      for (int i = 0; i < qty; ++i) regs[static_cast<size_t>(i)] = static_cast<uint16_t>(be16(pdu + 6 + 2 * i));
      const int rc = plc.writeHolding(addr, qty, regs.data());
      if (rc != 0) return exception(fc, static_cast<uint8_t>(rc));
      return std::vector<uint8_t>(pdu, pdu + 5);
    }
    default:
      return exception(fc, 1);
  }
}

}  // namespace plcsim
