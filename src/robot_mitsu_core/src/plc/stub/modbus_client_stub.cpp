// FROZEN SKELETON STUB of plc/modbus_client.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_plc_stub, which is linked AFTER the
// real library rmc_plc: the linker takes this file only while NOTHING in
// src/plc/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/plc/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/plc/modbus_client.hpp"

namespace rmc::plc {

namespace {
ModbusError notImplemented() { return {ModbusErrc::NotConnected, 0, "ModbusClient: not implemented"}; }
}  // namespace

struct ModbusClient::Impl {
  ModbusConfig config;
};

ModbusClient::ModbusClient(ModbusConfig config) : impl_(new Impl{std::move(config)}) {}
ModbusClient::~ModbusClient() = default;
const ModbusConfig& ModbusClient::config() const { return impl_->config; }
void ModbusClient::setConfig(const ModbusConfig& config) { impl_->config = config; }
ModbusError ModbusClient::connect() { return {ModbusErrc::ConnectFailed, 0, "ModbusClient: not implemented"}; }
void ModbusClient::close() {}
bool ModbusClient::isOpen() const { return false; }
ModbusError ModbusClient::readCoils(uint16_t, uint16_t, std::vector<bool>&) { return notImplemented(); }
ModbusError ModbusClient::readDiscreteInputs(uint16_t, uint16_t, std::vector<bool>&) { return notImplemented(); }
ModbusError ModbusClient::readHoldingRegisters(uint16_t, uint16_t, std::vector<uint16_t>&) { return notImplemented(); }
ModbusError ModbusClient::writeSingleCoil(uint16_t, bool) { return notImplemented(); }
ModbusError ModbusClient::writeSingleRegister(uint16_t, uint16_t) { return notImplemented(); }
ModbusError ModbusClient::writeMultipleRegisters(uint16_t, const std::vector<uint16_t>&) { return notImplemented(); }
ModbusError ModbusClient::writeMultipleRegisters(uint16_t, const uint16_t*, uint16_t) { return notImplemented(); }
uint32_t ModbusClient::lastRoundTripUs() const { return 0; }
uint64_t ModbusClient::transactionCount() const { return 0; }

namespace mbap {
std::vector<uint8_t> buildReadRequest(uint16_t, uint8_t, uint8_t, uint16_t, uint16_t) { return {}; }
std::vector<uint8_t> buildWriteSingleCoil(uint16_t, uint8_t, uint16_t, bool) { return {}; }
std::vector<uint8_t> buildWriteSingleRegister(uint16_t, uint8_t, uint16_t, uint16_t) { return {}; }
std::vector<uint8_t> buildWriteMultipleRegisters(uint16_t, uint8_t, uint16_t, const uint16_t*, uint16_t) { return {}; }
int remainingLength(const uint8_t*) { return -1; }
ModbusError parseResponse(const std::vector<uint8_t>&, uint16_t, uint8_t, uint8_t, std::vector<uint8_t>&) {
  return {ModbusErrc::ProtocolError, 0, "mbap::parseResponse: not implemented"};
}
}  // namespace mbap

}  // namespace rmc::plc
