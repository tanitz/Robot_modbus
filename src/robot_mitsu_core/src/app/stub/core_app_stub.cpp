// FROZEN SKELETON STUB of app/core_app.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_app_stub, which is linked AFTER the
// real library rmc_app: the linker takes this file only while NOTHING in
// src/app/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/app/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include <cstdio>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/app/command_table.hpp"
#include "robot_mitsu_core/app/core_app.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"

namespace rmc::app {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("app::") + what + ": not implemented"); }
}  // namespace

struct CoreApp::Impl {
  CoreConfig config;
  rclcpp::Node::SharedPtr node;
  CoreAppOptions options;
};
CoreApp::CoreApp(CoreConfig config, rclcpp::Node::SharedPtr node, CoreAppOptions options)
    : impl_(new Impl{std::move(config), std::move(node), options}) {}
CoreApp::~CoreApp() = default;
Status CoreApp::init() { return ni("CoreApp::init"); }
int CoreApp::run() { return 1; }
void CoreApp::requestShutdown() {}
void CoreApp::shutdown() {}
void CoreApp::tick(double) {}
void CoreApp::onConnect(const server::ClientInfo&) {}
void CoreApp::onDisconnect(const server::ClientInfo&) {}
void CoreApp::onAuthEvent(const server::AuthEvent&) {}
server::CommandReply CoreApp::handleCommand(const server::ClientInfo&, const std::string& cmd, const nlohmann::json&,
                                            const server::CommandMeta&) {
  server::CommandReply reply;
  reply.ok = false;
  if (findCommand(cmd) == nullptr) {
    reply.error_code = err::kUnknownCommand;
    reply.error_text = "unknown command '" + cmd + "'";
  } else {
    reply.error_code = err::kNotImplemented;
    reply.error_text = "command '" + cmd + "' is not implemented yet (skeleton)";
  }
  return reply;
}
CoreState CoreApp::state() const { return CoreState::Disconnected; }
const CoreConfig& CoreApp::config() const { return impl_->config; }
StateFrameInput CoreApp::stateInput() const { return {}; }
int CoreApp::serverPort() const { return 0; }
bool CoreApp::waitConnectorIdle(int) { return true; }

int coreMain(int argc, char** argv) {
  (void)argc;
  (void)argv;
  std::fprintf(stderr, "robot_mitsu_core: not implemented yet (skeleton build %s)\n", RMC_VERSION);
  return 2;
}

}  // namespace rmc::app
