// coreMain() - main() of the robot_mitsu_core executable (declared in
// app/core_app.hpp): command line, configuration, rclcpp, signals, run.
//
// EXIT CODES
//   0  normal end (SIGINT / SIGTERM: safe stop sent, link closed), --help,
//      --print-config
//   1  start-up failed (the HTTP server could not listen, the LISTEN RULE
//      refused, a ROS error ...) - the reason is on stderr
//   2  bad command line or configuration file
#include <signal.h>

#include <atomic>
#include <cstdio>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>

#include "robot_mitsu_core/app/config.hpp"
#include "robot_mitsu_core/app/core_app.hpp"

namespace rmc::app {

namespace {

std::atomic<CoreApp*> g_app{nullptr};

extern "C" void onSignal(int) {
  // async-signal-safe: one lock-free load and one atomic store
  CoreApp* app = g_app.load(std::memory_order_acquire);
  if (app != nullptr) app->requestShutdown();
}

void installSignalHandlers() {
  struct sigaction sa {};
  sa.sa_handler = onSignal;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = SA_RESETHAND;  // a second signal ends the process the hard way
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  struct sigaction ignore {};
  ignore.sa_handler = SIG_IGN;
  sigemptyset(&ignore.sa_mask);
  sigaction(SIGPIPE, &ignore, nullptr);  // a client that went away must not kill the core
}

void printUsage(std::FILE* to) {
  std::fputs(
      "robot_mitsu_core " RMC_VERSION " - control core of the Mitsubishi robot cell\n"
      "\n"
      "usage: robot_mitsu_core [options] [--ros-args ...]\n"
      "  --config <file>    configuration file (JSON, // comments allowed; see config/core.example.json)\n"
      "  --sim              SIM mode: talk to robot_mitsu_plcsim and connect at start-up\n"
      "  --no-sim           REAL mode (overrides sim.enabled of the file)\n"
      "  --sim-port <n>     port of the simulator (default 1502)\n"
      "  --listen <addr>    HTTP listen address (default 127.0.0.1; beyond loopback needs users + TLS)\n"
      "  --port <n>         HTTP port (default 8080)\n"
      "  --data-dir <dir>   programs/, variable/, logs/, motion_logs/, settings.json (default ~/Robot_mitsu)\n"
      "  --plc-ip <ip>      PLC address (default 192.168.3.250)\n"
      "  --plc-port <n>     PLC Modbus TCP port (default 502)\n"
      "  --auto-connect     connect to the PLC at start-up and keep reconnecting\n"
      "  --print-config     print the effective configuration as JSON and exit\n"
      "  --help             this text\n"
      "\n"
      "precedence: built-in defaults < --config file < <data_dir>/settings.json < command line\n"
      "  (settings.json holds what was changed on the Connection / Settings page: PLC address, auto-connect,\n"
      "   servo maximum, default speeds - it WINS over the --config file; the start-up log names the source)\n"
      "exit codes: 0 normal end, 1 start-up failed, 2 bad command line / configuration\n",
      to);
}

}  // namespace

int coreMain(int argc, char** argv) {
  // ---- command line (without the ROS arguments) ----
  std::vector<std::string> args;
  try {
    const std::vector<std::string> non_ros = rclcpp::remove_ros_arguments(argc, argv);
    if (non_ros.size() > 1) args.assign(non_ros.begin() + 1, non_ros.end());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "robot_mitsu_core: bad ROS arguments: %s\n", e.what());
    return 2;
  }
  const Result<CliOptions> cli = parseCli(args);
  if (!cli.ok()) {
    std::fprintf(stderr, "robot_mitsu_core: %s\n\n", cli.message().c_str());
    printUsage(stderr);
    return 2;
  }
  if (cli.value().help) {
    printUsage(stdout);
    return 0;
  }

  // ---- configuration: defaults < file < settings.json < command line ----
  CoreConfig config = defaultConfig();
  if (!cli.value().config_path.empty()) {
    Result<CoreConfig> loaded = loadConfigFile(cli.value().config_path);
    if (!loaded.ok()) {
      std::fprintf(stderr, "robot_mitsu_core: configuration refused: %s\n", loaded.message().c_str());
      return 2;
    }
    config = std::move(loaded.value());
  }
  std::string settings_warning;
  std::string settings_override;  // DEP-7: what settings.json changed against the file / the defaults
  std::string plc_source;         // ... and where the PLC address finally comes from
  {
    Status st = applyCli(config, cli.value());        // first, so that --data-dir decides where settings.json is
    if (st.ok()) st = resolveConfig(config);
    const RuntimeSettings before_settings = runtimeSettingsOf(config);
    RuntimeSettings with_settings = before_settings;
    if (st.ok()) {
      const Status loaded = loadRuntimeSettings(config);
      if (!loaded.ok()) st = loaded;
      else settings_warning = loaded.message;
      with_settings = runtimeSettingsOf(config);
    }
    if (st.ok()) st = applyCli(config, cli.value());  // again: the command line wins over settings.json
    if (st.ok()) st = resolveConfig(config);
    if (!st.ok()) {
      std::fprintf(stderr, "robot_mitsu_core: configuration refused: %s\n", st.message.c_str());
      return 2;
    }
    // Who decided the PLC address (ip / port / unit id)?
    const std::string settings_file = config.paths.data_dir + "/settings.json";
    bool cli_address = false;
    for (const std::string& item : cli.value().overrides)
      if (item.rfind("plc.ip=", 0) == 0 || item.rfind("plc.port=", 0) == 0) cli_address = true;
    const bool settings_address = with_settings.plc_ip != before_settings.plc_ip ||
                                  with_settings.plc_port != before_settings.plc_port ||
                                  with_settings.plc_unit_id != before_settings.plc_unit_id;
    if (cli_address) plc_source = settings_address ? "the command line over " + settings_file : "the command line";
    else if (settings_address) plc_source = settings_file + ", set on the Connection page";
    else if (!config.config_file.empty()) plc_source = config.config_file;
    else plc_source = "the built-in defaults";
    // settings.json silently beating the configuration file is what an
    // installer trips over: say it whenever a file was given and differs.
    if (!config.config_file.empty()) {
      // against the FINAL values: what the command line set again is not an override
      const std::string diff = describeSettingsOverride(before_settings, runtimeSettingsOf(config));
      if (!diff.empty())
        settings_override = "Run-time settings in " + settings_file + " (changed on the Connection / Settings page) "
                            "OVERRIDE the configuration file " + config.config_file + ": " + diff +
                            ".\nTo use the file's values, change them on that page or delete settings.json.";
    }
  }
  if (cli.value().print_config) {
    std::printf("%s\n", configToJson(config).dump(2, ' ', false, nlohmann::json::error_handler_t::replace).c_str());
    return 0;
  }
  if (!settings_warning.empty()) std::fprintf(stderr, "robot_mitsu_core: WARNING: %s\n", settings_warning.c_str());
  if (!settings_override.empty()) std::fprintf(stderr, "robot_mitsu_core: NOTE: %s\n", settings_override.c_str());
  std::fprintf(stderr, "robot_mitsu_core: %s\n", plcEndpointText(config, plc_source).c_str());

  // ---- ROS ----
  // Our own signal handling: SIGINT / SIGTERM must end in the STOP SEQUENCE,
  // not in a ROS context that shuts down under the running core.
  rclcpp::Node::SharedPtr node;
  try {
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    node = std::make_shared<rclcpp::Node>(config.ros.node_name);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "robot_mitsu_core: ROS start-up failed: %s\n", e.what());
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }

  int exit_code = 0;
  {
    CoreAppOptions options;
    options.load_runtime_settings = false;  // applied above, with the command line on top
    options.startup_notice = settings_warning;
    if (!settings_override.empty())
      options.startup_notice += (options.startup_notice.empty() ? "" : "\n\n") + settings_override;
    CoreApp app(config, node, options);
    const Status started = app.init();
    if (!started.ok()) {
      std::fprintf(stderr, "robot_mitsu_core: start-up failed: %s\n", started.message.c_str());
      exit_code = 1;
    } else {
      g_app.store(&app, std::memory_order_release);
      installSignalHandlers();
      const CoreConfig& c = app.config();
      std::fprintf(stderr, "robot_mitsu_core %s ready: %s://%s:%d/  mode %s  data %s\n", RMC_VERSION,
                   c.server.tls ? "https" : "http", c.server.listen_address.c_str(), app.serverPort(),
                   c.sim.enabled ? "SIM" : "REAL", c.paths.data_dir.c_str());
      exit_code = app.run();  // returns after the safe stop and the shutdown
      g_app.store(nullptr, std::memory_order_release);
      std::fprintf(stderr, "robot_mitsu_core: stopped\n");
    }
  }
  node.reset();
  if (rclcpp::ok()) rclcpp::shutdown();
  return exit_code;
}

}  // namespace rmc::app
