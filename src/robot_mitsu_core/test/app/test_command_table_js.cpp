// web/js/command_table.js is a mirror of app/command_table.hpp (the UI's
// "is this control enabled" rule and the mock backend use it). This test
// keeps the two files identical, row by row (architect-owned).
#include <gtest/gtest.h>

#include <fstream>
#include <map>
#include <regex>
#include <sstream>
#include <string>

#include "robot_mitsu_core/app/command_table.hpp"

using namespace rmc::app;

namespace {
std::string readFile(const std::string& path) {
  std::ifstream in(path);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}
std::string stateLetters(uint32_t mask) {
  static const std::pair<CoreState, char> kLetters[] = {
      {CoreState::Disconnected, 'D'}, {CoreState::Connecting, 'C'}, {CoreState::MonitorOnly, 'M'},
      {CoreState::Idle, 'I'},         {CoreState::Jog, 'J'},        {CoreState::Moving, 'V'},
      {CoreState::Running, 'R'},      {CoreState::Paused, 'P'},     {CoreState::Fault, 'F'}};
  std::string out;
  for (const auto& [state, letter] : kLetters)
    if (mask & stateBit(state)) out += letter;
  return out;
}
}  // namespace

TEST(CommandTableJs, MirrorsTheHeader) {
  const std::string js = readFile(std::string(RMC_SOURCE_DIR) + "/web/js/command_table.js");
  ASSERT_FALSE(js.empty()) << "web/js/command_table.js not found";
  struct Row {
    std::string role, states;
    bool control, audit;
  };
  std::map<std::string, Row> rows;
  const std::regex row(R"(\['([a-z_.]+)', '([a-z]+)', (true|false), '([A-Z]*)', (true|false)\])");
  for (auto it = std::sregex_iterator(js.begin(), js.end(), row); it != std::sregex_iterator(); ++it)
    rows[(*it)[1]] = Row{(*it)[2], (*it)[4], (*it)[3] == "true", (*it)[5] == "true"};
  EXPECT_EQ(rows.size(), kCommandTable.size());
  for (const auto& c : kCommandTable) {
    const auto found = rows.find(std::string(c.name));
    ASSERT_NE(found, rows.end()) << "missing in command_table.js: " << c.name;
    EXPECT_EQ(found->second.role, rmc::server::roleName(c.min_role)) << c.name;
    EXPECT_EQ(found->second.control, c.needs_control) << c.name;
    EXPECT_EQ(found->second.states, stateLetters(c.states)) << c.name;
    EXPECT_EQ(found->second.audit, c.audit) << c.name;
  }
  for (const auto& name : kUrgentCommands)
    EXPECT_NE(js.find("URGENT_COMMANDS"), std::string::npos) << name;
  const auto listed = [&js](const std::string& list, std::string_view name) {
    const size_t at = js.find("export const " + list);
    if (at == std::string::npos) return false;
    const size_t end = js.find("];", at);
    return js.substr(at, end - at).find("'" + std::string(name) + "'") != std::string::npos;
  };
  for (const auto& name : kUrgentCommands) EXPECT_TRUE(listed("URGENT_COMMANDS", name)) << name;
  for (const auto& name : kFreshOnlyCommands) EXPECT_TRUE(listed("FRESH_ONLY_COMMANDS", name)) << name;
  EXPECT_NE(js.find("STALE_MS = " + std::to_string(kStaleCommandMs) + ";"), std::string::npos);
}
