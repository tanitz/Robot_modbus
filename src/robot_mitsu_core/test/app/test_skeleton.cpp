// Skeleton test of the app module: the command table is consistent with
// docs/API.md. The server+app implementer adds real tests next to this file.
#include <gtest/gtest.h>

#include <fstream>
#include <regex>
#include <set>
#include <sstream>
#include <string>

#include "robot_mitsu_core/app/command_table.hpp"
#include "robot_mitsu_core/app/core_app.hpp"

using namespace rmc::app;

TEST(AppSkeleton, CommandTableBasics) {
  const CommandSpec* stop = findCommand("stop");
  ASSERT_NE(stop, nullptr);
  EXPECT_EQ(stop->min_role, rmc::server::Role::Viewer);
  EXPECT_FALSE(stop->needs_control);
  EXPECT_EQ(stop->states, st::kAny);
  EXPECT_EQ(findCommand("no.such.command"), nullptr);
  std::set<std::string_view> seen;
  for (const auto& c : kCommandTable) {
    EXPECT_TRUE(seen.insert(c.name).second) << "duplicate command " << c.name;
    EXPECT_NE(c.states, 0u) << c.name;
    EXPECT_NE(c.min_role, rmc::server::Role::None) << c.name;
  }
}

// Every command of the table has a "#### `name`" heading in docs/API.md and
// every such heading is in the table.
TEST(AppSkeleton, CommandTableMatchesApiDoc) {
  std::ifstream in(std::string(RMC_SOURCE_DIR) + "/docs/API.md");
  ASSERT_TRUE(in.good()) << "docs/API.md not found";
  std::stringstream ss;
  ss << in.rdbuf();
  const std::string doc = ss.str();
  std::set<std::string> documented;
  const std::regex heading("(^|\\n)#### `([a-z_.]+)`");
  for (auto it = std::sregex_iterator(doc.begin(), doc.end(), heading); it != std::sregex_iterator(); ++it)
    documented.insert((*it)[2].str());
  for (const auto& c : kCommandTable)
    EXPECT_TRUE(documented.count(std::string(c.name))) << "not documented in API.md: " << c.name;
  for (const auto& name : documented)
    EXPECT_NE(findCommand(name), nullptr) << "documented in API.md but not in the table: " << name;
}

// The urgent / fresh-only lists name real commands, and the lists of
// docs/API.md 3.2 agree with them.
TEST(AppSkeleton, UrgentAndFreshOnlyLists) {
  for (const auto& name : kUrgentCommands) EXPECT_NE(findCommand(name), nullptr) << name;
  for (const auto& name : kFreshOnlyCommands) {
    const CommandSpec* c = findCommand(name);
    ASSERT_NE(c, nullptr) << name;
    EXPECT_TRUE(c->needs_control) << name;
  }
  EXPECT_TRUE(isUrgent("stop"));
  EXPECT_TRUE(isUrgent("jog.stop"));
  EXPECT_FALSE(isUrgent("reset"));
  EXPECT_TRUE(isFreshOnly("program.run"));
  EXPECT_FALSE(isFreshOnly("stop"));       // a STOP is never too old
  EXPECT_FALSE(isFreshOnly("jog.keepalive"));
  EXPECT_EQ(kStaleCommandMs, 500);
  // outputs stay available in FAULT (release a gripper after an E-stop)
  EXPECT_NE(findCommand("io.set_output")->states & st::F, 0u);
  EXPECT_EQ(findCommand("io.set_output")->states & st::M, 0u);

  std::ifstream in(std::string(RMC_SOURCE_DIR) + "/docs/API.md");
  ASSERT_TRUE(in.good());
  std::stringstream ss;
  ss << in.rdbuf();
  const std::string doc = ss.str();
  for (const auto& name : kFreshOnlyCommands)
    EXPECT_NE(doc.find("`" + std::string(name) + "`"), std::string::npos) << name;
}

TEST(AppSkeleton, StateNames) {
  EXPECT_STREQ(coreStateName(CoreState::MonitorOnly), "MONITOR_ONLY");
  EXPECT_EQ(kApiVersion, 1);
}
