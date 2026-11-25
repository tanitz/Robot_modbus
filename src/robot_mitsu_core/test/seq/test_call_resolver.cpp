// seq::resolveCalls - the CALL tree is loaded and checked before a run.
// Reference: gui/program_ui.py ProgramPanel._resolve_calls.
#include <gtest/gtest.h>

#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/seq/call_resolver.hpp"
#include "seq_fixture.hpp"

using namespace seqtest;

namespace {

/// An in-memory "programs directory".
struct Library {
  std::map<std::string, store::Program> files;
  std::vector<std::string> requested;  ///< every name the loader was asked for

  void add(const std::string& name, std::vector<store::Step> steps) { files[name] = prog(name, std::move(steps)); }

  seq::ProgramLoader loader() {
    return [this](const std::string& name) -> Result<store::Program> {
      requested.push_back(name);
      auto it = files.find(name);
      if (it == files.end())
        return Status::Error(err::kNotFound, name + ".json: cannot read (No such file or directory)");
      return it->second;
    };
  }
};

}  // namespace

TEST(CallResolver, ProgramWithoutCallLoadsNothing) {
  Library lib;
  const auto r = seq::resolveCalls({comment("c"), delay("D1", 10)}, "main", lib.loader());
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.value().empty());
  EXPECT_TRUE(lib.requested.empty());
}

TEST(CallResolver, LoadsEveryReachableProgramOnce) {
  Library lib;
  lib.add("B", {call("C1", "C"), call("C2", "D")});
  lib.add("C", {call("C3", "D"), delay("D1", 1)});
  lib.add("D", {delay("D2", 2), delay("D3", 3)});
  lib.add("unused", {delay("D9", 9)});
  // B twice, D through two paths (a diamond is not recursion)
  const auto r = seq::resolveCalls({call("K1", "B"), call("K2", "B", 3), call("K3", "D")}, "A", lib.loader());
  ASSERT_TRUE(r.ok()) << r.message();
  ASSERT_EQ(r.value().size(), 3u);
  EXPECT_EQ(r.value().at("B").size(), 2u);
  EXPECT_EQ(r.value().at("C").size(), 2u);
  EXPECT_EQ(r.value().at("D")[1].name, "D3");
  EXPECT_EQ(lib.requested, strs({"B", "C", "D"}));  // depth first, each file read once
}

TEST(CallResolver, TargetIsTrimmedLikeTheReference) {
  Library lib;
  lib.add("sub", {delay("D1", 1)});
  const auto r = seq::resolveCalls({call("K1", "  sub \t")}, "main", lib.loader());
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_EQ(r.value().count("sub"), 1u);
  EXPECT_EQ(lib.requested, strs({"sub"}));
  EXPECT_EQ(seq::callTargetName("  a b \n"), "a b");
  EXPECT_EQ(seq::callTargetName(" \t "), "");
}

TEST(CallResolver, NoProgramSelected) {
  Library lib;
  for (const char* target : {"", "   "}) {
    const auto r = seq::resolveCalls({delay("D1", 1), call("CALL7", target)}, "main", lib.loader());
    ASSERT_FALSE(r.ok());
    EXPECT_EQ(r.code(), err::kProgramError);
    EXPECT_EQ(r.message(), "CALL 'CALL7': no program selected");
  }
  EXPECT_TRUE(lib.requested.empty());
}

TEST(CallResolver, MissingFileNamesTheLoaderMessage) {
  Library lib;
  lib.add("B", {call("C1", "ghost")});
  const auto r = seq::resolveCalls({call("K1", "B")}, "A", lib.loader());
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kProgramError);
  EXPECT_EQ(r.message(), "CALL 'ghost': cannot load (ghost.json: cannot read (No such file or directory))");
}

TEST(CallResolver, LoaderMessageOfAnInvalidFileIsPassedOn) {
  seq::ProgramLoader loader = [](const std::string& name) -> Result<store::Program> {
    return Status::Error(err::kInvalidFile, name + ".json: step 3 (MOVEL 'L003'): field 'pos' must be 3 finite numbers (m), not 'x'");
  };
  const auto r = seq::resolveCalls({call("K1", "bad")}, "", loader);
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kProgramError);
  EXPECT_EQ(r.message(),
            "CALL 'bad': cannot load (bad.json: step 3 (MOVEL 'L003'): field 'pos' must be 3 finite numbers (m), not 'x')");
}

TEST(CallResolver, DirectRecursion) {
  Library lib;
  lib.add("A", {call("C1", "A")});
  const auto r = seq::resolveCalls({call("K1", "A")}, "A", lib.loader());
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kProgramError);
  EXPECT_EQ(r.message(), "CALL 'A': recursive call (A" + kArrow + "A)");
  EXPECT_TRUE(lib.requested.empty());  // seen from the names alone
}

TEST(CallResolver, IndirectRecursionShowsThePath) {
  Library lib;
  lib.add("B", {delay("D1", 1), call("C1", "C")});
  lib.add("C", {call("C2", "A")});
  const auto r = seq::resolveCalls({call("K1", "B")}, "A", lib.loader());
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.message(), "CALL 'A': recursive call (A" + kArrow + "B" + kArrow + "C" + kArrow + "A)");
}

TEST(CallResolver, RecursionBelowAnUnsavedProgram) {
  Library lib;
  lib.add("B", {call("C1", "C")});
  lib.add("C", {call("C2", "B")});
  // the open program has no name: nothing can call IT, but its subs can loop
  const auto r = seq::resolveCalls({call("K1", "B")}, "", lib.loader());
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.message(), "CALL 'B': recursive call (B" + kArrow + "C" + kArrow + "B)");
}

TEST(CallResolver, RecursionThroughAnAlias) {
  // "a3" is a second spelling of the file "A3": the store resolves both to
  // the same program and says so in Program::name
  seq::ProgramLoader loader = [](const std::string& name) -> Result<store::Program> {
    if (name == "a3" || name == "A3") return prog("A3", {call("C1", "a3")});
    return Status::Error(err::kNotFound, name + ".json: not found");
  };
  const auto r = seq::resolveCalls({call("K1", "a3")}, "A3", loader);
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kProgramError);
  EXPECT_EQ(r.message(), "CALL 'a3': recursive call (A3" + kArrow + "a3 = A3)");
}

TEST(CallResolver, AliasDeeperInThePath) {
  // main -> B -> "b" (= B): caught at the alias, not one level later
  int loads = 0;
  seq::ProgramLoader loader = [&loads](const std::string& name) -> Result<store::Program> {
    ++loads;
    if (name == "B" || name == "b") return prog("B", {call("C1", "b")});
    return Status::Error(err::kNotFound, name + ".json: not found");
  };
  const auto r = seq::resolveCalls({call("K1", "B")}, "main", loader);
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.message(), "CALL 'b': recursive call (main" + kArrow + "B" + kArrow + "b = B)");
  EXPECT_EQ(loads, 2);
}

TEST(CallResolver, AnAliasThatIsNotOnThePathIsFine) {
  seq::ProgramLoader loader = [](const std::string& name) -> Result<store::Program> {
    if (name == "sub" || name == "SUB") return prog("sub", {delay("D1", 1)});
    return Status::Error(err::kNotFound, name + ".json: not found");
  };
  const auto r = seq::resolveCalls({call("K1", "sub"), call("K2", "SUB")}, "main", loader);
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_EQ(r.value().size(), 2u);  // keyed by the name the CALL uses
}

TEST(CallResolver, DepthLimit) {
  Library lib;
  // S1 -> S2 -> ... -> S6
  for (int i = 1; i <= 6; ++i) {
    std::vector<store::Step> steps{delay("D", 1)};
    if (i < 6) steps.push_back(call("C" + std::to_string(i), "S" + std::to_string(i + 1)));
    lib.add("S" + std::to_string(i), steps);
  }
  // five levels below the open program are allowed ...
  auto r = seq::resolveCalls({call("K", "S2")}, "main", lib.loader());
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_EQ(r.value().size(), 5u);
  // ... the sixth is not
  r = seq::resolveCalls({call("K", "S1")}, "main", lib.loader());
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kProgramError);
  EXPECT_EQ(r.message(), "CALL 'S6': nested deeper than 5 levels");
  // the limit is a parameter
  r = seq::resolveCalls({call("K", "S5")}, "main", lib.loader(), 1);
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.message(), "CALL 'S6': nested deeper than 1 levels");
  r = seq::resolveCalls({call("K", "S6")}, "main", lib.loader(), 1);
  EXPECT_TRUE(r.ok());
}

TEST(CallResolver, TheFirstProblemWins) {
  Library lib;
  lib.add("ok", {delay("D1", 1)});
  lib.add("loop", {call("C1", "main")});
  const std::vector<store::Step> roots{call("K1", "ok"), call("K2", "missing"), call("K3", "loop"), call("K4", "")};
  auto r = seq::resolveCalls(roots, "main", lib.loader());
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.message().rfind("CALL 'missing': cannot load (", 0), 0u) << r.message();
  lib.add("missing", {});
  r = seq::resolveCalls(roots, "main", lib.loader());
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.message(), "CALL 'main': recursive call (main" + kArrow + "loop" + kArrow + "main)");
}

TEST(CallResolver, NoLoaderAndAThrowingLoader) {
  auto r = seq::resolveCalls({call("K1", "x")}, "main", seq::ProgramLoader{});
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kProgramError);
  EXPECT_EQ(r.message(), "CALL 'x': cannot load (no program loader)");

  seq::ProgramLoader thrower = [](const std::string&) -> Result<store::Program> { throw std::runtime_error("disk gone"); };
  r = seq::resolveCalls({call("K1", "x")}, "main", thrower);
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.message(), "CALL 'x': cannot load (disk gone)");
}

TEST(CallResolver, CallsInsideAProgramThatIsNeverCalledAreNotLooked_at) {
  Library lib;
  lib.add("sub", {delay("D1", 1)});
  lib.add("broken", {call("C1", "nowhere")});
  const auto r = seq::resolveCalls({call("K1", "sub")}, "main", lib.loader());
  EXPECT_TRUE(r.ok());
  EXPECT_EQ(lib.requested, strs({"sub"}));
}
