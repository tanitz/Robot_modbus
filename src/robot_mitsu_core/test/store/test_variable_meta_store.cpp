// store/variable_meta_store.hpp: names / kinds / targets of D0..D15
// (variables_meta.json).
#include <gtest/gtest.h>

#include <functional>
#include <string>
#include <vector>

#include <sys/stat.h>
#include <unistd.h>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/variable_meta_store.hpp"
#include "robot_mitsu_core/store/variable_store.hpp"
#include "store_test_util.hpp"

using namespace rmc::store;
using rmc::Result;
using rmc::Status;
using namespace rmc::store::testutil;
using nlohmann::json;
namespace err = rmc::err;

namespace {

const char* const kWhatNow =
    "The names, kinds and targets of ALL variables D0-D15 were reset to the defaults (the values are not "
    "affected) - set them again on the Vars tab.";

VarMetaPatch named(const std::string& name) {
  VarMetaPatch p;
  p.name = name;
  return p;
}

json defaultEntry() { return json{{"name", ""}, {"kind", "value"}, {"target", 0}, {"show_on_run", false}}; }

json goodDoc() {
  json meta = json::array();
  for (int i = 0; i < kVarCount; ++i) meta.push_back(defaultEntry());
  meta[0] = json{{"name", "Parts made"}, {"kind", "counter"}, {"target", 10000}, {"show_on_run", true}};
  meta[3] = json{{"name", "Pallet position"}, {"kind", "pallet"}, {"target", 12}, {"show_on_run", false}};
  return json{{"version", 1}, {"meta", meta}};
}

}  // namespace

TEST(VariableMetaStore, FirstRunDefaultsNoWarningNoFileRevisionOne) {
  TempDir tmp;
  const std::string path = tmp.file("variable/variables_meta.json");
  VariableMetaStore store(path);
  EXPECT_EQ(store.path(), path);
  EXPECT_EQ(store.revision(), 1u);
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.loadWarning(), "");
  EXPECT_EQ(store.revision(), 1u);
  EXPECT_EQ(store.all(), VarMetaList{});
  EXPECT_FALSE(fileExists(tmp.file("variable")));
  EXPECT_EQ(store.get(-1), VarMeta{});
  EXPECT_EQ(store.get(16), VarMeta{});
  EXPECT_EQ(store.get(0).kind, VarKind::Value);
}

TEST(VariableMetaStore, UpdateSavesTheDocumentedFormat) {
  TempDir tmp;
  const std::string path = tmp.file("variable/variables_meta.json");
  VariableMetaStore store(path);
  ASSERT_TRUE(store.load().ok());
  VarMetaPatch p;
  p.name = "  Parts made\t";
  p.kind = VarKind::Counter;
  p.target = 10000;
  p.show_on_run = true;
  Result<VarMeta> r = store.update(0, p);
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_EQ(r.value().name, "Parts made");  // trimmed
  EXPECT_EQ(r.value().kind, VarKind::Counter);
  EXPECT_EQ(r.value().target, 10000);
  EXPECT_TRUE(r.value().show_on_run);
  EXPECT_EQ(store.revision(), 2u);
  const json doc = json::parse(readFile(path));
  EXPECT_EQ(doc["version"], 1);
  ASSERT_EQ(doc["meta"].size(), 16u);
  EXPECT_EQ(doc["meta"][0], (json{{"name", "Parts made"}, {"kind", "counter"}, {"target", 10000}, {"show_on_run", true}}));
  for (int i = 1; i < 16; ++i) EXPECT_EQ(doc["meta"][i], defaultEntry()) << i;
  // the key order of the file is the documented one
  const std::string text = readFile(path);
  EXPECT_LT(text.find("\"version\""), text.find("\"meta\""));
  EXPECT_LT(text.find("\"name\""), text.find("\"kind\""));
  EXPECT_LT(text.find("\"target\""), text.find("\"show_on_run\""));
}

TEST(VariableMetaStore, OmittedKeysKeepTheirValue) {
  TempDir tmp;
  VariableMetaStore store(tmp.file("m.json"));
  ASSERT_TRUE(store.load().ok());
  VarMetaPatch p;
  p.kind = VarKind::Pallet;
  p.target = 12;
  ASSERT_TRUE(store.update(3, p).ok());
  ASSERT_TRUE(store.update(3, named("Pallet position")).ok());
  const VarMeta m = store.get(3);
  EXPECT_EQ(m.name, "Pallet position");
  EXPECT_EQ(m.kind, VarKind::Pallet);
  EXPECT_EQ(m.target, 12);
  EXPECT_FALSE(m.show_on_run);
}

TEST(VariableMetaStore, ValuesSurviveARestart) {
  TempDir tmp;
  const std::string path = tmp.file("m.json");
  {
    VariableMetaStore store(path);
    ASSERT_TRUE(store.load().ok());
    VarMetaPatch p;
    p.name = "Total cycles";
    p.show_on_run = true;
    ASSERT_TRUE(store.update(15, p).ok());
  }
  VariableMetaStore again(path);
  ASSERT_TRUE(again.load().ok());
  EXPECT_EQ(again.loadWarning(), "");
  EXPECT_EQ(again.revision(), 1u);  // a load is the start-up read, not a change
  EXPECT_EQ(again.get(15).name, "Total cycles");
  EXPECT_TRUE(again.get(15).show_on_run);
}

TEST(VariableMetaStore, ShowOnRunIsExclusive) {
  TempDir tmp;
  VariableMetaStore store(tmp.file("m.json"));
  ASSERT_TRUE(store.load().ok());
  VarMetaPatch on;
  on.show_on_run = true;
  ASSERT_TRUE(store.update(2, on).ok());
  ASSERT_TRUE(store.update(7, on).ok());
  int shown = 0;
  for (const VarMeta& m : store.all()) shown += m.show_on_run ? 1 : 0;
  EXPECT_EQ(shown, 1);
  EXPECT_TRUE(store.get(7).show_on_run);
  EXPECT_FALSE(store.get(2).show_on_run);
  // switching it OFF on one variable does not touch the others
  VarMetaPatch off;
  off.show_on_run = false;
  ASSERT_TRUE(store.update(2, off).ok());
  EXPECT_TRUE(store.get(7).show_on_run);
  ASSERT_TRUE(store.update(7, off).ok());
  for (const VarMeta& m : store.all()) EXPECT_FALSE(m.show_on_run);
}

TEST(VariableMetaStore, RevisionCountsChangesOnly) {
  TempDir tmp;
  const std::string path = tmp.file("m.json");
  VariableMetaStore store(path);
  ASSERT_TRUE(store.load().ok());
  ASSERT_TRUE(store.update(1, named("A")).ok());
  EXPECT_EQ(store.revision(), 2u);
  const std::string before = readFile(path);
  ASSERT_TRUE(store.update(1, named(" A ")).ok());  // the same after trimming
  ASSERT_TRUE(store.update(1, VarMetaPatch{}).ok());
  EXPECT_EQ(store.revision(), 2u);
  EXPECT_EQ(readFile(path), before);
  ASSERT_TRUE(store.update(1, named("")).ok());  // "" = no name
  EXPECT_EQ(store.revision(), 3u);
  EXPECT_EQ(store.get(1).name, "");
}

TEST(VariableMetaStore, BadArgumentsChangeNothing) {
  TempDir tmp;
  const std::string path = tmp.file("m.json");
  VariableMetaStore store(path);
  ASSERT_TRUE(store.load().ok());
  VarMetaPatch shown;
  shown.show_on_run = true;
  ASSERT_TRUE(store.update(0, shown).ok());
  const VarMetaList before = store.all();
  const uint64_t rev = store.revision();
  const auto refused = [&](int index, const VarMetaPatch& p, const std::string& what) {
    Result<VarMeta> r = store.update(index, p);
    ASSERT_FALSE(r.ok()) << what;
    EXPECT_EQ(r.code(), err::kBadArgs) << what;
    EXPECT_EQ(store.all(), before) << what;
    EXPECT_EQ(store.revision(), rev) << what;
  };
  refused(-1, named("x"), "index -1");
  refused(16, named("x"), "index 16");
  refused(1, named(std::string(33, 'x')), "33 characters");
  refused(1, named("a\x01" "b"), "control character");
  refused(1, named("a\x7f"), "DEL");
  refused(1, named("a\xc2\x85"), "C1 control (NEL)");
  refused(1, named("a\xff"), "not UTF-8");
  refused(1, named("a\xc0\xaf"), "overlong UTF-8");
  refused(1, named("a\xe2\x82"), "truncated UTF-8");
  VarMetaPatch t;
  t.target = -1;
  refused(1, t, "target -1");
  t.target = 32768;
  refused(1, t, "target 32768");
  // a refused show_on_run with a bad name must not clear the shown one
  VarMetaPatch combo;
  combo.show_on_run = true;
  combo.name = std::string(40, 'y');
  refused(5, combo, "show_on_run with a bad name");
  EXPECT_TRUE(store.get(0).show_on_run);
}

TEST(VariableMetaStore, NameLimitsCountCharactersNotBytes) {
  TempDir tmp;
  VariableMetaStore store(tmp.file("m.json"));
  ASSERT_TRUE(store.load().ok());
  std::string thai;
  for (int i = 0; i < 32; ++i) thai += "\xe0\xb8\x81";  // U+0E01, 3 bytes each
  ASSERT_TRUE(store.update(4, named(thai)).ok());
  EXPECT_EQ(store.get(4).name, thai);
  ASSERT_FALSE(store.update(4, named(thai + "\xe0\xb8\x81")).ok());
  ASSERT_TRUE(store.update(4, named(std::string(32, 'z'))).ok());
  ASSERT_TRUE(store.update(4, named("   ")).ok());
  EXPECT_EQ(store.get(4).name, "");
}

TEST(VariableMetaStore, GoodFileLoads) {
  TempDir tmp;
  const std::string path = tmp.file("m.json");
  writeFile(path, goodDoc().dump(1));
  VariableMetaStore store(path);
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.loadWarning(), "");
  EXPECT_EQ(store.get(0).name, "Parts made");
  EXPECT_EQ(store.get(0).kind, VarKind::Counter);
  EXPECT_EQ(store.get(0).target, 10000);
  EXPECT_TRUE(store.get(0).show_on_run);
  EXPECT_EQ(store.get(3).kind, VarKind::Pallet);
  EXPECT_EQ(store.get(3).target, 12);
  EXPECT_EQ(store.revision(), 1u);
}

TEST(VariableMetaStore, CorruptFileIsBackedUpAndEverythingGetsTheDefaults) {
  TempDir tmp;
  const std::string path = tmp.file("variables_meta.json");
  const auto with = [](const std::function<void(json&)>& edit) {
    json d = goodDoc();
    edit(d);
    return d.dump();
  };
  struct Case {
    std::string content;
    std::string why;  ///< complete reason, or a prefix ending in '('
  };
  const std::vector<Case> cases = {
      {"{\"version\": 1, \"meta\": [", "not valid JSON ("},
      {"", "not valid JSON ("},
      {"[]", "the file must hold an object {\"version\", \"meta\"}"},
      {with([](json& d) { d["version"] = 2; }), "version: must be 1"},
      {with([](json& d) { d.erase("version"); }), "version: must be 1"},
      {with([](json& d) { d["extra"] = 1; }), "unknown key 'extra'"},
      {with([](json& d) { d["meta"].erase(15); }), "meta: must be a list of 16 entries"},
      {with([](json& d) { d["meta"][2]["colour"] = "red"; }),
       "meta[2] (D2): must be an object {name, kind, target, show_on_run}"},
      {with([](json& d) { d["meta"][2].erase("kind"); }),
       "meta[2] (D2): must be an object {name, kind, target, show_on_run}"},
      {with([](json& d) { d["meta"][2]["name"] = 7; }), "meta[2] (D2).name: must be a text"},
      {with([](json& d) { d["meta"][2]["name"] = " x"; }), "meta[2] (D2).name: has surrounding white space"},
      {with([](json& d) { d["meta"][2]["name"] = std::string(33, 'n'); }),
       "meta[2] (D2).name: is too long (at most 32 characters)"},
      {with([](json& d) { d["meta"][2]["kind"] = "timer"; }),
       "meta[2] (D2).kind: must be \"value\", \"counter\" or \"pallet\""},
      {with([](json& d) { d["meta"][2]["target"] = 40000; }), "meta[2] (D2).target: must be a whole number 0..32767"},
      {with([](json& d) { d["meta"][2]["target"] = 1.5; }), "meta[2] (D2).target: must be a whole number 0..32767"},
      {with([](json& d) { d["meta"][2]["show_on_run"] = 1; }), "meta[2] (D2).show_on_run: must be true or false"},
      {with([](json& d) { d["meta"][9]["show_on_run"] = true; }),
       "meta[9] (D9).show_on_run: more than one variable has show_on_run"},
  };
  int n = 0;
  for (const Case& c : cases) {
    ++n;
    writeFile(path, c.content);
    VariableMetaStore store(path);
    ASSERT_TRUE(store.load().ok());
    EXPECT_EQ(store.all(), VarMetaList{}) << c.content;  // ALL defaults - not "the good ones kept"
    const std::string backup = "variables_meta.json.corrupt-" + std::to_string(n);
    const std::string warning = store.loadWarning();
    if (c.why.back() == '(') {
      EXPECT_EQ(warning.rfind("variables_meta.json is not usable: " + c.why, 0), 0u) << warning;
      EXPECT_NE(warning.find("\nA copy was kept as " + backup + ".\n" + kWhatNow), std::string::npos) << warning;
    } else {
      EXPECT_EQ(warning, "variables_meta.json is not usable: " + c.why + "\nA copy was kept as " + backup + ".\n" +
                             kWhatNow);
    }
    EXPECT_EQ(readFile(tmp.file(backup)), c.content);
  }
  // the next change overwrites the bad file
  VariableMetaStore store(path);
  ASSERT_TRUE(store.load().ok());
  ASSERT_TRUE(store.update(0, named("ok")).ok());
  VariableMetaStore again(path);
  ASSERT_TRUE(again.load().ok());
  EXPECT_EQ(again.loadWarning(), "");
  EXPECT_EQ(again.get(0).name, "ok");
}

TEST(VariableMetaStore, FailedSaveIsReportedAndTheChangeStaysInMemory) {
  if (isRoot()) GTEST_SKIP() << "root writes everywhere";
  TempDir tmp;
  const std::string dir = tmp.file("variable");
  const std::string path = dir + "/variables_meta.json";
  VariableMetaStore store(path);
  ASSERT_TRUE(store.load().ok());
  ASSERT_TRUE(store.update(0, named("one")).ok());
  const std::string on_disk = readFile(path);
  ASSERT_EQ(::chmod(dir.c_str(), 0500), 0);
  Result<VarMeta> r = store.update(0, named("two"));
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kIo);
  EXPECT_EQ(r.message().rfind("Variable names were NOT saved (", 0), 0u) << r.message();
  EXPECT_EQ(store.get(0).name, "two");  // in memory
  EXPECT_EQ(store.revision(), 3u);      // and counted: clients refetch
  EXPECT_EQ(readFile(path), on_disk);
  // the disk works again: the same value is written now (the file is known to be stale)
  ASSERT_EQ(::chmod(dir.c_str(), 0700), 0);
  ASSERT_TRUE(store.update(0, named("two")).ok());
  EXPECT_EQ(store.revision(), 3u);
  EXPECT_EQ(json::parse(readFile(path))["meta"][0]["name"], "two");
}

TEST(VariableMetaStore, VariablesFileIsNotTouched) {
  TempDir tmp;
  const std::string values_path = tmp.file("variables.json");
  VariableStore values(values_path);
  ASSERT_TRUE(values.load().ok());
  ASSERT_TRUE(values.set(0, 5).ok());
  const std::string before = readFile(values_path);
  VariableMetaStore meta(tmp.file("variables_meta.json"));
  ASSERT_TRUE(meta.load().ok());
  ASSERT_TRUE(meta.update(0, named("Parts made")).ok());
  EXPECT_EQ(readFile(values_path), before);
  EXPECT_EQ(listDir(tmp.path()), (std::vector<std::string>{"variables.json", "variables_meta.json"}));
}
