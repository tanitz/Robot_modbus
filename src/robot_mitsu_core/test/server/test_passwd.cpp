// Round trip of the robot_mitsu_passwd tool (the executable next to this
// test binary, or $ROBOT_MITSU_PASSWD). Skipped when it was not built.
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <climits>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "robot_mitsu_core/server/auth.hpp"

using namespace rmc::server;

namespace {

std::string toolPath() {
  if (const char* env = std::getenv("ROBOT_MITSU_PASSWD"); env != nullptr && *env != '\0') return env;
  char self[PATH_MAX];
  const ssize_t n = ::readlink("/proc/self/exe", self, sizeof self - 1);
  if (n <= 0) return "";
  std::string dir(self, static_cast<size_t>(n));
  return dir.substr(0, dir.find_last_of('/')) + "/robot_mitsu_passwd";
}

struct RunResult {
  int code{-1};
  std::string out;  ///< stdout + stderr
};

/// Run the tool with `input` on stdin (via a file: no shell quoting of secrets in argv).
RunResult run(const std::string& dir, const std::string& args, const std::string& input, const std::string& env = "") {
  const std::string in = dir + "/stdin.txt";
  const std::string out = dir + "/out.txt";
  std::ofstream(in, std::ios::trunc) << input;
  const std::string cmd = env + "'" + toolPath() + "' " + args + " < '" + in + "' > '" + out + "' 2>&1";
  const int status = std::system(cmd.c_str());
  RunResult r;
  r.code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
  std::ifstream o(out);
  r.out.assign(std::istreambuf_iterator<char>(o), std::istreambuf_iterator<char>());
  ::unlink(in.c_str());
  return r;
}

int modeOf(const std::string& path) {
  struct stat st {};
  return ::stat(path.c_str(), &st) == 0 ? static_cast<int>(st.st_mode & 07777) : -1;
}

}  // namespace

TEST(PasswdTool, RoundTrip) {
  if (::access(toolPath().c_str(), X_OK) != 0)
    GTEST_SKIP() << "robot_mitsu_passwd not built (" << toolPath() << ")";
  const char* base = std::getenv("TMPDIR");
  std::string templ = std::string(base != nullptr && *base != '\0' ? base : "/tmp") + "/rmc_passwd_test_XXXXXX";
  ASSERT_NE(::mkdtemp(templ.data()), nullptr);
  const std::string dir = templ;
  const std::string file = dir + "/conf/users.json";
  const std::string f = "--file '" + file + "' --password-stdin ";
  const std::string pw = "Secret-Pass-1";

  RunResult r = run(dir, f + "add eng1 --role engineer", pw + "\n");
  EXPECT_EQ(r.code, 0) << r.out;
  EXPECT_EQ(r.out.find(pw), std::string::npos);
  EXPECT_EQ(modeOf(file), 0600);
  EXPECT_EQ(modeOf(dir + "/conf"), 0700);

  EXPECT_EQ(run(dir, f + "add eng1 --role engineer", pw + "\n").code, 1);  // exists
  EXPECT_EQ(run(dir, f + "add op1 --role operator", "short\n").code, 1);  // too short
  EXPECT_EQ(run(dir, f + "add op1", pw + "\n").code, 2);                   // no role
  EXPECT_EQ(run(dir, f + "add op1 --role king", pw + "\n").code, 2);
  EXPECT_EQ(run(dir, f + "frobnicate", "").code, 2);
  EXPECT_EQ(run(dir, f + "add op1 --password " + pw, "").code, 2);  // never from argv
  ASSERT_EQ(run(dir, f + "add op1 --role operator", "Operator-Pass\r\n").code, 0);

  r = run(dir, f + "list", "");
  EXPECT_EQ(r.code, 0);
  EXPECT_NE(r.out.find("eng1"), std::string::npos);
  EXPECT_NE(r.out.find("operator"), std::string::npos);

  EXPECT_EQ(run(dir, f + "verify eng1", pw + "\n").code, 0);
  r = run(dir, f + "verify eng1", "wrong-password\n");
  EXPECT_EQ(r.code, 1);
  EXPECT_EQ(r.out.find("wrong-password"), std::string::npos);
  EXPECT_EQ(run(dir, f + "verify op1", "Operator-Pass\n").code, 0);  // the CR was stripped

  ASSERT_EQ(run(dir, f + "passwd op1", "Changed-Pass-2\n").code, 0);
  EXPECT_EQ(run(dir, f + "verify op1", "Operator-Pass\n").code, 1);
  EXPECT_EQ(run(dir, f + "verify op1", "Changed-Pass-2\n").code, 0);

  ASSERT_EQ(run(dir, f + "role op1 viewer", "").code, 0);
  EXPECT_EQ(run(dir, f + "role eng1 viewer", "").code, 1);  // last engineer
  ASSERT_EQ(run(dir, f + "disable op1", "").code, 0);
  EXPECT_EQ(run(dir, f + "verify op1", "Changed-Pass-2\n").code, 1);
  ASSERT_EQ(run(dir, f + "enable op1", "").code, 0);
  EXPECT_EQ(run(dir, f + "remove eng1", "").code, 1);  // last engineer
  ASSERT_EQ(run(dir, f + "remove op1", "").code, 0);
  EXPECT_EQ(run(dir, f + "remove op1", "").code, 1);

  // the core reads what the tool wrote
  UserDb db(file);
  ASSERT_TRUE(db.load().ok);
  ASSERT_EQ(db.list().size(), 1u);
  EXPECT_EQ(db.verify("eng1", pw), Role::Engineer);
  std::ifstream in(file);
  const std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  EXPECT_EQ(content.find(pw), std::string::npos);

  // without --file the default comes from $ROBOT_MITSU_USERS
  const std::string env_file = dir + "/env/users.json";
  r = run(dir, "--password-stdin add v1 --role viewer", pw + "\n", "ROBOT_MITSU_USERS='" + env_file + "' ");
  EXPECT_EQ(r.code, 0) << r.out;
  EXPECT_EQ(modeOf(env_file), 0600);

  const std::string cleanup = "rm -rf '" + dir + "'";
  if (std::system(cleanup.c_str()) != 0) ADD_FAILURE() << "cleanup";
}
