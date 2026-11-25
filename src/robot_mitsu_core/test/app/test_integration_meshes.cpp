// Integration round: the robot meshes of an install made with
// `colcon build --symlink-install` are SYMLINKS into the source tree. The
// server's static mount refuses a file whose real path leaves the mount
// directory, so all of them were 404 and the 3D view had no robot. CoreApp
// now serves the meshes present at start-up as explicit file routes.
// Starts the REAL HttpServer on a free loopback port.
#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <string>

#include "fakes.hpp"

using namespace rmc;
using namespace rmc::apptest;

namespace {

std::string httpGet(int port, const std::string& path) {
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(static_cast<uint16_t>(port));
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (::connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) {
    ::close(fd);
    return "";
  }
  const std::string req = "GET " + path + " HTTP/1.1\r\nHost: 127.0.0.1:" + std::to_string(port) +
                          "\r\nConnection: close\r\n\r\n";
  (void)!::write(fd, req.data(), req.size());
  std::string out;
  char buf[4096];
  for (;;) {
    const ssize_t n = ::read(fd, buf, sizeof(buf));
    if (n <= 0) break;
    out.append(buf, static_cast<size_t>(n));
  }
  ::close(fd);
  return out;
}

void writeFile(const std::string& path, const std::string& text) { std::ofstream(path) << text; }

}  // namespace

TEST(IntegrationMeshes, SymlinkedMeshesAreServedAndNothingElse) {
  TempDir dir;
  namespace fs = std::filesystem;
  const std::string src = dir.path() + "/src_meshes";
  const std::string meshes = dir.path() + "/install_meshes";
  const std::string web = dir.path() + "/web";
  fs::create_directories(src);
  fs::create_directories(meshes);
  fs::create_directories(web);
  writeFile(src + "/link1.STL", "solid link1\nendsolid\n");
  writeFile(dir.path() + "/secret.txt", "not a mesh");
  fs::create_symlink(src + "/link1.STL", meshes + "/link1.STL");  // as --symlink-install does
  writeFile(meshes + "/plain.stl", "solid plain\nendsolid\n");
  writeFile(web + "/index.html", "<!doctype html><title>t</title>");
  writeFile(dir.path() + "/robot.urdf", "<robot name='r'/>");

  FakePlc plc;
  test::ToyPlanner planner;
  test::ToyPoseSource pose{plc};
  FakeData data;
  FakeMotion motion;
  FakeSeq seq;
  app::CoreConfig config = app::defaultConfig();
  config.paths.data_dir = dir.path() + "/data";
  config.paths.meshes_dir = meshes;
  config.paths.urdf_file = dir.path() + "/robot.urdf";
  config.server.web_root = web;
  config.server.port = 0;
  config.server.users_file = dir.path() + "/users.json";
  config.server.local_role = "viewer";
  app::CoreAppOptions options;
  options.start_server = true;
  options.spin_node = false;
  options.plc = &plc;
  options.planner = &planner;
  options.pose = &pose;
  options.ports.data = &data;
  options.ports.motion = &motion;
  options.ports.seq = &seq;
  app::CoreApp core(config, nullptr, options);
  ASSERT_TRUE(core.init().ok());
  const int port = core.serverPort();
  ASSERT_GT(port, 0);

  const std::string linked = httpGet(port, "/robot/meshes/link1.STL");
  EXPECT_NE(linked.find("200 OK"), std::string::npos) << linked.substr(0, 200);
  EXPECT_NE(linked.find("solid link1"), std::string::npos);
  EXPECT_NE(linked.find("model/stl"), std::string::npos) << "content type by the (upper-case) extension";
  const std::string plain = httpGet(port, "/robot/meshes/plain.stl");
  EXPECT_NE(plain.find("200 OK"), std::string::npos) << plain.substr(0, 200);
  // nothing outside the directory, no traversal, no unknown name
  EXPECT_NE(httpGet(port, "/robot/meshes/../secret.txt").find("404"), std::string::npos);
  EXPECT_NE(httpGet(port, "/robot/meshes/%2e%2e/secret.txt").find("404"), std::string::npos);
  EXPECT_NE(httpGet(port, "/robot/meshes/nothere.STL").find("404"), std::string::npos);
  EXPECT_NE(httpGet(port, "/robot/urdf").find("200 OK"), std::string::npos);
  core.shutdown();
}
