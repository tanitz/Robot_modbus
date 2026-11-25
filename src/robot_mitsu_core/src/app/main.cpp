// robot_mitsu_core executable. All logic lives in rmc_app (coreMain) so that
// it can be tested; this file stays this small.
#include "robot_mitsu_core/app/core_app.hpp"

int main(int argc, char** argv) { return rmc::app::coreMain(argc, argv); }
