// Skeleton test of the store module. The store implementer adds real tests
// next to this file and may delete it. RMC_WORKSPACE_DIR points at the
// workspace root, whose programs/ and variable/ hold real data files to load.
#include <gtest/gtest.h>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/store/fs_util.hpp"
#include "robot_mitsu_core/store/json_api.hpp"
#include "robot_mitsu_core/store/json_file.hpp"
#include "robot_mitsu_core/store/point_store.hpp"
#include "robot_mitsu_core/store/program_store.hpp"
#include "robot_mitsu_core/store/validate.hpp"
#include "robot_mitsu_core/store/variable_store.hpp"

using namespace rmc::store;

TEST(StoreSkeleton, StepTypeNames) {
  EXPECT_STREQ(stepTypeName(StepType::SetVar), "SET_VAR");
  ASSERT_TRUE(stepTypeFromName("WAIT_IN").has_value());
  EXPECT_EQ(*stepTypeFromName("WAIT_IN"), StepType::WaitIn);
  EXPECT_FALSE(stepTypeFromName("MOVEC").has_value());
}

TEST(StoreSkeleton, VarOpsAndCompare) {
  EXPECT_EQ(applyVarOp("+=", 5, 2), 7);
  EXPECT_EQ(applyVarOp("-=", 5, 2), 3);
  EXPECT_EQ(applyVarOp("=", 5, 2), 2);
  EXPECT_TRUE(compareVar(">=", 3, 3));
  EXPECT_FALSE(compareVar("!=", 3, 3));
}

TEST(StoreSkeleton, PointRefHelpers) {
  Program p;
  p.steps.resize(3);
  p.steps[0].point_ref = "A";
  p.steps[2].point_ref = "A";
  EXPECT_EQ(countPointRef(p, "A"), 2);
  EXPECT_EQ(renamePointRef(p, "A", "B"), 2);
  EXPECT_EQ(countPointRef(p, "B"), 2);
}
