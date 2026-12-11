#include <gtest/gtest.h>
#include <plan_manage/recovery_gate.h>

TEST(RecoveryGate, OnlyCurrentLatchedIdCanResolve)
{
  scan_planner::RecoveryGate gate;
  gate.seed(100);
  EXPECT_FALSE(gate.matches(0));
  ASSERT_TRUE(gate.begin());
  const auto first = gate.id();
  EXPECT_EQ(first, 101u);
  EXPECT_FALSE(gate.begin());
  EXPECT_EQ(gate.id(), first);
  EXPECT_FALSE(gate.resolve(first + 1));
  EXPECT_TRUE(gate.waiting());
  EXPECT_TRUE(gate.resolve(first));
  EXPECT_FALSE(gate.waiting());
  EXPECT_FALSE(gate.resolve(first));
  ASSERT_TRUE(gate.begin());
  EXPECT_GT(gate.id(), first);
  EXPECT_FALSE(gate.matches(first));
}

TEST(RecoveryGate, ResetKeepsOldRepliesInvalid)
{
  scan_planner::RecoveryGate gate;
  ASSERT_TRUE(gate.begin());
  const auto cancelled = gate.id();
  gate.cancel();
  EXPECT_FALSE(gate.resolve(cancelled));
  ASSERT_TRUE(gate.begin());
  EXPECT_GT(gate.id(), cancelled);
  EXPECT_FALSE(gate.resolve(cancelled));
}
