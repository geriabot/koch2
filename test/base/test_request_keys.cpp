// Copyright 2026 Rodrigo Pérez-Rodríguez
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <algorithm>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "koch2/request_keys.hpp"

namespace
{

// A node with a bool output that it never writes (it fails at once), and one that writes it
BT::NodeStatus fail_without_writing(BT::TreeNode &)
{
  return BT::NodeStatus::FAILURE;
}

BT::NodeStatus write_true(BT::TreeNode & self)
{
  self.setOutput("flag", true);
  return BT::NodeStatus::SUCCESS;
}

class RequestKeysTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    factory_.registerSimpleAction("Unsure", fail_without_writing, {BT::OutputPort<bool>("flag")});
    factory_.registerSimpleAction("Sure", write_true, {BT::OutputPort<bool>("flag")});
    blackboard_ = BT::Blackboard::create();
    blackboard_->set("node_parameter", 1);           // present before the initial items
    initial_ = {"node_parameter"};
    blackboard_->set("seeded", std::string("value"));  // an initial item
  }

  /// Loads and runs a tree on the blackboard (an earlier step)
  void run(const std::string & body)
  {
    auto tree = factory_.createTreeFromText(
      "<root BTCPP_format=\"4\"><BehaviorTree ID=\"T\">" + body + "</BehaviorTree></root>",
      blackboard_);
    tree.tickWhileRunning();
  }

  static bool has(const std::vector<std::string> & keys, const std::string & key)
  {
    return std::find(keys.begin(), keys.end(), key) != keys.end();
  }

  static bool has_type(
    const std::vector<std::pair<std::string, std::string>> & typed, const std::string & key,
    const std::string & type)
  {
    return std::find(typed.begin(), typed.end(), std::make_pair(key, type)) != typed.end();
  }

  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr blackboard_;
  std::vector<std::string> initial_;
};

TEST_F(RequestKeysTest, AKeyThatATreeOnlyBoundIsNotAvailableButKeepsItsType)
{
  run("<Unsure flag=\"{pending}\"/>");
  ASSERT_NE(blackboard_->getEntry("pending"), nullptr);  // the library created the entry
  const auto keys = koch2::request_keys(
    *blackboard_, initial_, koch2::keys_with_value(*blackboard_), {});
  EXPECT_FALSE(has(keys.available, "pending"));
  EXPECT_TRUE(has_type(keys.other_types, "pending", "bool"));
  EXPECT_TRUE(has(keys.available, "seeded"));
  EXPECT_FALSE(has(keys.available, "node_parameter"));
}

TEST_F(RequestKeysTest, AKeyThatATreeWroteIsAvailableWithItsType)
{
  run("<Sure flag=\"{done}\"/>");
  const auto keys = koch2::request_keys(
    *blackboard_, initial_, koch2::keys_with_value(*blackboard_), {});
  EXPECT_TRUE(has(keys.available, "done"));
  EXPECT_TRUE(has_type(keys.available_types, "done", "bool"));
}

TEST_F(RequestKeysTest, TheStepsOwnOutputsAreNeverAvailable)
{
  run("<Sure flag=\"{result}\"/>");
  const auto keys = koch2::request_keys(
    *blackboard_, initial_, koch2::keys_with_value(*blackboard_), {"result"});
  EXPECT_FALSE(has(keys.available, "result"));
  EXPECT_TRUE(has_type(keys.other_types, "result", "bool"));
}

TEST_F(RequestKeysTest, AKeyWrittenAfterTheStepStartedIsNotAvailableToItsFix)
{
  const auto at_start = koch2::keys_with_value(*blackboard_);
  run("<Sure flag=\"{partial}\"/>");  // a failed attempt of the same step wrote it
  const auto keys = koch2::request_keys(*blackboard_, initial_, at_start, {});
  EXPECT_FALSE(has(keys.available, "partial"));
  EXPECT_TRUE(has_type(keys.other_types, "partial", "bool"));
  EXPECT_TRUE(has(keys.available, "seeded"));
}

TEST_F(RequestKeysTest, PrivateKeysAreNeverListed)
{
  blackboard_->set("_llm_trace_label", std::string("step"));
  blackboard_->set("bt_last_failure", std::string("x"));
  blackboard_->set("bt_last_failure_code", std::string("x"));
  blackboard_->set("{seeded}", std::string("value"));
  const auto keys = koch2::request_keys(
    *blackboard_, initial_, koch2::keys_with_value(*blackboard_), {});
  for (const auto & key : {"_llm_trace_label", "bt_last_failure", "bt_last_failure_code",
      "{seeded}"})
  {
    EXPECT_FALSE(has(keys.available, key)) << key;
    EXPECT_FALSE(has_type(keys.other_types, key, "std::string")) << key;
  }
  EXPECT_EQ(keys.available, std::vector<std::string>{"seeded"});
}

}  // namespace
