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

#ifndef KOCH2__REQUEST_KEYS_HPP_
#define KOCH2__REQUEST_KEYS_HPP_

// The blackboard keys that a generate_bt/fix_bt request of a step lists for the BT builder.
//
// A key is listed as available when it held a value when the step started. BehaviorTree.CPP
// creates an entry, with the type of the port and no value, for every key a tree binds to a port
// when it loads, so an entry alone does not mean that a tree wrote the key. Not listed: the keys
// private to the BT library or the executor (leading underscore, the failure reports, the `{key}`
// aliases), the keys present before the initial items were loaded, and the step's own declared
// outputs (the step must write them). A key that has a typed entry without being available is
// reported with its type only: a tree that binds it must use that type, or the library refuses to
// load the tree or fails when the key is written.

#include <algorithm>
#include <mutex>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "behaviortree_cpp/blackboard.h"

namespace koch2
{

struct RequestKeys
{
  std::vector<std::string> available;
  std::vector<std::pair<std::string, std::string>> available_types;  // (key, type)
  std::vector<std::pair<std::string, std::string>> other_types;      // typed, not available
};

/// The keys of a blackboard whose entry holds a value
inline std::set<std::string> keys_with_value(const BT::Blackboard & blackboard)
{
  std::set<std::string> out;
  for (const auto & key : blackboard.getKeys()) {
    std::string key_str{key.data(), key.size()};
    if (auto entry = blackboard.getEntry(key_str)) {
      std::scoped_lock lock(entry->entry_mutex);
      if (!entry->value.empty()) {
        out.insert(key_str);
      }
    }
  }
  return out;
}

/// The keys of the blackboard that are private to the BT library or the executor
inline bool private_blackboard_key(const std::string & key)
{
  return key.empty() || key[0] == '_' || key == "bt_last_failure" ||
         key == "bt_last_failure_code" || (key.front() == '{' && key.back() == '}');
}

/// The keys of a step's request (see above). step_start_keys: keys_with_value when the step started
inline RequestKeys request_keys(
  const BT::Blackboard & blackboard, const std::vector<std::string> & initial_keys,
  const std::set<std::string> & step_start_keys, const std::set<std::string> & own_outputs)
{
  RequestKeys out;
  for (const auto & key : blackboard.getKeys()) {
    std::string key_str{key.data(), key.size()};
    if (private_blackboard_key(key_str) ||
      std::find(initial_keys.begin(), initial_keys.end(), key_str) != initial_keys.end())
    {
      continue;
    }
    auto entry = blackboard.getEntry(key_str);
    if (!entry) {
      continue;
    }
    std::string type_name;
    bool has_value = false;
    {
      std::scoped_lock lock(entry->entry_mutex);
      has_value = !entry->value.empty();
      if (entry->info.isStronglyTyped()) {
        type_name = entry->info.typeName();
      }
    }
    if (has_value && step_start_keys.count(key_str) && !own_outputs.count(key_str)) {
      out.available.push_back(key_str);
      if (!type_name.empty()) {
        out.available_types.emplace_back(key_str, type_name);
      }
    } else if (!type_name.empty()) {
      out.other_types.emplace_back(key_str, type_name);
    }
  }
  return out;
}

}  // namespace koch2

#endif  // KOCH2__REQUEST_KEYS_HPP_
