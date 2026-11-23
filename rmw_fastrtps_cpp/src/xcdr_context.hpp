// Copyright 2026 Ekumen Inc.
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

#ifndef XCDR_CONTEXT_HPP_
#define XCDR_CONTEXT_HPP_

#include <cstdint>
#include <memory>

#include "fastdds/dds/topic/TopicDataType.hpp"
#include "rosidl_runtime_c/message_context.h"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rmw/types.h"
#include "rmw_fastrtps_cpp/visibility_control.h"

namespace rmw_fastrtps_shared_cpp
{

struct RMW_FASTRTPS_CPP_PUBLIC XcdrContext : eprosima::fastdds::dds::TopicDataType::Context
{
  static std::shared_ptr<XcdrContext> create(
    const rosidl_message_type_support_t * type_support,
    const rosidl_runtime_c__message_context_t * context,
    bool writer, bool * unsupported = nullptr);

  const rosidl_message_type_support_t * handle() const
  {
    return constrained ? constrained.get() : base;
  }

  const rosidl_message_type_support_t * base{nullptr};
  std::shared_ptr<rosidl_message_type_support_t> constrained;
  uint32_t max_size{0};
  bool writer{false};
};

RMW_FASTRTPS_CPP_PUBLIC
rmw_ret_t create_xcdr_refinement(
  const std::shared_ptr<XcdrContext> & endpoint,
  const rosidl_runtime_c__message_context_t * context,
  std::shared_ptr<XcdrContext> & refinement);

}  // namespace rmw_fastrtps_shared_cpp

#endif  // XCDR_CONTEXT_HPP_
