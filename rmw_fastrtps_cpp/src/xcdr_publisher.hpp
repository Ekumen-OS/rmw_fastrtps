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

#ifndef XCDR_PUBLISHER_HPP_
#define XCDR_PUBLISHER_HPP_

#include "rmw/rmw.h"
#include "rmw_fastrtps_shared_cpp/custom_publisher_info.hpp"

namespace rmw_fastrtps_cpp
{

rmw_ret_t borrow_xcdr_message(
  CustomPublisherInfo * info, const rosidl_message_type_support_t * type_support,
  const rosidl_runtime_c__message_context_t * context, void ** message);

rmw_ret_t return_xcdr_message(
  CustomPublisherInfo * info, void * message, bool * consumed = nullptr);

rmw_ret_t prepare_xcdr_message(
  CustomPublisherInfo * info, void ** message, void ** sample);

rmw_ret_t finish_xcdr_sample(CustomPublisherInfo * info, void * sample, bool sent);
rmw_ret_t cleanup_xcdr_writer_loans(CustomPublisherInfo * info);

rmw_ret_t publish_xcdr_message(
  const rmw_publisher_t * publisher, CustomPublisherInfo * info, void ** message);

}  // namespace rmw_fastrtps_cpp

#endif  // XCDR_PUBLISHER_HPP_
