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

#include "xcdr_context.hpp"

#include <cstring>
#include <limits>
#include <new>

#include "fastcdr/Cdr.h"
#include "fastdds/rtps/common/SerializedPayload.hpp"

#include "rcutils/error_handling.h"
#include "rmw/error_handling.h"
#include "rmw/impl/cpp/macros.hpp"
#include "rmw/rmw.h"
#include "rmw_fastrtps_shared_cpp/TypeSupport.hpp"
#include "rosidl_typesupport_xcdr_c/message_type_support.h"
#include "rosidl_typesupport_xcdr_cpp/identifier.hpp"
#include "rosidl_typesupport_xcdr_cpp/message_type_support.hpp"

namespace rmw_fastrtps_shared_cpp
{

std::shared_ptr<XcdrContext>
XcdrContext::create(
  const rosidl_message_type_support_t * type_support,
  const rosidl_runtime_c__message_context_t * context,
  bool is_writer, bool * unsupported)
{
  if (unsupported) {
    *unsupported = false;
  }
  if (!type_support) {
    RMW_SET_ERROR_MSG("XCDR type support is null");
    return nullptr;
  }
  const auto * base = type_support;
  constexpr char prefix[] = "rosidl_typesupport_xcdr_";
  if (!base->typesupport_identifier ||
    std::strncmp(base->typesupport_identifier, prefix, sizeof(prefix) - 1) != 0)
  {
    if (!type_support->func) {
      RMW_SET_ERROR_MSG("type support has no dispatch function");
      return nullptr;
    }
    base = get_message_typesupport_handle(type_support, "rosidl_typesupport_xcdr_cpp");
    if (!base) {
      rcutils_reset_error();
      base = get_message_typesupport_handle(type_support, "rosidl_typesupport_xcdr_c");
    }
  }
  if (!base) {
    if (!rcutils_error_is_set()) {
      RMW_SET_ERROR_MSG("XCDR type support not found");
    }
    return nullptr;
  }
  const auto * callbacks = static_cast<const rosidl_message_xcdr_type_support_t *>(base->data);
  if (!callbacks) {
    RMW_SET_ERROR_MSG("XCDR type support callbacks are null");
    return nullptr;
  }
  if (!callbacks->supports_region_loans) {
    if (unsupported) {
      *unsupported = true;
      return nullptr;
    }
    RMW_SET_ERROR_MSG("XCDR contexts require unkeyed region-view type support");
    return nullptr;
  }
  std::shared_ptr<XcdrContext> result;
  try {
    result = std::make_shared<XcdrContext>();
  } catch (const std::bad_alloc &) {
    RMW_SET_ERROR_MSG("failed to allocate XCDR context");
    return nullptr;
  }
  result->base = base;
  result->writer = is_writer;
  if (context) {
    const auto & constraints = context->constraints;
    if (constraints.max_string_length || constraints.max_total_size) {
      RMW_SET_ERROR_MSG("XCDR blanket constraints are not supported");
      return nullptr;
    }
    if (constraints.strict && !constraints.type_specific) {
      RMW_SET_ERROR_MSG("strict XCDR constraints require type-specific constraints");
      return nullptr;
    }
    if (constraints.type_specific || constraints.max_string_length ||
      constraints.max_total_size || constraints.strict)
    {
      rosidl_message_type_support_t * constrained;
      try {
        constrained = rosidl_typesupport_xcdr_c_create_constrained_message_type_support(
          base, &constraints);
      } catch (const std::bad_alloc &) {
        RMW_SET_ERROR_MSG("failed to allocate constrained XCDR type support");
        return nullptr;
      }
      if (!constrained) {
        return nullptr;
      }
      try {
        result->constrained.reset(
          constrained, rosidl_typesupport_xcdr_c_destroy_constrained_message_type_support);
      } catch (const std::bad_alloc &) {
        RMW_SET_ERROR_MSG("failed to retain XCDR constraints");
        return nullptr;
      }
    }
  }
  size_t size = 0;
  if (RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_get_expected_size(result->handle(), &size)) {
    return nullptr;
  }
  if (size > std::numeric_limits<uint32_t>::max()) {
    RMW_SET_ERROR_MSG("XCDR message size exceeds Fast DDS limits");
    return nullptr;
  }
  if (is_writer) {
    bool bounded = false;
    if (std::strcmp(result->handle()->typesupport_identifier,
        rosidl_typesupport_xcdr_cpp__identifier) == 0 &&
      rosidl_typesupport_xcdr_cpp::region_layout_is_bounded(
        result->handle(), &bounded) != RCUTILS_RET_OK)
    {
      return nullptr;
    }
    if (!bounded) {
      size = 0;
    }
  }
  result->max_size = static_cast<uint32_t>(size);
  return result;
}

rmw_ret_t
create_xcdr_refinement(
  const std::shared_ptr<XcdrContext> & endpoint,
  const rosidl_runtime_c__message_context_t * context,
  std::shared_ptr<XcdrContext> & refinement)
{
  refinement.reset();
  if (!context) {
    return RMW_RET_OK;
  }
  auto candidate = context->constraints;
  const auto * baseline = rosidl_typesupport_xcdr_c_get_constraints(endpoint->handle());
  if (baseline) {
    if (!candidate.type_specific) {
      candidate.type_specific = baseline->type_specific;
    }
    if (!candidate.max_string_length) {
      candidate.max_string_length = baseline->max_string_length;
    }
    if (!candidate.max_total_size) {
      candidate.max_total_size = baseline->max_total_size;
    }
    candidate.strict = candidate.strict || baseline->strict;
    if (!rosidl_typesupport_xcdr_c_compare_constraints(
        endpoint->base, &candidate, baseline, nullptr, nullptr))
    {
      RMW_SET_ERROR_MSG("loan constraints are looser than endpoint baseline");
      return RMW_RET_INVALID_ARGUMENT;
    }
  }
  rosidl_runtime_c__message_context_t effective{candidate};
  refinement = XcdrContext::create(endpoint->base, &effective, endpoint->writer);
  return refinement ? RMW_RET_OK : RMW_RET_ERROR;
}

bool
TypeSupport::serialize_ctx(
  const std::shared_ptr<Context> & context, const void * data,
  eprosima::fastdds::rtps::SerializedPayload_t & payload,
  eprosima::fastdds::dds::DataRepresentationId_t representation)
{
  auto xcdr = std::dynamic_pointer_cast<XcdrContext>(context);
  if (!xcdr) {
    return serialize(data, payload, representation);
  }
  if (representation != eprosima::fastdds::dds::XCDR_DATA_REPRESENTATION) {
    RMW_SET_ERROR_MSG("XCDR views require XCDR v1");
    return false;
  }
  if (!data) {
    RMW_SET_ERROR_MSG("serialized data is null");
    return false;
  }
  const auto * serialized = static_cast<const SerializedData *>(data);
  if (serialized->type == FASTDDS_SERIALIZED_DATA_TYPE_CDR_BUFFER) {
    return serialize(data, payload, representation);
  }
  if (serialized->type != FASTDDS_SERIALIZED_DATA_TYPE_ROS_MESSAGE || !serialized->data) {
    RMW_SET_ERROR_MSG("invalid XCDR message");
    return false;
  }
  const auto * constraints = rosidl_typesupport_xcdr_c_get_constraints(xcdr->handle());
  if (constraints && RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_validate_message(
      xcdr->handle(), constraints, serialized->data, nullptr, nullptr))
  {
    if (!rmw_error_is_set()) {
      RMW_SET_ERROR_MSG("XCDR message violates its constraints");
    }
    return false;
  }
  size_t size = 0;
  if (RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_get_message_size(
      xcdr->handle(), serialized->data, &size))
  {
    return false;
  }
  if (size > payload.max_size || size > std::numeric_limits<uint32_t>::max()) {
    RMW_SET_ERROR_MSG("XCDR payload buffer is too small");
    return false;
  }
  rosidl_memory_region_t region{{payload.data, 0}, size};
  if (RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_serialize_message_into(
      xcdr->handle(), serialized->data, region))
  {
    return false;
  }
  payload.length = static_cast<uint32_t>(size);
  payload.encapsulation = payload.data[1] == CDR_LE ? CDR_LE : CDR_BE;
  return true;
}

bool
TypeSupport::deserialize_ctx(
  const std::shared_ptr<Context> & context,
  eprosima::fastdds::rtps::SerializedPayload_t & payload, void * data)
{
  auto xcdr = std::dynamic_pointer_cast<XcdrContext>(context);
  if (!xcdr) {
    return deserialize(payload, data);
  }
  if (!data) {
    RMW_SET_ERROR_MSG("deserialized data is null");
    return false;
  }
  auto * serialized = static_cast<SerializedData *>(data);
  if (serialized->type == FASTDDS_SERIALIZED_DATA_TYPE_CDR_BUFFER) {
    return deserialize(payload, data);
  }
  rosidl_memory_region_t region{{payload.data, 0}, payload.length};
  if (serialized->type == FASTDDS_SERIALIZED_DATA_TYPE_XCDR_LOAN) {
    if (serialized->data) {
      RMW_SET_ERROR_MSG("XCDR loan holder still contains a view");
      return false;
    }
    return RCUTILS_RET_OK == rosidl_typesupport_xcdr_c_cast_message_at(
      xcdr->handle(), region, &serialized->data);
  }
  if (serialized->type != FASTDDS_SERIALIZED_DATA_TYPE_ROS_MESSAGE || !serialized->data) {
    RMW_SET_ERROR_MSG("invalid XCDR message");
    return false;
  }
  if (RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_deserialize_message_from(
      xcdr->handle(), region, serialized->data))
  {
    return false;
  }
  const auto * constraints = rosidl_typesupport_xcdr_c_get_constraints(xcdr->handle());
  if (constraints && RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_validate_message(
      xcdr->handle(), constraints, serialized->data, nullptr, nullptr))
  {
    if (!rmw_error_is_set()) {
      RMW_SET_ERROR_MSG("XCDR message violates its constraints");
    }
    return false;
  }
  return true;
}

uint32_t
TypeSupport::calculate_serialized_size_ctx(
  const std::shared_ptr<Context> & context, const void * data,
  eprosima::fastdds::dds::DataRepresentationId_t representation)
{
  auto xcdr = std::dynamic_pointer_cast<XcdrContext>(context);
  if (!xcdr) {
    return calculate_serialized_size(data, representation);
  }
  if (representation != eprosima::fastdds::dds::XCDR_DATA_REPRESENTATION || !data) {
    RMW_SET_ERROR_MSG("invalid XCDR representation or data");
    return 0;
  }
  const auto * serialized = static_cast<const SerializedData *>(data);
  if (serialized->type == FASTDDS_SERIALIZED_DATA_TYPE_CDR_BUFFER) {
    return calculate_serialized_size(data, representation);
  }
  if (serialized->type != FASTDDS_SERIALIZED_DATA_TYPE_ROS_MESSAGE || !serialized->data) {
    RMW_SET_ERROR_MSG("invalid XCDR message");
    return 0;
  }
  size_t size = 0;
  if (RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_get_message_size(
      xcdr->handle(), serialized->data, &size))
  {
    return 0;
  }
  if (size > std::numeric_limits<uint32_t>::max()) {
    RMW_SET_ERROR_MSG("XCDR message size exceeds Fast DDS limits");
    return 0;
  }
  return static_cast<uint32_t>(size);
}

void *
TypeSupport::create_data_ctx(const std::shared_ptr<Context> & context)
{
  if (!std::dynamic_pointer_cast<XcdrContext>(context)) {
    return create_data();
  }
  return new (std::nothrow) SerializedData{
    FASTDDS_SERIALIZED_DATA_TYPE_XCDR_LOAN, nullptr, nullptr};
}

void
TypeSupport::delete_data_ctx(const std::shared_ptr<Context> & context, void * data)
{
  auto xcdr = std::dynamic_pointer_cast<XcdrContext>(context);
  if (!xcdr) {
    delete_data(data);
    return;
  }
  auto * serialized = static_cast<SerializedData *>(data);
  if (serialized) {
    if (serialized->data) {
      rosidl_typesupport_xcdr_c_destroy_message(xcdr->handle(), serialized->data);
    }
    delete serialized;
  }
}

bool
TypeSupport::is_bounded_ctx(const std::shared_ptr<Context> & context) const
{
  auto xcdr = std::dynamic_pointer_cast<XcdrContext>(context);
  return xcdr ? xcdr->writer && xcdr->max_size > 0 : is_bounded();
}

bool
TypeSupport::is_plain_ctx(
  const std::shared_ptr<Context> & context,
  eprosima::fastdds::dds::DataRepresentationId_t rep) const
{
  auto xcdr = std::dynamic_pointer_cast<XcdrContext>(context);
  return xcdr ?
         xcdr->writer && xcdr->max_size > 0 &&
         rep == eprosima::fastdds::dds::XCDR_DATA_REPRESENTATION : is_plain(rep);
}

uint32_t
TypeSupport::get_max_serialized_size_ctx(const std::shared_ptr<Context> & context)
{
  auto xcdr = std::dynamic_pointer_cast<XcdrContext>(context);
  return xcdr && xcdr->writer && xcdr->max_size ? xcdr->max_size : max_serialized_type_size;
}

}  // namespace rmw_fastrtps_shared_cpp

extern "C"
rmw_ret_t
rmw_region_loan_type_support_available(
  rmw_region_loan_role_t role,
  const rosidl_message_type_support_t * first_type,
  const rosidl_runtime_c__message_context_t * first_context,
  const rosidl_message_type_support_t * second_type,
  const rosidl_runtime_c__message_context_t * second_context,
  bool * available)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(first_type, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(available, RMW_RET_INVALID_ARGUMENT);
  const bool topic = role == RMW_REGION_LOAN_PUBLISHER || role == RMW_REGION_LOAN_SUBSCRIPTION;
  if (topic ? (second_type || second_context) :
    ((role != RMW_REGION_LOAN_CLIENT && role != RMW_REGION_LOAN_SERVICE) || !second_type))
  {
    RMW_SET_ERROR_MSG("invalid region loan role or type arguments");
    return RMW_RET_INVALID_ARGUMENT;
  }
  const bool first_writer = role == RMW_REGION_LOAN_PUBLISHER || role == RMW_REGION_LOAN_CLIENT;
  bool unsupported = false;
  auto first = rmw_fastrtps_shared_cpp::XcdrContext::create(
    first_type, first_context, first_writer, &unsupported);
  if (!first && !unsupported) {
    return RMW_RET_ERROR;
  }
  bool supported = first && (!first_writer || first->max_size);
  if (!topic) {
    const bool second_writer = role == RMW_REGION_LOAN_SERVICE;
    auto second = rmw_fastrtps_shared_cpp::XcdrContext::create(
      second_type, second_context, second_writer, &unsupported);
    if (!second) {
      if (unsupported) {
        *available = false;
        return RMW_RET_OK;
      }
      return RMW_RET_ERROR;
    }
    supported = supported && (!second_writer || second->max_size);
  }
  *available = supported;
  return RMW_RET_OK;
}
