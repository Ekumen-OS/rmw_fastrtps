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

#include "xcdr_publisher.hpp"

#include <memory>
#include <new>
#include <utility>

#include "fastdds/rtps/common/SerializedPayload.hpp"
#include "rmw/error_handling.h"
#include "rosidl_typesupport_xcdr_c/message_type_support.h"
#include "tracetools/tracetools.h"
#include "xcdr_context.hpp"

namespace rmw_fastrtps_cpp
{
namespace
{

rmw_ret_t discard(CustomPublisherInfo * info, void * sample)
{
  if (eprosima::fastdds::dds::RETCODE_OK != info->data_writer_->discard_loan(sample)) {
    RMW_SET_ERROR_MSG("failed to return XCDR writer loan");
    return RMW_RET_ERROR;
  }
  return RMW_RET_OK;
}

}  // namespace

rmw_ret_t
borrow_xcdr_message(
  CustomPublisherInfo * info, const rosidl_message_type_support_t * type_support,
  const rosidl_runtime_c__message_context_t * context, void ** message)
{
  auto endpoint = info->xcdr_context_;
  auto requested = rmw_fastrtps_shared_cpp::XcdrContext::create(type_support, nullptr, true);
  if (!requested) {
    return RMW_RET_ERROR;
  }
  if (requested->base != endpoint->base) {
    RMW_SET_ERROR_MSG("loan type does not match publisher type");
    return RMW_RET_INVALID_ARGUMENT;
  }
  std::shared_ptr<rmw_fastrtps_shared_cpp::XcdrContext> refinement;
  auto ret = rmw_fastrtps_shared_cpp::create_xcdr_refinement(endpoint, context, refinement);
  if (ret != RMW_RET_OK) {
    return ret;
  }
  if (!endpoint->max_size) {
    RMW_SET_ERROR_MSG("XCDR writer has no bounded loan storage");
    return RMW_RET_UNSUPPORTED;
  }
  void * sample = nullptr;
  if (eprosima::fastdds::dds::RETCODE_OK != info->data_writer_->loan_sample(
      sample, eprosima::fastdds::dds::DataWriter::LoanInitializationKind::ZERO_LOAN_INITIALIZATION))
  {
    RMW_SET_ERROR_MSG("failed to borrow XCDR writer loan");
    return RMW_RET_ERROR;
  }
  auto * blob = static_cast<uint8_t *>(sample) -
    eprosima::fastdds::rtps::SerializedPayload_t::representation_header_size;
  rosidl_memory_region_t region{{blob, 0}, endpoint->max_size};
  void * view = nullptr;
  if (RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_construct_message_at(
      endpoint->handle(), region, &view))
  {
    if (RMW_RET_OK != discard(info, sample)) {
      return RMW_RET_ERROR;
    }
    return RMW_RET_ERROR;
  }
  bool inserted = false;
  try {
    std::lock_guard<std::mutex> lock(info->xcdr_loan_mutex_);
    inserted = info->xcdr_loans_.emplace(view, XcdrPublisherLoan{sample, refinement}).second;
  } catch (const std::bad_alloc &) {
    rosidl_typesupport_xcdr_c_destroy_message(endpoint->handle(), view);
    if (RMW_RET_OK != discard(info, sample)) {
      return RMW_RET_ERROR;
    }
    RMW_SET_ERROR_MSG("failed to track XCDR writer loan");
    return RMW_RET_BAD_ALLOC;
  }
  if (!inserted) {
    rosidl_typesupport_xcdr_c_destroy_message(endpoint->handle(), view);
    if (RMW_RET_OK != discard(info, sample)) {
      return RMW_RET_ERROR;
    }
    RMW_SET_ERROR_MSG("duplicate XCDR writer loan view");
    return RMW_RET_ERROR;
  }
  *message = view;
  return RMW_RET_OK;
}

rmw_ret_t
return_xcdr_message(CustomPublisherInfo * info, void * message)
{
  std::lock_guard<std::mutex> lock(info->xcdr_loan_mutex_);
  auto it = info->xcdr_loans_.find(message);
  if (it == info->xcdr_loans_.end()) {
    RMW_SET_ERROR_MSG("message is not a loan from this publisher");
    return RMW_RET_INVALID_ARGUMENT;
  }
  auto loan = std::move(it->second);
  info->xcdr_loans_.erase(it);
  rosidl_typesupport_xcdr_c_destroy_message(info->xcdr_context_->handle(), message);
  return discard(info, loan.sample);
}

rmw_ret_t
publish_xcdr_message(
  const rmw_publisher_t * publisher, CustomPublisherInfo * info, void * message)
{
  std::lock_guard<std::mutex> lock(info->xcdr_loan_mutex_);
  auto it = info->xcdr_loans_.find(message);
  if (it == info->xcdr_loans_.end()) {
    RMW_SET_ERROR_MSG("message is not a loan from this publisher");
    return RMW_RET_INVALID_ARGUMENT;
  }
  auto loan = std::move(it->second);
  info->xcdr_loans_.erase(it);
  auto endpoint = info->xcdr_context_;
  auto backing = rosidl_typesupport_xcdr_c_get_backing_storage(endpoint->handle(), message);
  auto * blob = static_cast<uint8_t *>(loan.sample) -
    eprosima::fastdds::rtps::SerializedPayload_t::representation_header_size;
  if (backing.location.address != blob || backing.size > endpoint->max_size) {
    rosidl_typesupport_xcdr_c_destroy_message(endpoint->handle(), message);
    if (RMW_RET_OK != discard(info, loan.sample)) {
      return RMW_RET_ERROR;
    }
    if (!rmw_error_is_set()) {
      RMW_SET_ERROR_MSG("XCDR view does not refer to its writer loan");
    }
    return RMW_RET_ERROR;
  }
  const auto * baseline = rosidl_typesupport_xcdr_c_get_constraints(endpoint->handle());
  const auto * extra = loan.constraints ?
    rosidl_typesupport_xcdr_c_get_constraints(loan.constraints->handle()) : nullptr;
  if ((baseline && RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_validate_message(
      endpoint->handle(), baseline, message, nullptr, nullptr)) ||
    (extra && RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_validate_message(
      loan.constraints->handle(), extra, message, nullptr, nullptr)))
  {
    rosidl_typesupport_xcdr_c_destroy_message(endpoint->handle(), message);
    if (RMW_RET_OK != discard(info, loan.sample)) {
      return RMW_RET_ERROR;
    }
    if (!rmw_error_is_set()) {
      RMW_SET_ERROR_MSG("XCDR writer loan violates its constraints");
    }
    return RMW_RET_ERROR;
  }
  auto compacted = rosidl_typesupport_xcdr_c_compact_message_in_place(endpoint->handle(), message);
  if (!compacted.location.address) {
    rosidl_typesupport_xcdr_c_destroy_message(endpoint->handle(), message);
    if (RMW_RET_OK != discard(info, loan.sample)) {
      return RMW_RET_ERROR;
    }
    return RMW_RET_ERROR;
  }
  if (compacted.location.address != blob || compacted.size > endpoint->max_size) {
    if (RMW_RET_OK != discard(info, loan.sample)) {
      return RMW_RET_ERROR;
    }
    RMW_SET_ERROR_MSG("compacted XCDR view does not match its writer loan");
    return RMW_RET_ERROR;
  }
  eprosima::fastdds::dds::Time_t stamp;
  eprosima::fastdds::dds::Time_t::now(stamp);
  info->publish_count_.fetch_add(1);
  TRACETOOLS_TRACEPOINT(rmw_publish, publisher, message, stamp.to_ns());
  if (eprosima::fastdds::dds::RETCODE_OK != info->data_writer_->write_w_timestamp(
      loan.sample, eprosima::fastdds::dds::HANDLE_NIL, stamp))
  {
    if (RMW_RET_OK != discard(info, loan.sample)) {
      return RMW_RET_ERROR;
    }
    RMW_SET_ERROR_MSG("failed to publish XCDR writer loan");
    return RMW_RET_ERROR;
  }
  return RMW_RET_OK;
}

}  // namespace rmw_fastrtps_cpp
