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

#include <algorithm>
#include <iterator>
#include <list>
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

using LoanIterator = std::list<XcdrPublisherLoan>::iterator;

rmw_ret_t discard_tracked(CustomPublisherInfo * info, LoanIterator loan)
{
  loan->state = XcdrPublisherLoan::State::pending;
  if (RMW_RET_OK != discard(info, loan->sample)) {
    return RMW_RET_ERROR;
  }
  info->xcdr_loans_.erase(loan);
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
  std::lock_guard<std::mutex> lock(info->xcdr_loan_mutex_);
  try {
    info->xcdr_loans_.emplace_back();
  } catch (const std::bad_alloc &) {
    RMW_SET_ERROR_MSG("failed to reserve XCDR writer loan tracking");
    return RMW_RET_BAD_ALLOC;
  }
  auto loan = std::prev(info->xcdr_loans_.end());
  loan->constraints = refinement;
  void * sample = nullptr;
  if (eprosima::fastdds::dds::RETCODE_OK != info->data_writer_->loan_sample(
      sample, eprosima::fastdds::dds::DataWriter::LoanInitializationKind::ZERO_LOAN_INITIALIZATION))
  {
    info->xcdr_loans_.erase(loan);
    RMW_SET_ERROR_MSG("failed to borrow XCDR writer loan");
    return RMW_RET_ERROR;
  }
  loan->sample = sample;
  auto * blob = static_cast<uint8_t *>(sample) -
    eprosima::fastdds::rtps::SerializedPayload_t::representation_header_size;
  rosidl_memory_region_t region{{blob, 0}, endpoint->max_size};
  void * view = nullptr;
  if (RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_construct_message_at(
      endpoint->handle(), region, &view))
  {
    if (RMW_RET_OK != discard_tracked(info, loan)) {
      return RMW_RET_ERROR;
    }
    return RMW_RET_ERROR;
  }
  loan->view = view;
  loan->state = XcdrPublisherLoan::State::borrowed;
  *message = view;
  return RMW_RET_OK;
}

rmw_ret_t
return_xcdr_message(CustomPublisherInfo * info, void * message, bool * consumed)
{
  if (consumed) {
    *consumed = false;
  }
  std::lock_guard<std::mutex> lock(info->xcdr_loan_mutex_);
  auto it = std::find_if(
    info->xcdr_loans_.begin(), info->xcdr_loans_.end(),
    [message](const XcdrPublisherLoan & loan) {
      return loan.state == XcdrPublisherLoan::State::borrowed && loan.view == message;
    });
  if (it == info->xcdr_loans_.end()) {
    RMW_SET_ERROR_MSG("message is not a loan from this publisher");
    return RMW_RET_INVALID_ARGUMENT;
  }
  if (consumed) {
    *consumed = true;
  }
  rosidl_typesupport_xcdr_c_destroy_message(info->xcdr_context_->handle(), message);
  it->view = nullptr;
  return discard_tracked(info, it);
}

rmw_ret_t
prepare_xcdr_message(CustomPublisherInfo * info, void ** message, void ** sample)
{
  std::lock_guard<std::mutex> lock(info->xcdr_loan_mutex_);
  auto it = std::find_if(
    info->xcdr_loans_.begin(), info->xcdr_loans_.end(),
    [message](const XcdrPublisherLoan & loan) {
      return loan.state == XcdrPublisherLoan::State::borrowed && loan.view == *message;
    });
  if (it == info->xcdr_loans_.end()) {
    RMW_SET_ERROR_MSG("message is not a loan from this publisher");
    return RMW_RET_INVALID_ARGUMENT;
  }
  void * view = *message;
  *message = nullptr;
  it->view = nullptr;
  it->state = XcdrPublisherLoan::State::in_flight;
  auto endpoint = info->xcdr_context_;
  auto backing = rosidl_typesupport_xcdr_c_get_backing_storage(endpoint->handle(), view);
  auto * blob = static_cast<uint8_t *>(it->sample) -
    eprosima::fastdds::rtps::SerializedPayload_t::representation_header_size;
  if (backing.location.address != blob || backing.size > endpoint->max_size) {
    rosidl_typesupport_xcdr_c_destroy_message(endpoint->handle(), view);
    if (RMW_RET_OK != discard_tracked(info, it)) {
      return RMW_RET_ERROR;
    }
    if (!rmw_error_is_set()) {
      RMW_SET_ERROR_MSG("XCDR view does not refer to its writer loan");
    }
    return RMW_RET_ERROR;
  }
  const auto * baseline = rosidl_typesupport_xcdr_c_get_constraints(endpoint->handle());
  const auto * extra = it->constraints ?
    rosidl_typesupport_xcdr_c_get_constraints(it->constraints->handle()) : nullptr;
  if ((baseline && RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_validate_message(
      endpoint->handle(), baseline, view, nullptr, nullptr)) ||
    (extra && RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_validate_message(
      it->constraints->handle(), extra, view, nullptr, nullptr)))
  {
    rosidl_typesupport_xcdr_c_destroy_message(endpoint->handle(), view);
    if (RMW_RET_OK != discard_tracked(info, it)) {
      return RMW_RET_ERROR;
    }
    if (!rmw_error_is_set()) {
      RMW_SET_ERROR_MSG("XCDR writer loan violates its constraints");
    }
    return RMW_RET_ERROR;
  }
  auto compacted = rosidl_typesupport_xcdr_c_compact_message_in_place(endpoint->handle(), view);
  if (!compacted.location.address) {
    rosidl_typesupport_xcdr_c_destroy_message(endpoint->handle(), view);
    if (RMW_RET_OK != discard_tracked(info, it)) {
      return RMW_RET_ERROR;
    }
    return RMW_RET_ERROR;
  }
  if (compacted.location.address != blob || compacted.size > endpoint->max_size) {
    if (RMW_RET_OK != discard_tracked(info, it)) {
      return RMW_RET_ERROR;
    }
    RMW_SET_ERROR_MSG("compacted XCDR view does not match its writer loan");
    return RMW_RET_ERROR;
  }
  // Fast DDS sends the original loan length. Compaction can leave old field
  // contents beyond the logical end, even on a zero-initialized loan.
  std::fill(blob + compacted.size, blob + endpoint->max_size, uint8_t{0});
  *sample = it->sample;
  return RMW_RET_OK;
}

rmw_ret_t
finish_xcdr_sample(CustomPublisherInfo * info, void * sample, bool sent)
{
  std::lock_guard<std::mutex> lock(info->xcdr_loan_mutex_);
  auto it = std::find_if(
    info->xcdr_loans_.begin(), info->xcdr_loans_.end(),
    [sample](const XcdrPublisherLoan & loan) {
      return loan.state == XcdrPublisherLoan::State::in_flight && loan.sample == sample;
    });
  if (it == info->xcdr_loans_.end()) {
    RMW_SET_ERROR_MSG("XCDR writer sample is not tracked");
    return RMW_RET_ERROR;
  }
  if (!sent) {
    return discard_tracked(info, it);
  }
  info->xcdr_loans_.erase(it);
  return RMW_RET_OK;
}

rmw_ret_t
cleanup_xcdr_writer_loans(CustomPublisherInfo * info)
{
  std::lock_guard<std::mutex> lock(info->xcdr_loan_mutex_);
  for (auto it = info->xcdr_loans_.begin(); it != info->xcdr_loans_.end(); ) {
    if (it->state != XcdrPublisherLoan::State::pending) {
      ++it;
      continue;
    }
    if (RMW_RET_OK != discard(info, it->sample)) {
      return RMW_RET_INVALID_ARGUMENT;
    }
    it = info->xcdr_loans_.erase(it);
  }
  if (!info->xcdr_loans_.empty()) {
    RMW_SET_ERROR_MSG("cannot destroy endpoint with outstanding XCDR writer loans");
    return RMW_RET_INVALID_ARGUMENT;
  }
  return RMW_RET_OK;
}

rmw_ret_t
publish_xcdr_message(
  const rmw_publisher_t * publisher, CustomPublisherInfo * info, void ** message)
{
  void * sample = nullptr;
  [[maybe_unused]] auto * view = *message;
  auto ret = prepare_xcdr_message(info, message, &sample);
  if (ret != RMW_RET_OK) {
    return ret;
  }
  eprosima::fastdds::dds::Time_t stamp;
  eprosima::fastdds::dds::Time_t::now(stamp);
  info->publish_count_.fetch_add(1);
  TRACETOOLS_TRACEPOINT(rmw_publish, publisher, view, stamp.to_ns());
  if (eprosima::fastdds::dds::RETCODE_OK != info->data_writer_->write_w_timestamp(
      sample, eprosima::fastdds::dds::HANDLE_NIL, stamp))
  {
    if (RMW_RET_OK != finish_xcdr_sample(info, sample, false)) {
      return RMW_RET_ERROR;
    }
    RMW_SET_ERROR_MSG("failed to publish XCDR writer loan");
    return RMW_RET_ERROR;
  }
  return finish_xcdr_sample(info, sample, true);
}

}  // namespace rmw_fastrtps_cpp
