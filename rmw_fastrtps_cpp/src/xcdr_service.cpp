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

#include <algorithm>
#include <memory>
#include <new>

#include "fastdds/rtps/common/WriteParams.hpp"
#include "rmw/error_handling.h"
#include "rmw/impl/cpp/macros.hpp"
#include "rmw/rmw.h"
#include "rmw_fastrtps_shared_cpp/custom_client_info.hpp"
#include "rmw_fastrtps_shared_cpp/custom_service_info.hpp"
#include "rmw_fastrtps_shared_cpp/guid_utils.hpp"
#include "rmw_fastrtps_shared_cpp/loan_manager.hpp"
#include "rmw_fastrtps_shared_cpp/TypeSupport.hpp"
#include "rosidl_typesupport_xcdr_c/message_type_support.h"
#include "identifier.hpp"
#include "xcdr_context.hpp"
#include "xcdr_publisher.hpp"
#include "xcdr_service.hpp"

namespace
{

using rmw_fastrtps_shared_cpp::LoanManager;
using rmw_fastrtps_shared_cpp::SerializedData;
using rmw_fastrtps_shared_cpp::XcdrContext;

bool
writer_supports_region_loans(
  const std::shared_ptr<XcdrContext> & context,
  const eprosima::fastdds::dds::DataWriter * writer)
{
  if (!context || !writer || context->max_size < 4) {
    return false;
  }
  const auto & representations = writer->get_qos().representation().m_value;
  return representations.empty() ||
         representations.front() == eprosima::fastdds::dds::XCDR_DATA_REPRESENTATION;
}

bool
reader_supports_region_loans(const eprosima::fastdds::dds::DataReader * reader)
{
  if (!reader) {
    return false;
  }
  const auto & representations = reader->get_qos().representation().m_value;
  return !representations.empty() &&
         std::all_of(
    representations.begin(), representations.end(), [](auto representation) {
      return representation == eprosima::fastdds::dds::XCDR_DATA_REPRESENTATION;
    });
}

rmw_ret_t
return_reader_loan(
  eprosima::fastdds::dds::DataReader * reader, const std::shared_ptr<XcdrContext> & context,
  LoanManager & manager, LoanManager::Item & item)
{
  auto * holder = static_cast<SerializedData *>(item.data_seq.buffer()[0]);
  if (holder && holder->data) {
    rosidl_typesupport_xcdr_c_destroy_message(context->handle(), holder->data);
    holder->data = nullptr;
  }
  if (eprosima::fastdds::dds::RETCODE_OK != reader->return_loan(item.data_seq, item.info_seq)) {
    manager.mark_pending(&item);
    RMW_SET_ERROR_MSG("failed to return XCDR service reader loan");
    return RMW_RET_ERROR;
  }
  return RMW_RET_OK;
}

rmw_ret_t
return_reader_message(
  eprosima::fastdds::dds::DataReader * reader, const std::shared_ptr<XcdrContext> & context,
  const std::shared_ptr<LoanManager> & manager, void ** message)
{
  auto item = manager->begin_return(*message);
  if (!item) {
    RMW_SET_ERROR_MSG("message is not a loan from this service endpoint");
    return RMW_RET_INVALID_ARGUMENT;
  }
  *message = nullptr;
  auto ret = return_reader_loan(reader, context, *manager, *item);
  if (ret == RMW_RET_OK) {
    manager->remove_reserved(item);
  }
  return ret;
}

rmw_ret_t
return_writer_message(CustomPublisherInfo * writer, void ** message)
{
  bool consumed = false;
  auto ret = rmw_fastrtps_cpp::return_xcdr_message(writer, *message, &consumed);
  if (consumed) {
    *message = nullptr;
  }
  return ret;
}

template<typename Accept>
rmw_ret_t
take_reader_message(
  eprosima::fastdds::dds::DataReader * reader, const std::shared_ptr<XcdrContext> & endpoint,
  const std::shared_ptr<LoanManager> & manager,
  const rosidl_runtime_c__message_context_t * context, rmw_service_info_t * header,
  void ** message, bool * taken, Accept accept)
{
  std::shared_ptr<XcdrContext> refinement;
  auto ret = rmw_fastrtps_shared_cpp::create_xcdr_refinement(endpoint, context, refinement);
  if (ret != RMW_RET_OK) {
    return ret;
  }
  *taken = false;
  auto item = std::unique_ptr<LoanManager::Item>(new (std::nothrow) LoanManager::Item());
  if (!item) {
    RMW_SET_ERROR_MSG("failed to allocate XCDR service reader loan");
    return RMW_RET_BAD_ALLOC;
  }
  auto * tracked = item.get();
  if (!manager->reserve_item(item)) {
    RMW_SET_ERROR_MSG("failed to reserve XCDR service reader loan tracking");
    return RMW_RET_BAD_ALLOC;
  }
  eprosima::fastdds::dds::ReturnCode_t take_result;
  while (eprosima::fastdds::dds::RETCODE_OK ==
    (take_result = reader->take(tracked->data_seq, tracked->info_seq, 1)))
  {
    auto * holder = static_cast<SerializedData *>(tracked->data_seq.buffer()[0]);
    if (!tracked->info_seq[0].valid_data) {
      ret = return_reader_loan(reader, endpoint, *manager, *tracked);
      if (ret != RMW_RET_OK) {
        return ret;
      }
      continue;
    }
    if (!holder || !holder->data) {
      ret = return_reader_loan(reader, endpoint, *manager, *tracked);
      if (ret == RMW_RET_OK) {
        manager->remove_reserved(tracked);
        RMW_SET_ERROR_MSG("failed to cast XCDR service reader loan");
      }
      return RMW_RET_ERROR;
    }
    bool accepted;
    try {
      accepted = accept(tracked->info_seq[0], header);
    } catch (const std::bad_alloc &) {
      ret = return_reader_loan(reader, endpoint, *manager, *tracked);
      if (ret != RMW_RET_OK) {
        return ret;
      }
      manager->remove_reserved(tracked);
      RMW_SET_ERROR_MSG("failed to track XCDR service request identity");
      return RMW_RET_BAD_ALLOC;
    }
    if (!accepted) {
      ret = return_reader_loan(reader, endpoint, *manager, *tracked);
      if (ret != RMW_RET_OK) {
        return ret;
      }
      continue;
    }
    const auto * baseline = rosidl_typesupport_xcdr_c_get_constraints(endpoint->handle());
    const auto * extra = refinement ?
      rosidl_typesupport_xcdr_c_get_constraints(refinement->handle()) : nullptr;
    if ((baseline && RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_validate_message(
        endpoint->handle(), baseline, holder->data, nullptr, nullptr)) ||
      (extra && RCUTILS_RET_OK != rosidl_typesupport_xcdr_c_validate_message(
        refinement->handle(), extra, holder->data, nullptr, nullptr)))
    {
      ret = return_reader_loan(reader, endpoint, *manager, *tracked);
      if (ret == RMW_RET_OK) {
        manager->remove_reserved(tracked);
      }
      if (ret == RMW_RET_OK && !rmw_error_is_set()) {
        RMW_SET_ERROR_MSG("XCDR service reader loan violates its constraints");
      }
      return RMW_RET_ERROR;
    }
    void * view = holder->data;
    manager->activate_item(tracked, view);
    *message = view;
    *taken = true;
    return RMW_RET_OK;
  }
  manager->remove_reserved(tracked);
  if (take_result != eprosima::fastdds::dds::RETCODE_NO_DATA) {
    RMW_SET_ERROR_MSG("failed to take XCDR service reader loan");
    return RMW_RET_ERROR;
  }
  return RMW_RET_OK;
}

rmw_ret_t
write_loan(
  CustomPublisherInfo * writer, void ** message,
  eprosima::fastdds::rtps::WriteParams & params)
{
  void * sample = nullptr;
  auto ret = rmw_fastrtps_cpp::prepare_xcdr_message(writer, message, &sample);
  if (ret != RMW_RET_OK) {
    return ret;
  }
  if (eprosima::fastdds::dds::RETCODE_OK != writer->data_writer_->write(sample, params)) {
    if (RMW_RET_OK != rmw_fastrtps_cpp::finish_xcdr_sample(writer, sample, false)) {
      return RMW_RET_ERROR;
    }
    RMW_SET_ERROR_MSG("failed to send XCDR service writer loan");
    return RMW_RET_ERROR;
  }
  return rmw_fastrtps_cpp::finish_xcdr_sample(writer, sample, true);
}

}  // namespace

namespace rmw_fastrtps_cpp
{

rmw_ret_t
cleanup_xcdr_reader_loans(
  eprosima::fastdds::dds::DataReader * reader, LoanManager * manager)
{
  if (!manager->retry_pending([reader](LoanManager::Item & item) {
      return eprosima::fastdds::dds::RETCODE_OK ==
             reader->return_loan(item.data_seq, item.info_seq);
    }))
  {
    RMW_SET_ERROR_MSG("failed to return pending XCDR service reader loan");
    return RMW_RET_INVALID_ARGUMENT;
  }
  if (!manager->empty()) {
    RMW_SET_ERROR_MSG("cannot destroy endpoint with outstanding XCDR service reader loans");
    return RMW_RET_INVALID_ARGUMENT;
  }
  return RMW_RET_OK;
}

}  // namespace rmw_fastrtps_cpp

extern "C"
{
rmw_ret_t
rmw_region_client_can_loan_messages(const rmw_client_t * client, bool * available)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(client, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(available, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_TYPE_IDENTIFIERS_MATCH(
    client, client->implementation_identifier, eprosima_fastrtps_identifier,
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
  auto info = static_cast<CustomClientInfo *>(client->data);
  RMW_CHECK_ARGUMENT_FOR_NULL(info, RMW_RET_INVALID_ARGUMENT);
  *available = info->writer_loans_ && info->reader_loans_ && info->response_context_ &&
    reader_supports_region_loans(info->response_reader_) &&
    writer_supports_region_loans(info->request_context_, info->request_writer_);
  return RMW_RET_OK;
}

rmw_ret_t
rmw_region_service_can_loan_messages(const rmw_service_t * service, bool * available)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(service, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(available, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_TYPE_IDENTIFIERS_MATCH(
    service, service->implementation_identifier, eprosima_fastrtps_identifier,
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
  auto info = static_cast<CustomServiceInfo *>(service->data);
  RMW_CHECK_ARGUMENT_FOR_NULL(info, RMW_RET_INVALID_ARGUMENT);
  *available = info->writer_loans_ && info->reader_loans_ && info->request_context_ &&
    reader_supports_region_loans(info->request_reader_) &&
    writer_supports_region_loans(info->response_context_, info->response_writer_);
  return RMW_RET_OK;
}

rmw_ret_t
rmw_borrow_loaned_request(
  const rmw_client_t * client, const rosidl_runtime_c__message_context_t * context, void ** request)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(client, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_TYPE_IDENTIFIERS_MATCH(
    client, client->implementation_identifier, eprosima_fastrtps_identifier,
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
  RMW_CHECK_ARGUMENT_FOR_NULL(request, RMW_RET_INVALID_ARGUMENT);
  if (*request) {
    RMW_SET_ERROR_MSG("request output must be null");
    return RMW_RET_INVALID_ARGUMENT;
  }
  auto info = static_cast<CustomClientInfo *>(client->data);
  if (!info || !info->writer_loans_) {
    RMW_SET_ERROR_MSG("client does not support service loans");
    return RMW_RET_UNSUPPORTED;
  }
  return rmw_fastrtps_cpp::borrow_xcdr_message(
    info->writer_loans_.get(), info->request_context_->base, context, request);
}

rmw_ret_t
rmw_send_loaned_request(const rmw_client_t * client, void ** request, int64_t * sequence_id)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(client, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_TYPE_IDENTIFIERS_MATCH(
    client, client->implementation_identifier, eprosima_fastrtps_identifier,
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
  RMW_CHECK_ARGUMENT_FOR_NULL(request, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(*request, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(sequence_id, RMW_RET_INVALID_ARGUMENT);
  auto info = static_cast<CustomClientInfo *>(client->data);
  if (!info || !info->writer_loans_) {
    RMW_SET_ERROR_MSG("client does not support service loans");
    return RMW_RET_UNSUPPORTED;
  }
  eprosima::fastdds::rtps::WriteParams params;
  params.related_sample_identity().writer_guid() = info->reader_guid_;
  auto ret = write_loan(info->writer_loans_.get(), request, params);
  if (ret == RMW_RET_OK) {
    *sequence_id = (static_cast<int64_t>(params.sample_identity().sequence_number().high) << 32) |
      params.sample_identity().sequence_number().low;
  }
  return ret;
}

rmw_ret_t
rmw_return_loaned_request_from_client(const rmw_client_t * client, void ** request)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(client, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_TYPE_IDENTIFIERS_MATCH(
    client, client->implementation_identifier, eprosima_fastrtps_identifier,
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
  RMW_CHECK_ARGUMENT_FOR_NULL(request, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(*request, RMW_RET_INVALID_ARGUMENT);
  auto info = static_cast<CustomClientInfo *>(client->data);
  if (!info || !info->writer_loans_) {
    RMW_SET_ERROR_MSG("client does not support service loans");
    return RMW_RET_UNSUPPORTED;
  }
  return return_writer_message(info->writer_loans_.get(), request);
}

rmw_ret_t
rmw_take_loaned_response(
  const rmw_client_t * client, const rosidl_runtime_c__message_context_t * context,
  rmw_service_info_t * header, void ** response, bool * taken)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(client, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_TYPE_IDENTIFIERS_MATCH(
    client, client->implementation_identifier, eprosima_fastrtps_identifier,
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
  RMW_CHECK_ARGUMENT_FOR_NULL(header, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(response, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(taken, RMW_RET_INVALID_ARGUMENT);
  if (*response) {
    RMW_SET_ERROR_MSG("response output must be null");
    return RMW_RET_INVALID_ARGUMENT;
  }
  auto info = static_cast<CustomClientInfo *>(client->data);
  if (!info || !info->reader_loans_) {
    RMW_SET_ERROR_MSG("client does not support service loans");
    return RMW_RET_UNSUPPORTED;
  }
  return take_reader_message(
    info->response_reader_, info->response_context_, info->reader_loans_, context, header,
    response, taken,
    [info](const eprosima::fastdds::dds::SampleInfo & sample, rmw_service_info_t * result) {
      const auto & identity = sample.related_sample_identity;
      if (identity.writer_guid() != info->reader_guid_ &&
      identity.writer_guid() != info->writer_guid_)
      {
        return false;
      }
      rmw_fastrtps_shared_cpp::copy_from_fastdds_guid_to_byte_array(
        identity.writer_guid(), result->request_id.writer_guid);
      result->request_id.sequence_number =
      (static_cast<int64_t>(identity.sequence_number().high) << 32) |
      identity.sequence_number().low;
      result->source_timestamp = sample.source_timestamp.to_ns();
      result->received_timestamp = sample.reception_timestamp.to_ns();
      return true;
    });
}

rmw_ret_t
rmw_return_loaned_response_from_client(const rmw_client_t * client, void ** response)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(client, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_TYPE_IDENTIFIERS_MATCH(
    client, client->implementation_identifier, eprosima_fastrtps_identifier,
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
  RMW_CHECK_ARGUMENT_FOR_NULL(response, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(*response, RMW_RET_INVALID_ARGUMENT);
  auto info = static_cast<CustomClientInfo *>(client->data);
  if (!info || !info->reader_loans_) {
    RMW_SET_ERROR_MSG("client does not support service loans");
    return RMW_RET_UNSUPPORTED;
  }
  return return_reader_message(
    info->response_reader_, info->response_context_, info->reader_loans_, response);
}

rmw_ret_t
rmw_take_loaned_request(
  const rmw_service_t * service, const rosidl_runtime_c__message_context_t * context,
  rmw_service_info_t * header, void ** request, bool * taken)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(service, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_TYPE_IDENTIFIERS_MATCH(
    service, service->implementation_identifier, eprosima_fastrtps_identifier,
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
  RMW_CHECK_ARGUMENT_FOR_NULL(header, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(request, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(taken, RMW_RET_INVALID_ARGUMENT);
  if (*request) {
    RMW_SET_ERROR_MSG("request output must be null");
    return RMW_RET_INVALID_ARGUMENT;
  }
  auto info = static_cast<CustomServiceInfo *>(service->data);
  if (!info || !info->reader_loans_) {
    RMW_SET_ERROR_MSG("service does not support service loans");
    return RMW_RET_UNSUPPORTED;
  }
  return take_reader_message(
    info->request_reader_, info->request_context_, info->reader_loans_, context, header,
    request, taken,
    [info](const eprosima::fastdds::dds::SampleInfo & sample, rmw_service_info_t * result) {
      auto identity = sample.sample_identity;
      const auto & reader_guid = sample.related_sample_identity.writer_guid();
      if (reader_guid != eprosima::fastdds::rtps::GUID_t::unknown()) {
        identity.writer_guid() = reader_guid;
      }
      info->pub_listener_->endpoint_add_reader_and_writer(
        reader_guid, sample.sample_identity.writer_guid());
      rmw_fastrtps_shared_cpp::copy_from_fastdds_guid_to_byte_array(
        identity.writer_guid(), result->request_id.writer_guid);
      result->request_id.sequence_number =
      (static_cast<int64_t>(identity.sequence_number().high) << 32) |
      identity.sequence_number().low;
      result->source_timestamp = sample.source_timestamp.to_ns();
      result->received_timestamp = sample.reception_timestamp.to_ns();
      return true;
    });
}

rmw_ret_t
rmw_return_loaned_request_from_service(const rmw_service_t * service, void ** request)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(service, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_TYPE_IDENTIFIERS_MATCH(
    service, service->implementation_identifier, eprosima_fastrtps_identifier,
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
  RMW_CHECK_ARGUMENT_FOR_NULL(request, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(*request, RMW_RET_INVALID_ARGUMENT);
  auto info = static_cast<CustomServiceInfo *>(service->data);
  if (!info || !info->reader_loans_) {
    RMW_SET_ERROR_MSG("service does not support service loans");
    return RMW_RET_UNSUPPORTED;
  }
  return return_reader_message(
    info->request_reader_, info->request_context_, info->reader_loans_, request);
}

rmw_ret_t
rmw_borrow_loaned_response(
  const rmw_service_t * service, const rosidl_runtime_c__message_context_t * context,
  void ** response)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(service, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_TYPE_IDENTIFIERS_MATCH(
    service, service->implementation_identifier, eprosima_fastrtps_identifier,
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
  RMW_CHECK_ARGUMENT_FOR_NULL(response, RMW_RET_INVALID_ARGUMENT);
  if (*response) {
    RMW_SET_ERROR_MSG("response output must be null");
    return RMW_RET_INVALID_ARGUMENT;
  }
  auto info = static_cast<CustomServiceInfo *>(service->data);
  if (!info || !info->writer_loans_) {
    RMW_SET_ERROR_MSG("service does not support service loans");
    return RMW_RET_UNSUPPORTED;
  }
  return rmw_fastrtps_cpp::borrow_xcdr_message(
    info->writer_loans_.get(), info->response_context_->base, context, response);
}

rmw_ret_t
rmw_send_loaned_response(
  const rmw_service_t * service, const rmw_request_id_t * header, void ** response)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(service, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_TYPE_IDENTIFIERS_MATCH(
    service, service->implementation_identifier, eprosima_fastrtps_identifier,
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
  RMW_CHECK_ARGUMENT_FOR_NULL(header, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(response, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(*response, RMW_RET_INVALID_ARGUMENT);
  auto info = static_cast<CustomServiceInfo *>(service->data);
  if (!info || !info->writer_loans_) {
    RMW_SET_ERROR_MSG("service does not support service loans");
    return RMW_RET_UNSUPPORTED;
  }
  eprosima::fastdds::rtps::WriteParams params;
  rmw_fastrtps_shared_cpp::copy_from_byte_array_to_fastdds_guid(
    header->writer_guid, &params.related_sample_identity().writer_guid());
  params.related_sample_identity().sequence_number().high =
    static_cast<int32_t>(static_cast<uint64_t>(header->sequence_number) >> 32);
  params.related_sample_identity().sequence_number().low =
    static_cast<uint32_t>(header->sequence_number);
  const auto & guid = params.related_sample_identity().writer_guid();
  constexpr uint8_t entity_id_is_reader_bit = 0x04;
  if ((guid.entityId.value[3] & entity_id_is_reader_bit) != 0) {
    auto present = info->pub_listener_->check_for_subscription(
      guid, info->response_reader_wait_timeout_);
    if (present == client_present_t::GONE) {
      return return_writer_message(info->writer_loans_.get(), response);
    }
    if (present == client_present_t::MAYBE) {
      RMW_SET_ERROR_MSG("client will not receive response");
      return RMW_RET_TIMEOUT;
    }
  }
  return write_loan(info->writer_loans_.get(), response, params);
}

rmw_ret_t
rmw_return_loaned_response_from_service(const rmw_service_t * service, void ** response)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(service, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_TYPE_IDENTIFIERS_MATCH(
    service, service->implementation_identifier, eprosima_fastrtps_identifier,
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
  RMW_CHECK_ARGUMENT_FOR_NULL(response, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(*response, RMW_RET_INVALID_ARGUMENT);
  auto info = static_cast<CustomServiceInfo *>(service->data);
  if (!info || !info->writer_loans_) {
    RMW_SET_ERROR_MSG("service does not support service loans");
    return RMW_RET_UNSUPPORTED;
  }
  return return_writer_message(info->writer_loans_.get(), response);
}
}  // extern "C"
