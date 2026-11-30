// Copyright 2026 Open Source Robotics Foundation, Inc.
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

#include <cstring>
#include <chrono>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "fastcdr/FastBuffer.h"
#include "fastdds/dds/domain/DomainParticipantFactory.hpp"
#include "fastdds/dds/publisher/DataWriter.hpp"
#include "fastdds/dds/subscriber/qos/DataReaderQos.hpp"
#include "fastdds/rtps/common/SerializedPayload.hpp"

#include "osrf_testing_tools_cpp/scope_exit.hpp"

#include "rcutils/allocator.h"

#include "rmw/error_handling.h"
#include "rmw/rmw.h"
#include "rmw/serialized_message.h"

#include "rmw_fastrtps_cpp/get_subscriber.hpp"
#include "rmw_fastrtps_cpp/get_publisher.hpp"
#include "rmw_fastrtps_shared_cpp/TypeSupport.hpp"
#include "rmw_fastrtps_shared_cpp/custom_client_info.hpp"
#include "rmw_fastrtps_shared_cpp/custom_publisher_info.hpp"
#include "rmw_fastrtps_shared_cpp/custom_service_info.hpp"
#include "rmw_fastrtps_shared_cpp/loan_manager.hpp"
#include "rmw_fastrtps_shared_cpp/rmw_context_impl.hpp"
#include "rmw_dds_common/context.hpp"
#include "xcdr_context.hpp"

#include "rosidl_typesupport_xcdr_c/message_type_support.h"
#include "rosidl_typesupport_xcdr_cpp/message_type_support.hpp"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_cpp/service_type_support.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/bounded_message.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/bounded_variable.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/empty.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/inner_value.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/keyed.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/unbounded_message.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/views/bounded_message__region.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/views/bounded_variable__region.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/views/empty__region.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/views/inner_value__region.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/views/keyed__region.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/views/nested_bounded__region.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/views/unbounded_message__region.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/srv/views/add_two_ints__region.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/srv/views/view_fields__region.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/srv/add_two_ints.hpp"
#include "test_msgs/msg/strings.h"

class TestTakeSerialized : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    rmw_init_options_t options = rmw_get_zero_initialized_init_options();
    rmw_ret_t ret = rmw_init_options_init(&options, allocator);
    ASSERT_EQ(RMW_RET_OK, ret) << rcutils_get_error_string().str;
    OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
    {
      rmw_ret_t ret = rmw_init_options_fini(&options);
      EXPECT_EQ(RMW_RET_OK, ret) << rmw_get_error_string().str;
    });
    ret = rmw_enclave_options_copy("/", &allocator, &options.enclave);
    ASSERT_EQ(RMW_RET_OK, ret) << rmw_get_error_string().str;
    options.discovery_options.automatic_discovery_range = RMW_AUTOMATIC_DISCOVERY_RANGE_LOCALHOST;
    ret = rmw_init(&options, &context);
    ASSERT_EQ(RMW_RET_OK, ret) << rmw_get_error_string().str;
    node = rmw_create_node(&context, "test_take_serialized", "/");
    ASSERT_NE(nullptr, node) << rmw_get_error_string().str;
  }

  void TearDown() override
  {
    rmw_ret_t ret = rmw_destroy_node(node);
    EXPECT_EQ(RMW_RET_OK, ret) << rmw_get_error_string().str;
    ret = rmw_shutdown(&context);
    EXPECT_EQ(RMW_RET_OK, ret) << rmw_get_error_string().str;
    ret = rmw_context_fini(&context);
    EXPECT_EQ(RMW_RET_OK, ret) << rmw_get_error_string().str;
  }

  rmw_context_t context{rmw_get_zero_initialized_context()};
  rmw_node_t * node{nullptr};
};

TEST_F(TestTakeSerialized, create_context_service_endpoints) {
  using Service = rosidl_typesupport_xcdr_cpp_tests::srv::views::RegionAddTwoInts;
  auto ts = rosidl_typesupport_cpp::get_service_type_support_handle<Service>();
  auto client = rmw_create_client_with_context(
    node, ts, nullptr, nullptr, "/context_service", &rmw_qos_profile_services_default);
  ASSERT_NE(nullptr, client) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_client(node, client)) << rmw_get_error_string().str;
  });
  auto service = rmw_create_service_with_context(
    node, ts, nullptr, nullptr, "/context_service", &rmw_qos_profile_services_default);
  ASSERT_NE(nullptr, service) << rmw_get_error_string().str;
  EXPECT_EQ(RMW_RET_OK, rmw_destroy_service(node, service)) << rmw_get_error_string().str;
}

TEST_F(TestTakeSerialized, context_service_rejects_null_type_hashes) {
  using Service = rosidl_typesupport_xcdr_cpp_tests::srv::views::RegionAddTwoInts;
  auto original = rosidl_typesupport_cpp::get_service_type_support_handle<Service>();
  auto support = *original;
  auto request = *original->request_typesupport;
  auto response = *original->response_typesupport;
  support.request_typesupport = &request;
  support.response_typesupport = &response;
  auto missing_service_hash =
    [](const rosidl_service_type_support_t *) -> const rosidl_type_hash_t * {
      return nullptr;
    };
  auto missing_message_hash =
    [](const rosidl_message_type_support_t *) -> const rosidl_type_hash_t * {
      return nullptr;
    };
  for (int missing = 0; missing < 3; ++missing) {
    support.get_type_hash_func = missing == 0 ? missing_service_hash : original->get_type_hash_func;
    request.get_type_hash_func =
      missing == 1 ? missing_message_hash : original->request_typesupport->get_type_hash_func;
    response.get_type_hash_func =
      missing == 2 ? missing_message_hash : original->response_typesupport->get_type_hash_func;
    EXPECT_EQ(nullptr, rmw_create_client_with_context(
        node, &support, nullptr, nullptr, "/invalid_context", &rmw_qos_profile_services_default));
    rmw_reset_error();
    EXPECT_EQ(nullptr, rmw_create_service_with_context(
        node, &support, nullptr, nullptr, "/invalid_context", &rmw_qos_profile_services_default));
    rmw_reset_error();
  }
}

TEST_F(TestTakeSerialized, context_service_round_trip) {
  using Service = rosidl_typesupport_xcdr_cpp_tests::srv::views::RegionAddTwoInts;
  auto ts = rosidl_typesupport_cpp::get_service_type_support_handle<Service>();
  auto client = rmw_create_client_with_context(
    node, ts, nullptr, nullptr, "/context_round_trip", &rmw_qos_profile_services_default);
  ASSERT_NE(nullptr, client) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_client(node, client)) << rmw_get_error_string().str;
  });
  auto service = rmw_create_service_with_context(
    node, ts, nullptr, nullptr, "/context_round_trip", &rmw_qos_profile_services_default);
  ASSERT_NE(nullptr, service) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_service(node, service)) << rmw_get_error_string().str;
  });
  bool available = false;
  for (int i = 0; i < 100 && !available; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_service_server_is_available(node, client, &available));
    if (!available) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(available);
  void * request = nullptr;
  ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_request(client, nullptr, &request))
    << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    if (request) {
      EXPECT_EQ(RMW_RET_OK, rmw_return_loaned_request_from_client(client, &request));
    }
  });
  EXPECT_EQ(RMW_RET_INVALID_ARGUMENT, rmw_destroy_client(node, client));
  rmw_reset_error();
  auto * request_view = static_cast<Service::Request *>(request);
  request_view->a() = 11;
  request_view->b() = 31;
  int64_t sequence = 0;
  ASSERT_EQ(RMW_RET_OK, rmw_send_loaned_request(client, &request, &sequence))
    << rmw_get_error_string().str;
  EXPECT_EQ(nullptr, request);
  bool taken = false;
  void * received = nullptr;
  rmw_service_info_t header{};
  for (int i = 0; i < 100 && !taken; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_take_loaned_request(service, nullptr, &header, &received, &taken))
      << rmw_get_error_string().str;
    if (!taken) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(taken);
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    if (received) {
      EXPECT_EQ(RMW_RET_OK, rmw_return_loaned_request_from_service(service, &received));
    }
  });
  EXPECT_EQ(RMW_RET_INVALID_ARGUMENT, rmw_destroy_service(node, service));
  rmw_reset_error();
  EXPECT_EQ(sequence, header.request_id.sequence_number);
  auto * received_view = static_cast<Service::Request *>(received);
  EXPECT_EQ(11, received_view->a());
  EXPECT_EQ(31, received_view->b());
  ASSERT_EQ(RMW_RET_OK, rmw_return_loaned_request_from_service(service, &received));
  EXPECT_EQ(nullptr, received);
  void * response = nullptr;
  ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_response(service, nullptr, &response))
    << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    if (response) {
      EXPECT_EQ(RMW_RET_OK, rmw_return_loaned_response_from_service(service, &response));
    }
  });
  EXPECT_EQ(RMW_RET_INVALID_ARGUMENT, rmw_destroy_service(node, service));
  rmw_reset_error();
  static_cast<Service::Response *>(response)->sum() = 42;
  ASSERT_EQ(RMW_RET_OK, rmw_send_loaned_response(service, &header.request_id, &response))
    << rmw_get_error_string().str;
  EXPECT_EQ(nullptr, response);
  taken = false;
  void * received_response = nullptr;
  rmw_service_info_t response_header{};
  for (int i = 0; i < 100 && !taken; ++i) {
    ASSERT_EQ(RMW_RET_OK,
      rmw_take_loaned_response(client, nullptr, &response_header, &received_response, &taken))
      << rmw_get_error_string().str;
    if (!taken) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(taken);
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    if (received_response) {
      EXPECT_EQ(RMW_RET_OK, rmw_return_loaned_response_from_client(client, &received_response));
    }
  });
  EXPECT_EQ(RMW_RET_INVALID_ARGUMENT, rmw_destroy_client(node, client));
  rmw_reset_error();
  EXPECT_EQ(sequence, response_header.request_id.sequence_number);
  EXPECT_EQ(42, static_cast<Service::Response *>(received_response)->sum());
  ASSERT_EQ(RMW_RET_OK, rmw_return_loaned_response_from_client(client, &received_response));
  EXPECT_EQ(nullptr, received_response);
}

TEST_F(TestTakeSerialized, failed_service_loan_cleanup_is_retained_and_retried) {
  using Service = rosidl_typesupport_xcdr_cpp_tests::srv::views::RegionAddTwoInts;
  auto ts = rosidl_typesupport_cpp::get_service_type_support_handle<Service>();
  auto client = rmw_create_client_with_context(
    node, ts, nullptr, nullptr, "/service_cleanup_retry", &rmw_qos_profile_services_default);
  ASSERT_NE(nullptr, client) << rmw_get_error_string().str;
  auto service = rmw_create_service_with_context(
    node, ts, nullptr, nullptr, "/service_cleanup_retry", &rmw_qos_profile_services_default);
  ASSERT_NE(nullptr, service) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    if (service) {
      EXPECT_EQ(RMW_RET_OK, rmw_destroy_service(node, service)) << rmw_get_error_string().str;
    }
    if (client) {
      EXPECT_EQ(RMW_RET_OK, rmw_destroy_client(node, client)) << rmw_get_error_string().str;
    }
  });
  auto * client_info = static_cast<CustomClientInfo *>(client->data);
  auto * service_info = static_cast<CustomServiceInfo *>(service->data);
  bool available = false;
  for (int i = 0; i < 100 && !available; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_service_server_is_available(node, client, &available));
    if (!available) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(available);
  void * request = nullptr;
  ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_request(client, nullptr, &request));
  auto * writer = client_info->writer_loans_->data_writer_;
  client_info->writer_loans_->data_writer_ = service_info->response_writer_;
  auto ret = rmw_return_loaned_request_from_client(client, &request);
  rmw_reset_error();
  auto destroy_ret = rmw_destroy_client(node, client);
  if (destroy_ret == RMW_RET_OK) {
    client = nullptr;
    FAIL() << "Client destroyed with an unreturned writer loan";
  }
  client_info->writer_loans_->data_writer_ = writer;
  EXPECT_EQ(RMW_RET_ERROR, ret);
  EXPECT_EQ(RMW_RET_INVALID_ARGUMENT, destroy_ret);
  EXPECT_EQ(nullptr, request);
  rmw_reset_error();
  ASSERT_EQ(1u, client_info->writer_loans_->xcdr_loans_.size());
  EXPECT_EQ(XcdrPublisherLoan::State::pending,
    client_info->writer_loans_->xcdr_loans_.front().state);

  ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_request(client, nullptr, &request));
  int64_t sequence = 0;
  ASSERT_EQ(RMW_RET_OK, rmw_send_loaned_request(client, &request, &sequence));
  bool taken = false;
  void * received = nullptr;
  rmw_service_info_t header{};
  for (int i = 0; i < 100 && !taken; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_take_loaned_request(service, nullptr, &header, &received, &taken));
    if (!taken) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(taken);
  auto * reader = service_info->request_reader_;
  service_info->request_reader_ = client_info->response_reader_;
  ret = rmw_return_loaned_request_from_service(service, &received);
  rmw_reset_error();
  destroy_ret = rmw_destroy_service(node, service);
  if (destroy_ret == RMW_RET_OK) {
    service = nullptr;
    FAIL() << "Service destroyed with an unreturned reader loan";
  }
  service_info->request_reader_ = reader;
  EXPECT_EQ(RMW_RET_ERROR, ret);
  EXPECT_EQ(RMW_RET_INVALID_ARGUMENT, destroy_ret);
  EXPECT_EQ(nullptr, received);
  rmw_reset_error();
  EXPECT_FALSE(service_info->reader_loans_->empty());
}

TEST_F(TestTakeSerialized, context_service_interoperates_with_ordinary_endpoints) {
  using Region = rosidl_typesupport_xcdr_cpp_tests::srv::views::RegionAddTwoInts;
  using Plain = rosidl_typesupport_xcdr_cpp_tests::srv::AddTwoInts;
  auto region_ts = rosidl_typesupport_cpp::get_service_type_support_handle<Region>();
  auto plain_ts = rosidl_typesupport_cpp::get_service_type_support_handle<Plain>();
  for (bool region_client : {false, true}) {
    for (bool client_first : {false, true}) {
      SCOPED_TRACE(::testing::Message() << "region_client=" << region_client <<
        " client_first=" << client_first);
      rmw_client_t * client = nullptr;
      rmw_service_t * service = nullptr;
      auto create_client = [&]() {
          client = region_client ?
            rmw_create_client_with_context(
            node, region_ts, nullptr, nullptr, "/service_interop",
          &rmw_qos_profile_services_default) :
            rmw_create_client(
            node, plain_ts, "/service_interop", &rmw_qos_profile_services_default);
        };
      auto create_service = [&]() {
          service = region_client ?
            rmw_create_service(
            node, plain_ts, "/service_interop", &rmw_qos_profile_services_default) :
            rmw_create_service_with_context(
            node, region_ts, nullptr, nullptr, "/service_interop",
          &rmw_qos_profile_services_default);
        };
      if (client_first) {
        create_client();
        ASSERT_NE(nullptr, client) << rmw_get_error_string().str;
        create_service();
      } else {
        create_service();
        ASSERT_NE(nullptr, service) << rmw_get_error_string().str;
        create_client();
      }
      OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
      {
        if (service) {
          EXPECT_EQ(RMW_RET_OK, rmw_destroy_service(node, service)) << rmw_get_error_string().str;
        }
        if (client) {
          EXPECT_EQ(RMW_RET_OK, rmw_destroy_client(node, client)) << rmw_get_error_string().str;
        }
      });
      ASSERT_NE(nullptr, client) << rmw_get_error_string().str;
      ASSERT_NE(nullptr, service) << rmw_get_error_string().str;
      bool available = false;
      for (int i = 0; i < 100 && !available; ++i) {
        ASSERT_EQ(RMW_RET_OK, rmw_service_server_is_available(node, client, &available));
        if (!available) {
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
      }
      ASSERT_TRUE(available);
      int64_t sequence = 0;
      if (region_client) {
        void * loan = nullptr;
        ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_request(client, nullptr, &loan))
          << rmw_get_error_string().str;
        auto * view = static_cast<Region::Request *>(loan);
        view->a() = 11;
        view->b() = 31;
        ASSERT_EQ(RMW_RET_OK, rmw_send_loaned_request(client, &loan, &sequence))
          << rmw_get_error_string().str;
        EXPECT_EQ(nullptr, loan);
      } else {
        Plain::Request request;
        request.a = 11;
        request.b = 31;
        ASSERT_EQ(RMW_RET_OK, rmw_send_request(client, &request, &sequence))
          << rmw_get_error_string().str;
      }
      rmw_service_info_t header{};
      Plain::Request request;
      void * request_loan = nullptr;
      bool taken = false;
      for (int i = 0; i < 100 && !taken; ++i) {
        auto ret = region_client ?
          rmw_take_request(service, &header, &request, &taken) :
          rmw_take_loaned_request(service, nullptr, &header, &request_loan, &taken);
        ASSERT_EQ(RMW_RET_OK, ret) << rmw_get_error_string().str;
        if (!taken) {
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
      }
      ASSERT_TRUE(taken);
      EXPECT_EQ(sequence, header.request_id.sequence_number);
      if (region_client) {
        EXPECT_EQ(11, request.a);
        EXPECT_EQ(31, request.b);
        Plain::Response response;
        response.sum = 42;
        ASSERT_EQ(RMW_RET_OK, rmw_send_response(service, &header.request_id, &response))
          << rmw_get_error_string().str;
      } else {
        auto * view = static_cast<Region::Request *>(request_loan);
        EXPECT_EQ(11, view->a());
        EXPECT_EQ(31, view->b());
        ASSERT_EQ(RMW_RET_OK, rmw_return_loaned_request_from_service(service, &request_loan));
        void * response = nullptr;
        ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_response(service, nullptr, &response))
          << rmw_get_error_string().str;
        static_cast<Region::Response *>(response)->sum() = 42;
        ASSERT_EQ(RMW_RET_OK, rmw_send_loaned_response(service, &header.request_id, &response))
          << rmw_get_error_string().str;
        EXPECT_EQ(nullptr, response);
      }
      Plain::Response response;
      void * response_loan = nullptr;
      rmw_service_info_t response_header{};
      taken = false;
      for (int i = 0; i < 100 && !taken; ++i) {
        auto ret = region_client ?
          rmw_take_loaned_response(client, nullptr, &response_header, &response_loan, &taken) :
          rmw_take_response(client, &response_header, &response, &taken);
        ASSERT_EQ(RMW_RET_OK, ret) << rmw_get_error_string().str;
        if (!taken) {
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
      }
      ASSERT_TRUE(taken);
      EXPECT_EQ(sequence, response_header.request_id.sequence_number);
      if (region_client) {
        EXPECT_EQ(42, static_cast<Region::Response *>(response_loan)->sum());
        ASSERT_EQ(RMW_RET_OK, rmw_return_loaned_response_from_client(client, &response_loan));
      } else {
        EXPECT_EQ(42, response.sum);
      }
    }
  }
}

TEST_F(TestTakeSerialized, context_service_loans_enforce_directional_constraints) {
  using Service = rosidl_typesupport_xcdr_cpp_tests::srv::views::RegionViewFields;
  auto ts = rosidl_typesupport_cpp::get_service_type_support_handle<Service>();
  Service::Request::Constraints request_limits;
  request_limits.name.size = 4;
  request_limits.numbers.size = 2;
  Service::Response::Constraints response_limits;
  response_limits.result.size = 5;
  rosidl_runtime_c__message_context_t request_context{};
  request_context.constraints.type_specific = &request_limits;
  rosidl_runtime_c__message_context_t response_context{};
  response_context.constraints.type_specific = &response_limits;
  auto client = rmw_create_client_with_context(
    node, ts, &request_context, &response_context, "/service_constraints",
    &rmw_qos_profile_services_default);
  ASSERT_NE(nullptr, client) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_client(node, client)) << rmw_get_error_string().str;
  });
  auto service = rmw_create_service_with_context(
    node, ts, &request_context, &response_context, "/service_constraints",
    &rmw_qos_profile_services_default);
  ASSERT_NE(nullptr, service) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_service(node, service)) << rmw_get_error_string().str;
  });
  Service::Request::Constraints tighter = request_limits;
  tighter.name.size = 2;
  rosidl_runtime_c__message_context_t refinement{};
  refinement.constraints.type_specific = &tighter;
  void * request = nullptr;
  ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_request(client, &refinement, &request))
    << rmw_get_error_string().str;
  static_cast<Service::Request *>(request)->name() = "abc";
  int64_t sequence = 0;
  EXPECT_EQ(RMW_RET_ERROR, rmw_send_loaned_request(client, &request, &sequence));
  EXPECT_EQ(nullptr, request);
  rmw_reset_error();

  Service::Response::Constraints looser = response_limits;
  looser.result.size = 6;
  refinement.constraints.type_specific = &looser;
  void * response = nullptr;
  EXPECT_EQ(RMW_RET_INVALID_ARGUMENT, rmw_borrow_loaned_response(service, &refinement, &response));
  EXPECT_EQ(nullptr, response);
  rmw_reset_error();
}

// Take loops reuse one buffer when they skip a sample, so each payload must replace the last
TEST_F(TestTakeSerialized, cdr_buffer_takes_each_payload) {
  rmw_subscription_options_t options = rmw_get_default_subscription_options();
  rmw_subscription_t * sub = rmw_create_subscription(
    node, ROSIDL_GET_MSG_TYPE_SUPPORT(test_msgs, msg, Strings), "/test_take_serialized",
    &rmw_qos_profile_default, &options);
  ASSERT_NE(nullptr, sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, sub));
  });
  auto type_support = rmw_fastrtps_cpp::get_datareader(sub)->type();

  eprosima::fastcdr::FastBuffer buffer;
  rmw_fastrtps_shared_cpp::SerializedData data{
    rmw_fastrtps_shared_cpp::FASTDDS_SERIALIZED_DATA_TYPE_CDR_BUFFER, &buffer, nullptr};
  eprosima::fastdds::rtps::SerializedPayload_t skipped(8);
  skipped.length = skipped.max_size;
  std::memset(skipped.data, 'a', skipped.length);
  ASSERT_TRUE(type_support.deserialize(skipped, &data));

  eprosima::fastdds::rtps::SerializedPayload_t next(16);
  next.length = next.max_size;
  std::memset(next.data, 'b', next.length);
  ASSERT_TRUE(type_support.deserialize(next, &data));
  ASSERT_EQ(next.length, buffer.getBufferSize());
  EXPECT_EQ(0, std::memcmp(next.data, buffer.getBuffer(), next.length));
}

TEST_F(TestTakeSerialized, xcdr_context_casts_received_length_and_rejects_bad_data) {
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionBoundedVariable;
  auto handle = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>();
  auto writer = rmw_fastrtps_shared_cpp::XcdrContext::create(handle, nullptr, true);
  auto reader = rmw_fastrtps_shared_cpp::XcdrContext::create(handle, nullptr, false);
  ASSERT_NE(nullptr, writer) << rmw_get_error_string().str;
  ASSERT_NE(nullptr, reader) << rmw_get_error_string().str;
  ASSERT_GT(writer->max_size, 0u);
  rosidl_runtime_c__message_context_t unsupported{};
  unsupported.constraints.strict = true;
  EXPECT_EQ(nullptr, rmw_fastrtps_shared_cpp::XcdrContext::create(handle, &unsupported, true));
  rmw_reset_error();

  rmw_subscription_options_t options = rmw_get_default_subscription_options();
  rmw_subscription_t * sub = rmw_create_subscription(
    node, ROSIDL_GET_MSG_TYPE_SUPPORT(test_msgs, msg, Strings), "/test_xcdr_context",
    &rmw_qos_profile_default, &options);
  ASSERT_NE(nullptr, sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, sub));
  });
  auto type = rmw_fastrtps_cpp::get_datareader(sub)->type();
  EXPECT_TRUE(type->is_plain_ctx(writer, eprosima::fastdds::dds::XCDR_DATA_REPRESENTATION));
  EXPECT_FALSE(type->is_plain_ctx(reader, eprosima::fastdds::dds::XCDR_DATA_REPRESENTATION));
  EXPECT_FALSE(type->is_plain_ctx(writer, eprosima::fastdds::dds::XCDR2_DATA_REPRESENTATION));

  std::vector<uint8_t> storage(writer->max_size + 4);
  rosidl_memory_region_t region{{storage.data() + 4, 0}, writer->max_size};
  void * raw = nullptr;
  ASSERT_EQ(RCUTILS_RET_OK,
    rosidl_typesupport_xcdr_c_construct_message_at(handle, region, &raw));
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    rosidl_typesupport_xcdr_c_destroy_message(handle, raw);
  });
  auto * view = static_cast<View *>(raw);
  view->name() = "abc";
  view->values().resize(1);
  view->values()[0] = 17;
  view->tail() = 99;
  rmw_fastrtps_shared_cpp::SerializedData data{
    rmw_fastrtps_shared_cpp::FASTDDS_SERIALIZED_DATA_TYPE_ROS_MESSAGE, view, nullptr};
  auto size = type->calculate_serialized_size_ctx(
    writer, &data, eprosima::fastdds::dds::XCDR_DATA_REPRESENTATION);
  ASSERT_GT(size, 0u) << rmw_get_error_string().str;
  eprosima::fastdds::rtps::SerializedPayload_t payload(size);
  ASSERT_TRUE(type->serialize_ctx(
      writer, &data, payload, eprosima::fastdds::dds::XCDR_DATA_REPRESENTATION))
    << rmw_get_error_string().str;
  EXPECT_FALSE(type->serialize_ctx(
      writer, &data, payload, eprosima::fastdds::dds::XCDR2_DATA_REPRESENTATION));
  rmw_reset_error();

  auto * holder = static_cast<rmw_fastrtps_shared_cpp::SerializedData *>(
    type->create_data_ctx(reader));
  ASSERT_NE(nullptr, holder);
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    type->delete_data_ctx(reader, holder);
  });
  ASSERT_TRUE(type->deserialize_ctx(reader, payload, holder)) << rmw_get_error_string().str;
  ASSERT_NE(nullptr, holder->data);
  auto * received = static_cast<View *>(holder->data);
  EXPECT_EQ("abc", received->name().view());
  EXPECT_EQ(17u, received->values()[0]);
  EXPECT_EQ(99u, received->tail());
  rosidl_typesupport_xcdr_c_destroy_message(handle, holder->data);
  holder->data = nullptr;

  payload.length = 1;
  EXPECT_FALSE(type->deserialize_ctx(reader, payload, holder));
  EXPECT_EQ(nullptr, holder->data);
  rmw_reset_error();
}

TEST_F(TestTakeSerialized, creates_xcdr_publisher) {
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionBoundedMessage;
  auto handle = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>();
  auto options = rmw_get_default_publisher_options();
  rosidl_runtime_c__message_context_t context{};
  auto * publisher = rmw_create_publisher_with_context(
    node, handle, &context, "/test_xcdr_publisher", &rmw_qos_profile_default, &options);
  ASSERT_NE(nullptr, publisher) << rmw_get_error_string().str;
  EXPECT_TRUE(publisher->can_loan_messages);
  EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, publisher)) << rmw_get_error_string().str;
}

TEST_F(TestTakeSerialized, writer_history_failure_returns_loan) {
  const std::string xml =
    R"(
    <dds xmlns="http://www.eprosima.com"><profiles>
      <data_writer profile_name="/xcdr_full_writer">
        <topic><resourceLimitsQos>
          <max_samples>1</max_samples><max_instances>1</max_instances>
          <max_samples_per_instance>1</max_samples_per_instance>
          <allocated_samples>1</allocated_samples><extra_samples>2</extra_samples>
        </resourceLimitsQos></topic>
      </data_writer>
      <data_reader profile_name="/xcdr_full_writer">
        <topic><resourceLimitsQos>
          <max_samples>1</max_samples><max_instances>1</max_instances>
          <max_samples_per_instance>1</max_samples_per_instance>
          <allocated_samples>1</allocated_samples><extra_samples>1</extra_samples>
        </resourceLimitsQos></topic>
      </data_reader>
    </profiles></dds>)";
  auto * factory = eprosima::fastdds::dds::DomainParticipantFactory::get_instance();
  ASSERT_EQ(
    eprosima::fastdds::dds::RETCODE_OK,
    factory->load_XML_profiles_string(xml.c_str(), xml.size()));
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionBoundedMessage;
  using Plain = rosidl_typesupport_xcdr_cpp_tests::msg::BoundedMessage;
  auto handle = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>();
  auto qos = rmw_qos_profile_default;
  qos.history = RMW_QOS_POLICY_HISTORY_KEEP_ALL;
  qos.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE;
  qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
  auto pub_options = rmw_get_default_publisher_options();
  auto * publisher = rmw_create_publisher(node, handle, "/xcdr_full_writer", &qos, &pub_options);
  ASSERT_NE(nullptr, publisher) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, publisher));
  });
  auto sub_options = rmw_get_default_subscription_options();
  auto * sub = rmw_create_subscription(
    node, rosidl_typesupport_cpp::get_message_type_support_handle<Plain>(),
    "/xcdr_full_writer", &qos, &sub_options);
  ASSERT_NE(nullptr, sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, sub));
  });
  auto * writer = rmw_fastrtps_cpp::get_datawriter(publisher);
  ASSERT_EQ(1, writer->get_qos().resource_limits().max_samples);
  ASSERT_EQ(1, rmw_fastrtps_cpp::get_datareader(sub)->get_qos().resource_limits().max_samples);
  size_t matched = 0;
  for (int i = 0; i < 100 && !matched; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_publisher_count_matched_subscriptions(publisher, &matched));
    if (!matched) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_GT(matched, 0u);
  bool failed = false;
  for (int i = 0; i < 8 && !failed; ++i) {
    void * raw = nullptr;
    ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_message(publisher, handle, &raw))
      << rmw_get_error_string().str;
    static_cast<View *>(raw)->id() = i;
    auto result = rmw_publish_loaned_message(publisher, raw, nullptr);
    if (result != RMW_RET_OK) {
      failed = true;
      EXPECT_EQ(RMW_RET_ERROR, result);
      EXPECT_NE(
        nullptr, std::strstr(rmw_get_error_string().str, "failed to publish XCDR writer loan"));
      rmw_reset_error();
    }
  }
  ASSERT_TRUE(failed);
  void * raw = nullptr;
  ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_message(publisher, handle, &raw))
    << rmw_get_error_string().str;
  EXPECT_EQ(RMW_RET_OK, rmw_return_loaned_message_from_publisher(publisher, raw))
    << rmw_get_error_string().str;
}

TEST_F(TestTakeSerialized, rejects_context_on_ordinary_type_support) {
  using Plain = rosidl_typesupport_xcdr_cpp_tests::msg::BoundedMessage;
  auto handle = rosidl_typesupport_cpp::get_message_type_support_handle<Plain>();
  rosidl_runtime_c__message_context_t context{};
  auto pub_options = rmw_get_default_publisher_options();
  EXPECT_EQ(
    nullptr, rmw_create_publisher_with_context(
      node, handle, &context, "/test_plain_context", &rmw_qos_profile_default, &pub_options));
  EXPECT_TRUE(rmw_error_is_set());
  rmw_reset_error();
  auto sub_options = rmw_get_default_subscription_options();
  EXPECT_EQ(
    nullptr, rmw_create_subscription_with_context(
      node, handle, &context, "/test_plain_context", &rmw_qos_profile_default, &sub_options));
  EXPECT_TRUE(rmw_error_is_set());
  rmw_reset_error();
  auto xcdr_plain = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<Plain>();
  EXPECT_EQ(
    nullptr, rmw_create_publisher_with_context(
      node, xcdr_plain, &context, "/test_plain_context", &rmw_qos_profile_default, &pub_options));
  EXPECT_TRUE(rmw_error_is_set());
  rmw_reset_error();
  EXPECT_EQ(
    nullptr, rmw_create_subscription_with_context(
      node, xcdr_plain, &context, "/test_plain_context", &rmw_qos_profile_default, &sub_options));
  EXPECT_TRUE(rmw_error_is_set());
  rmw_reset_error();
}

TEST_F(TestTakeSerialized, rejects_keyed_region_endpoints) {
  using Plain = rosidl_typesupport_xcdr_cpp_tests::msg::Keyed;
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionKeyed;
  auto handle = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>();
  rosidl_runtime_c__message_context_t context{};
  auto pub_options = rmw_get_default_publisher_options();
  auto sub_options = rmw_get_default_subscription_options();
  const auto reject_endpoints = [&]() {
      EXPECT_EQ(
      nullptr, rmw_create_publisher_with_context(
        node, handle, &context, "/test_keyed_region", &rmw_qos_profile_default, &pub_options));
      EXPECT_TRUE(rmw_error_is_set());
      rmw_reset_error();
      EXPECT_EQ(
      nullptr, rmw_create_subscription_with_context(
        node, handle, &context, "/test_keyed_region", &rmw_qos_profile_default, &sub_options));
      EXPECT_TRUE(rmw_error_is_set());
      rmw_reset_error();
    };
  reject_endpoints();
  auto * publisher = rmw_create_publisher(
    node, rosidl_typesupport_cpp::get_message_type_support_handle<Plain>(),
    "/test_keyed_region", &rmw_qos_profile_default, &pub_options);
  ASSERT_NE(nullptr, publisher) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, publisher));
  });
  reject_endpoints();
}

TEST_F(TestTakeSerialized, empty_messages_interoperate_in_both_directions) {
  using Plain = rosidl_typesupport_xcdr_cpp_tests::msg::Empty;
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionEmpty;
  auto view_handle = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>();
  auto plain_handle = rosidl_typesupport_cpp::get_message_type_support_handle<Plain>();
  auto pub_options = rmw_get_default_publisher_options();
  auto sub_options = rmw_get_default_subscription_options();
  auto * view_pub = rmw_create_publisher(
    node, view_handle, "/empty_view_writer", &rmw_qos_profile_default, &pub_options);
  ASSERT_NE(nullptr, view_pub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, view_pub));
  });
  auto * plain_sub = rmw_create_subscription(
    node, plain_handle, "/empty_view_writer", &rmw_qos_profile_default, &sub_options);
  ASSERT_NE(nullptr, plain_sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, plain_sub));
  });
  auto * view_sub = rmw_create_subscription(
    node, view_handle, "/empty_view_reader", &rmw_qos_profile_default, &sub_options);
  ASSERT_NE(nullptr, view_sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, view_sub));
  });
  auto * plain_pub = rmw_create_publisher(
    node, plain_handle, "/empty_view_reader", &rmw_qos_profile_default, &pub_options);
  ASSERT_NE(nullptr, plain_pub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, plain_pub));
  });
  size_t view_matched = 0;
  size_t plain_matched = 0;
  for (int i = 0; i < 100 && (!view_matched || !plain_matched); ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_publisher_count_matched_subscriptions(view_pub, &view_matched));
    ASSERT_EQ(RMW_RET_OK, rmw_publisher_count_matched_subscriptions(plain_pub, &plain_matched));
    if (!view_matched || !plain_matched) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_GT(view_matched, 0u);
  ASSERT_GT(plain_matched, 0u);

  void * writer_loan = nullptr;
  ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_message(view_pub, view_handle, &writer_loan))
    << rmw_get_error_string().str;
  ASSERT_EQ(RMW_RET_OK, rmw_publish_loaned_message(view_pub, writer_loan, nullptr))
    << rmw_get_error_string().str;
  Plain outgoing;
  ASSERT_EQ(RMW_RET_OK, rmw_publish(plain_pub, &outgoing, nullptr))
    << rmw_get_error_string().str;

  Plain received;
  void * reader_loan = nullptr;
  bool plain_taken = false;
  bool view_taken = false;
  for (int i = 0; i < 100 && (!plain_taken || !view_taken); ++i) {
    if (!plain_taken) {
      ASSERT_EQ(RMW_RET_OK, rmw_take(plain_sub, &received, &plain_taken, nullptr))
        << rmw_get_error_string().str;
    }
    if (!view_taken) {
      ASSERT_EQ(RMW_RET_OK, rmw_take_loaned_message(view_sub, &reader_loan, &view_taken, nullptr))
        << rmw_get_error_string().str;
    }
    if (!plain_taken || !view_taken) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(plain_taken);
  ASSERT_TRUE(view_taken);
  ASSERT_NE(nullptr, reader_loan);
  EXPECT_EQ(RMW_RET_OK, rmw_return_loaned_message_from_subscription(view_sub, reader_loan))
    << rmw_get_error_string().str;
}

TEST_F(TestTakeSerialized, xcdr_bounded_publisher_loan_to_ordinary_subscription) {
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionBoundedMessage;
  using Plain = rosidl_typesupport_xcdr_cpp_tests::msg::BoundedMessage;
  auto handle = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>();
  auto sub_options = rmw_get_default_subscription_options();
  auto * sub = rmw_create_subscription(
    node, rosidl_typesupport_cpp::get_message_type_support_handle<Plain>(),
    "/test_xcdr_bounded_loan", &rmw_qos_profile_default, &sub_options);
  ASSERT_NE(nullptr, sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, sub)) << rmw_get_error_string().str;
  });
  auto pub_options = rmw_get_default_publisher_options();
  auto * publisher = rmw_create_publisher(
    node, handle, "/test_xcdr_bounded_loan", &rmw_qos_profile_default, &pub_options);
  ASSERT_NE(nullptr, publisher) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, publisher)) << rmw_get_error_string().str;
  });

  void * raw = nullptr;
  ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_message(publisher, handle, &raw))
    << rmw_get_error_string().str;
  ASSERT_NE(nullptr, raw);
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    if (raw) {
      EXPECT_EQ(RMW_RET_OK, rmw_return_loaned_message_from_publisher(publisher, raw))
        << rmw_get_error_string().str;
    }
  });
  auto * view = static_cast<View *>(raw);
  view->id() = 42;
  view->value() = 3.5;
  view->data()[0] = 123;
  EXPECT_EQ(RMW_RET_INVALID_ARGUMENT, rmw_destroy_publisher(node, publisher));
  rmw_reset_error();

  size_t matched = 0;
  for (int i = 0; i < 100 && !matched; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_publisher_count_matched_subscriptions(publisher, &matched));
    if (!matched) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_GT(matched, 0u);
  auto publish_result = rmw_publish_loaned_message(publisher, view, nullptr);
  raw = nullptr;
  ASSERT_EQ(RMW_RET_OK, publish_result) << rmw_get_error_string().str;
  Plain plain;
  bool taken = false;
  for (int i = 0; i < 100 && !taken; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_take(sub, &plain, &taken, nullptr))
      << rmw_get_error_string().str;
    if (!taken) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(taken);
  EXPECT_EQ(42u, plain.id);
  EXPECT_DOUBLE_EQ(3.5, plain.value);
  EXPECT_EQ(123u, plain.data[0]);
}

TEST_F(TestTakeSerialized, ordinary_publisher_to_xcdr_subscription_loan) {
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionBoundedMessage;
  using Plain = rosidl_typesupport_xcdr_cpp_tests::msg::BoundedMessage;
  auto handle = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>();
  auto sub_options = rmw_get_default_subscription_options();
  rosidl_runtime_c__message_context_t context{};
  auto * sub = rmw_create_subscription_with_context(
    node, handle, &context, "/test_xcdr_reader_loan", &rmw_qos_profile_default, &sub_options);
  ASSERT_NE(nullptr, sub) << rmw_get_error_string().str;
  EXPECT_TRUE(sub->can_loan_messages);
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, sub)) << rmw_get_error_string().str;
  });
  auto pub_options = rmw_get_default_publisher_options();
  auto * publisher = rmw_create_publisher(
    node, rosidl_typesupport_cpp::get_message_type_support_handle<Plain>(),
    "/test_xcdr_reader_loan", &rmw_qos_profile_default, &pub_options);
  ASSERT_NE(nullptr, publisher) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, publisher)) << rmw_get_error_string().str;
  });

  auto allocator = rcutils_get_default_allocator();
  auto filter = rmw_get_zero_initialized_content_filter_options();
  ASSERT_EQ(
    RMW_RET_OK, rmw_subscription_content_filter_options_init(
      "missing_field = 1", 0, nullptr, &allocator, &filter));
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_subscription_content_filter_options_fini(&filter, &allocator));
  });
  EXPECT_NE(RMW_RET_OK, rmw_subscription_set_content_filter(sub, &filter));
  rmw_reset_error();
  ASSERT_EQ(
    RMW_RET_OK, rmw_subscription_content_filter_options_set(
      "id >= 0", 0, nullptr, &allocator, &filter));
  auto * common = static_cast<rmw_dds_common::Context *>(this->context.impl->common);
  auto original_callback = common->publish_callback;
  auto * original_reader = rmw_fastrtps_cpp::get_datareader(sub);
  common->publish_callback = [](const rmw_publisher_t *, const void *) {
      return RMW_RET_ERROR;
    };
  auto failed_filter = rmw_subscription_set_content_filter(sub, &filter);
  common->publish_callback = original_callback;
  EXPECT_EQ(RMW_RET_ERROR, failed_filter);
  EXPECT_TRUE(rmw_error_is_set());
  rmw_reset_error();
  EXPECT_EQ(original_reader, rmw_fastrtps_cpp::get_datareader(sub));
  ASSERT_EQ(RMW_RET_OK, rmw_subscription_set_content_filter(sub, &filter))
    << rmw_get_error_string().str;

  size_t matched = 0;
  for (int i = 0; i < 100 && !matched; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_publisher_count_matched_subscriptions(publisher, &matched));
    if (!matched) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_GT(matched, 0u);
  for (uint32_t value : {42u, 43u}) {
    Plain plain;
    plain.id = value;
    plain.value = 3.5;
    plain.data[0] = 123;
    ASSERT_EQ(RMW_RET_OK, rmw_publish(publisher, &plain, nullptr)) << rmw_get_error_string().str;

    void * raw = nullptr;
    bool taken = false;
    for (int i = 0; i < 100 && !taken; ++i) {
      ASSERT_EQ(
        RMW_RET_OK, rmw_take_loaned_message_with_context(sub, nullptr, &raw, &taken, nullptr))
        << rmw_get_error_string().str;
      if (!taken) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }
    ASSERT_TRUE(taken);
    ASSERT_NE(nullptr, raw);
    auto * view = static_cast<View *>(raw);
    EXPECT_EQ(value, view->id());
    EXPECT_DOUBLE_EQ(3.5, view->value());
    EXPECT_EQ(123u, view->data()[0]);
    EXPECT_EQ(RMW_RET_INVALID_ARGUMENT, rmw_destroy_subscription(node, sub));
    rmw_reset_error();
    if (value == 42u) {
      ASSERT_EQ(
        RMW_RET_OK, rmw_subscription_content_filter_options_set(
          "", 0, nullptr, &allocator, &filter));
      EXPECT_NE(RMW_RET_OK, rmw_subscription_set_content_filter(sub, &filter));
      rmw_reset_error();
    }
    ASSERT_EQ(RMW_RET_OK, rmw_return_loaned_message_from_subscription(sub, raw))
      << rmw_get_error_string().str;
    EXPECT_NE(RMW_RET_OK, rmw_return_loaned_message_from_subscription(sub, raw));
    rmw_reset_error();
    if (value == 42u) {
      ASSERT_EQ(RMW_RET_OK, rmw_subscription_set_content_filter(sub, &filter))
        << rmw_get_error_string().str;
      matched = 0;
      for (int i = 0; i < 100 && !matched; ++i) {
        ASSERT_EQ(RMW_RET_OK, rmw_publisher_count_matched_subscriptions(publisher, &matched));
        if (!matched) {
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
      }
      ASSERT_GT(matched, 0u);
    }
  }
}

TEST_F(TestTakeSerialized, ordinary_subscription_filter_recreation_preserves_delivery) {
  using Plain = rosidl_typesupport_xcdr_cpp_tests::msg::BoundedMessage;
  auto handle = rosidl_typesupport_cpp::get_message_type_support_handle<Plain>();
  auto pub_options = rmw_get_default_publisher_options();
  auto sub_options = rmw_get_default_subscription_options();
  auto * publisher = rmw_create_publisher(
    node, handle, "/ordinary_filter", &rmw_qos_profile_default, &pub_options);
  ASSERT_NE(nullptr, publisher) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, publisher));
  });
  auto * sub = rmw_create_subscription(
    node, handle, "/ordinary_filter", &rmw_qos_profile_default, &sub_options);
  ASSERT_NE(nullptr, sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, sub));
  });
  auto allocator = rcutils_get_default_allocator();
  auto filter = rmw_get_zero_initialized_content_filter_options();
  ASSERT_EQ(
    RMW_RET_OK, rmw_subscription_content_filter_options_init(
      "id >= 0", 0, nullptr, &allocator, &filter));
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_subscription_content_filter_options_fini(&filter, &allocator));
  });
  ASSERT_EQ(RMW_RET_OK, rmw_subscription_set_content_filter(sub, &filter))
    << rmw_get_error_string().str;
  ASSERT_EQ(
    RMW_RET_OK, rmw_subscription_content_filter_options_set(
      "", 0, nullptr, &allocator, &filter));
  ASSERT_EQ(RMW_RET_OK, rmw_subscription_set_content_filter(sub, &filter))
    << rmw_get_error_string().str;
  size_t matched = 0;
  for (int i = 0; i < 100 && !matched; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_publisher_count_matched_subscriptions(publisher, &matched));
    if (!matched) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_GT(matched, 0u);
  Plain outgoing;
  outgoing.id = 42;
  ASSERT_EQ(RMW_RET_OK, rmw_publish(publisher, &outgoing, nullptr));
  Plain received;
  bool taken = false;
  for (int i = 0; i < 100 && !taken; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_take(sub, &received, &taken, nullptr));
    if (!taken) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(taken);
  EXPECT_EQ(42u, received.id);
}

TEST_F(TestTakeSerialized, ordinary_variable_message_to_constrained_xcdr_loan) {
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionUnboundedMessage;
  using Plain = rosidl_typesupport_xcdr_cpp_tests::msg::UnboundedMessage;
  auto handle = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>();
  View::Constraints limits;
  limits.name.size = 8;
  limits.data.size = 5;
  rosidl_runtime_c__message_context_t context{};
  context.constraints.type_specific = &limits;
  context.constraints.strict = true;
  auto sub_options = rmw_get_default_subscription_options();
  auto * sub = rmw_create_subscription_with_context(
    node, handle, &context, "/test_xcdr_variable_reader", &rmw_qos_profile_default, &sub_options);
  ASSERT_NE(nullptr, sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, sub)) << rmw_get_error_string().str;
  });
  limits.name.size = 1;
  auto pub_options = rmw_get_default_publisher_options();
  auto * publisher = rmw_create_publisher(
    node, rosidl_typesupport_cpp::get_message_type_support_handle<Plain>(),
    "/test_xcdr_variable_reader", &rmw_qos_profile_default, &pub_options);
  ASSERT_NE(nullptr, publisher) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, publisher)) << rmw_get_error_string().str;
  });
  size_t matched = 0;
  for (int i = 0; i < 100 && !matched; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_publisher_count_matched_subscriptions(publisher, &matched));
    if (!matched) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_GT(matched, 0u);
  Plain plain;
  plain.id = 42;
  plain.name = "abc";
  plain.data = {1, 2, 3};
  ASSERT_EQ(RMW_RET_OK, rmw_publish(publisher, &plain, nullptr)) << rmw_get_error_string().str;
  void * raw = nullptr;
  bool taken = false;
  for (int i = 0; i < 100 && !taken; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_take_loaned_message(sub, &raw, &taken, nullptr))
      << rmw_get_error_string().str;
    if (!taken) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(taken);
  ASSERT_NE(nullptr, raw);
  auto * view = static_cast<View *>(raw);
  EXPECT_EQ(42u, view->id());
  EXPECT_EQ("abc", view->name().view());
  ASSERT_EQ(3u, view->data().size());
  EXPECT_EQ(3u, view->data()[2]);
  EXPECT_EQ(RMW_RET_OK, rmw_return_loaned_message_from_subscription(sub, raw))
    << rmw_get_error_string().str;

  View::Constraints refined;
  refined.name.size = 9;
  refined.data.size = 5;
  rosidl_runtime_c__message_context_t per_loan{};
  per_loan.constraints.type_specific = &refined;
  raw = nullptr;
  taken = false;
  EXPECT_EQ(
    RMW_RET_INVALID_ARGUMENT,
    rmw_take_loaned_message_with_context(sub, &per_loan, &raw, &taken, nullptr));
  rmw_reset_error();

  refined.name.size = 2;
  refined.data.size = 0;
  ASSERT_EQ(RMW_RET_OK, rmw_publish(publisher, &plain, nullptr)) << rmw_get_error_string().str;
  rmw_ret_t take_result = RMW_RET_OK;
  for (int i = 0; i < 100 && take_result == RMW_RET_OK && !taken; ++i) {
    take_result = rmw_take_loaned_message_with_context(sub, &per_loan, &raw, &taken, nullptr);
    if (take_result == RMW_RET_OK && !taken) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  EXPECT_EQ(RMW_RET_ERROR, take_result);
  EXPECT_FALSE(taken);
  EXPECT_EQ(nullptr, raw);
  rmw_reset_error();

  plain.name = "ok";
  ASSERT_EQ(RMW_RET_OK, rmw_publish(publisher, &plain, nullptr)) << rmw_get_error_string().str;
  for (int i = 0; i < 100 && !taken; ++i) {
    ASSERT_EQ(
      RMW_RET_OK, rmw_take_loaned_message_with_context(sub, &per_loan, &raw, &taken, nullptr))
      << rmw_get_error_string().str;
    if (!taken) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(taken);
  ASSERT_NE(nullptr, raw);
  EXPECT_EQ("ok", static_cast<View *>(raw)->name().view());
  EXPECT_EQ(RMW_RET_OK, rmw_return_loaned_message_from_subscription(sub, raw))
    << rmw_get_error_string().str;

  auto allocator = rcutils_get_default_allocator();
  auto serialized = rmw_get_zero_initialized_serialized_message();
  ASSERT_EQ(RMW_RET_OK, rmw_serialized_message_init(&serialized, 0, &allocator));
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_serialized_message_fini(&serialized));
  });
  ASSERT_EQ(
    RMW_RET_OK, rmw_serialize(
      &plain, rosidl_typesupport_cpp::get_message_type_support_handle<Plain>(), &serialized))
    << rmw_get_error_string().str;
  rmw_reset_error();
  ASSERT_GT(serialized.buffer_length, 8u);
  serialized.buffer_length = 8;
  ASSERT_EQ(RMW_RET_OK, rmw_publish_serialized_message(publisher, &serialized, nullptr))
    << rmw_get_error_string().str;
  raw = nullptr;
  taken = false;
  take_result = RMW_RET_OK;
  for (int i = 0; i < 100 && take_result == RMW_RET_OK && !taken; ++i) {
    take_result = rmw_take_loaned_message(sub, &raw, &taken, nullptr);
    if (take_result == RMW_RET_OK && !taken) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  EXPECT_EQ(RMW_RET_ERROR, take_result);
  EXPECT_FALSE(taken);
  EXPECT_EQ(nullptr, raw);
  rmw_reset_error();

  ASSERT_EQ(RMW_RET_OK, rmw_publish(publisher, &plain, nullptr)) << rmw_get_error_string().str;
  for (int i = 0; i < 100 && !taken; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_take_loaned_message(sub, &raw, &taken, nullptr))
      << rmw_get_error_string().str;
    if (!taken) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(taken);
  ASSERT_NE(nullptr, raw);
  EXPECT_EQ("ok", static_cast<View *>(raw)->name().view());
  EXPECT_EQ(RMW_RET_OK, rmw_return_loaned_message_from_subscription(sub, raw))
    << rmw_get_error_string().str;
}

TEST_F(TestTakeSerialized, constrained_xcdr_publisher_loan_to_ordinary_variable_subscription) {
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionUnboundedMessage;
  using Plain = rosidl_typesupport_xcdr_cpp_tests::msg::UnboundedMessage;
  auto handle = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>();
  View::Constraints limits;
  limits.name.size = 8;
  limits.data.size = 5;
  rosidl_runtime_c__message_context_t context{};
  context.constraints.type_specific = &limits;
  context.constraints.strict = true;
  auto pub_options = rmw_get_default_publisher_options();
  auto * publisher = rmw_create_publisher_with_context(
    node, handle, &context, "/test_xcdr_variable_writer", &rmw_qos_profile_default, &pub_options);
  ASSERT_NE(nullptr, publisher) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, publisher)) << rmw_get_error_string().str;
  });
  limits.name.size = 1;
  auto sub_options = rmw_get_default_subscription_options();
  auto * sub = rmw_create_subscription(
    node, rosidl_typesupport_cpp::get_message_type_support_handle<Plain>(),
    "/test_xcdr_variable_writer", &rmw_qos_profile_default, &sub_options);
  ASSERT_NE(nullptr, sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, sub)) << rmw_get_error_string().str;
  });
  size_t matched = 0;
  for (int i = 0; i < 100 && !matched; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_publisher_count_matched_subscriptions(publisher, &matched));
    if (!matched) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_GT(matched, 0u);
  void * raw = nullptr;
  View::Constraints refined;
  refined.name.size = 9;
  refined.data.size = 5;
  rosidl_runtime_c__message_context_t per_loan{};
  per_loan.constraints.type_specific = &refined;
  EXPECT_EQ(
    RMW_RET_INVALID_ARGUMENT,
    rmw_borrow_loaned_message_with_context(publisher, handle, &per_loan, &raw));
  EXPECT_EQ(nullptr, raw);
  rmw_reset_error();

  refined.name.size = 2;
  refined.data.size = 0;
  ASSERT_EQ(
    RMW_RET_OK, rmw_borrow_loaned_message_with_context(publisher, handle, &per_loan, &raw))
    << rmw_get_error_string().str;
  ASSERT_NE(nullptr, raw);
  static_cast<View *>(raw)->name() = "abc";
  // An unrecognized pointer is rejected without transfer; a recognized loan
  // that violates the refinement is consumed, although neither call publishes.
  void * foreign = &limits;
  EXPECT_EQ(RMW_RET_INVALID_ARGUMENT, rmw_publish_region_loan(publisher, &foreign));
  EXPECT_EQ(&limits, foreign);
  rmw_reset_error();
  EXPECT_EQ(RMW_RET_ERROR, rmw_publish_region_loan(publisher, &raw));
  EXPECT_EQ(nullptr, raw);
  rmw_reset_error();
  raw = nullptr;
  ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_message(publisher, handle, &raw))
    << rmw_get_error_string().str;
  {
    View moved(std::move(*static_cast<View *>(raw)));
    EXPECT_EQ(RMW_RET_ERROR, rmw_publish_loaned_message(publisher, raw, nullptr));
    EXPECT_TRUE(rmw_error_is_set());
    rmw_reset_error();
  }
  raw = nullptr;
  ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_message(publisher, handle, &raw))
    << rmw_get_error_string().str;
  ASSERT_NE(nullptr, raw);
  auto * view = static_cast<View *>(raw);
  view->id() = 42;
  view->name() = "abc";
  const size_t reserved = view->backing_storage().size();
  view->data().resize(5);
  view->data()[4] = 0xff;
  view->data().resize(3);
  view->data()[0] = 1;
  view->data()[1] = 2;
  view->data()[2] = 3;
  ASSERT_EQ(RMW_RET_OK, rmw_publish_loaned_message(publisher, raw, nullptr))
    << rmw_get_error_string().str;
  auto wire = rmw_get_zero_initialized_serialized_message();
  auto allocator = rcutils_get_default_allocator();
  ASSERT_EQ(RMW_RET_OK, rmw_serialized_message_init(&wire, 0, &allocator));
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_serialized_message_fini(&wire));
  });
  bool taken = false;
  for (int i = 0; i < 100 && !taken; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_take_serialized_message(sub, &wire, &taken, nullptr))
      << rmw_get_error_string().str;
    if (!taken) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(taken);
  // Encapsulation, id, string length, "abc\0", sequence length, three bytes.
  constexpr size_t used = 4 + 4 + 4 + 4 + 4 + 3;
  ASSERT_LT(used, reserved);
  ASSERT_EQ(reserved, wire.buffer_length);
  for (size_t i = used; i < wire.buffer_length; ++i) {
    EXPECT_EQ(0u, wire.buffer[i]) << "trailing byte " << i;
  }
  Plain plain;
  ASSERT_EQ(RMW_RET_OK, rmw_deserialize(
      &wire, rosidl_typesupport_cpp::get_message_type_support_handle<Plain>(), &plain));
  EXPECT_EQ(42u, plain.id);
  EXPECT_EQ("abc", plain.name);
  ASSERT_EQ(3u, plain.data.size());
  EXPECT_EQ(3u, plain.data[2]);
}

TEST_F(TestTakeSerialized, region_filter_requires_type_object) {
  using Plain = rosidl_typesupport_xcdr_cpp_tests::msg::InnerValue;
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionInnerValue;
  auto sub_options = rmw_get_default_subscription_options();
  auto * sub = rmw_create_subscription(
    node, rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>(),
    "/region_only_filter", &rmw_qos_profile_default, &sub_options);
  ASSERT_NE(nullptr, sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, sub));
  });
  auto allocator = rcutils_get_default_allocator();
  auto filter = rmw_get_zero_initialized_content_filter_options();
  ASSERT_EQ(
    RMW_RET_OK, rmw_subscription_content_filter_options_init(
      "id >= 0", 0, nullptr, &allocator, &filter));
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_subscription_content_filter_options_fini(&filter, &allocator));
  });
  auto * original_reader = rmw_fastrtps_cpp::get_datareader(sub);
  EXPECT_NE(RMW_RET_OK, rmw_subscription_set_content_filter(sub, &filter));
  EXPECT_TRUE(rmw_error_is_set());
  rmw_reset_error();
  EXPECT_EQ(original_reader, rmw_fastrtps_cpp::get_datareader(sub));

  auto pub_options = rmw_get_default_publisher_options();
  auto * publisher = rmw_create_publisher(
    node, rosidl_typesupport_cpp::get_message_type_support_handle<Plain>(),
    "/region_only_filter", &rmw_qos_profile_default, &pub_options);
  ASSERT_NE(nullptr, publisher) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, publisher));
  });
  EXPECT_EQ(RMW_RET_OK, rmw_subscription_set_content_filter(sub, &filter))
    << rmw_get_error_string().str;
}

TEST_F(TestTakeSerialized, view_loans_use_independent_endpoint_constraints) {
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionUnboundedMessage;
  auto handle = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>();
  View::Constraints pub_limits;
  pub_limits.name.size = 8;
  pub_limits.data.size = 5;
  View::Constraints sub_limits;
  sub_limits.name.size = 2;
  sub_limits.data.size = 5;
  rosidl_runtime_c__message_context_t pub_context{};
  pub_context.constraints.type_specific = &pub_limits;
  pub_context.constraints.strict = true;
  rosidl_runtime_c__message_context_t sub_context{};
  sub_context.constraints.type_specific = &sub_limits;
  sub_context.constraints.strict = true;
  auto pub_options = rmw_get_default_publisher_options();
  auto * publisher = rmw_create_publisher_with_context(
    node, handle, &pub_context, "/test_xcdr_independent", &rmw_qos_profile_default, &pub_options);
  ASSERT_NE(nullptr, publisher) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, publisher)) << rmw_get_error_string().str;
  });
  auto sub_options = rmw_get_default_subscription_options();
  auto * sub = rmw_create_subscription_with_context(
    node, handle, &sub_context, "/test_xcdr_independent", &rmw_qos_profile_default, &sub_options);
  ASSERT_NE(nullptr, sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, sub)) << rmw_get_error_string().str;
  });
  size_t matched = 0;
  for (int i = 0; i < 100 && !matched; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_publisher_count_matched_subscriptions(publisher, &matched));
    if (!matched) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_GT(matched, 0u);
  for (const char * name : {"abc", "ok"}) {
    void * raw = nullptr;
    ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_message(publisher, handle, &raw))
      << rmw_get_error_string().str;
    ASSERT_NE(nullptr, raw);
    auto * view = static_cast<View *>(raw);
    view->id() = 42;
    view->name() = name;
    view->data().resize(1);
    view->data()[0] = 7;
    ASSERT_EQ(RMW_RET_OK, rmw_publish_loaned_message(publisher, raw, nullptr))
      << rmw_get_error_string().str;
    raw = nullptr;
    bool taken = false;
    rmw_ret_t result = RMW_RET_OK;
    for (int i = 0; i < 100 && result == RMW_RET_OK && !taken; ++i) {
      result = rmw_take_loaned_message_with_context(sub, nullptr, &raw, &taken, nullptr);
      if (result == RMW_RET_OK && !taken) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }
    if (std::strcmp(name, "abc") == 0) {
      EXPECT_EQ(RMW_RET_ERROR, result);
      EXPECT_FALSE(taken);
      EXPECT_EQ(nullptr, raw);
      rmw_reset_error();
    } else {
      ASSERT_EQ(RMW_RET_OK, result) << rmw_get_error_string().str;
      ASSERT_TRUE(taken);
      ASSERT_NE(nullptr, raw);
      auto * received = static_cast<View *>(raw);
      EXPECT_EQ("ok", received->name().view());
      EXPECT_EQ(7u, received->data()[0]);
      EXPECT_EQ(RMW_RET_OK, rmw_return_loaned_message_from_subscription(sub, raw))
        << rmw_get_error_string().str;
    }
  }
}

TEST_F(TestTakeSerialized, xcdr_publisher_loans_interoperate_with_ordinary_subscription) {
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionBoundedVariable;
  using Plain = rosidl_typesupport_xcdr_cpp_tests::msg::BoundedVariable;
  auto handle = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>();
  auto pub_options = rmw_get_default_publisher_options();
  auto * publisher = rmw_create_publisher(
    node, handle, "/test_xcdr_loan", &rmw_qos_profile_default, &pub_options);
  ASSERT_NE(nullptr, publisher) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, publisher)) << rmw_get_error_string().str;
  });
  auto sub_options = rmw_get_default_subscription_options();
  auto * sub = rmw_create_subscription(
    node, rosidl_typesupport_cpp::get_message_type_support_handle<Plain>(),
    "/test_xcdr_loan", &rmw_qos_profile_default, &sub_options);
  ASSERT_NE(nullptr, sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, sub)) << rmw_get_error_string().str;
  });

  void * raw = nullptr;
  ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_message(publisher, handle, &raw))
    << rmw_get_error_string().str;
  ASSERT_NE(nullptr, raw);
  ASSERT_EQ(RMW_RET_OK, rmw_return_loaned_message_from_publisher(publisher, raw))
    << rmw_get_error_string().str;
  raw = nullptr;
  ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_message(publisher, handle, &raw))
    << rmw_get_error_string().str;
  auto * view = static_cast<View *>(raw);
  view->name() = "abc";
  view->values().resize(1);
  view->values()[0] = 17;
  view->tail() = 99;

  size_t matched = 0;
  for (int i = 0; i < 100 && !matched; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_publisher_count_matched_subscriptions(publisher, &matched));
    if (!matched) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_GT(matched, 0u);
  ASSERT_EQ(RMW_RET_OK, rmw_publish_loaned_message(publisher, view, nullptr))
    << rmw_get_error_string().str;
  Plain plain;
  bool taken = false;
  for (int i = 0; i < 100 && !taken; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_take(sub, &plain, &taken, nullptr))
      << rmw_get_error_string().str;
    if (!taken) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(taken);
  EXPECT_EQ("abc", plain.name);
  ASSERT_EQ(1u, plain.values.size());
  EXPECT_EQ(17u, plain.values[0]);
  EXPECT_TRUE(plain.wide.empty());
  EXPECT_TRUE(plain.wide_array[0].empty());
  EXPECT_TRUE(plain.wide_array[1].empty());
  EXPECT_EQ(99u, plain.tail);
}

TEST_F(TestTakeSerialized, wide_string_publisher_loan_to_ordinary_subscription) {
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionBoundedVariable;
  using Plain = rosidl_typesupport_xcdr_cpp_tests::msg::BoundedVariable;
  auto handle = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>();
  auto pub_options = rmw_get_default_publisher_options();
  auto sub_options = rmw_get_default_subscription_options();
  auto * publisher = rmw_create_publisher(
    node, handle, "/test_wide_writer", &rmw_qos_profile_default, &pub_options);
  ASSERT_NE(nullptr, publisher) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, publisher)) << rmw_get_error_string().str;
  });
  auto * sub = rmw_create_subscription(
    node, rosidl_typesupport_cpp::get_message_type_support_handle<Plain>(),
    "/test_wide_writer", &rmw_qos_profile_default, &sub_options);
  ASSERT_NE(nullptr, sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, sub)) << rmw_get_error_string().str;
  });
  size_t matched = 0;
  for (int i = 0; i < 100 && !matched; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_publisher_count_matched_subscriptions(publisher, &matched));
    if (!matched) {std::this_thread::sleep_for(std::chrono::milliseconds(20));}
  }
  ASSERT_GT(matched, 0u);
  void * raw = nullptr;
  ASSERT_EQ(RMW_RET_OK, rmw_borrow_loaned_message(publisher, handle, &raw))
    << rmw_get_error_string().str;
  auto * view = static_cast<View *>(raw);
  view->wide().assign(std::u16string_view(u"A\0\u20ac", 3));
  view->wide_array()[0] = u"one";
  view->wide_array()[1] = u"two";
  view->tail() = 99;
  ASSERT_EQ(RMW_RET_OK, rmw_publish_loaned_message(publisher, view, nullptr))
    << rmw_get_error_string().str;
  Plain plain;
  bool taken = false;
  for (int i = 0; i < 100 && !taken; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_take(sub, &plain, &taken, nullptr))
      << rmw_get_error_string().str;
    if (!taken) {std::this_thread::sleep_for(std::chrono::milliseconds(20));}
  }
  ASSERT_TRUE(taken);
  EXPECT_EQ(std::u16string(u"A\0\u20ac", 3), plain.wide);
  EXPECT_EQ(u"one", plain.wide_array[0]);
  EXPECT_EQ(u"two", plain.wide_array[1]);
  EXPECT_EQ(99u, plain.tail);
}

TEST_F(TestTakeSerialized, ordinary_publisher_to_wide_string_subscription_loan) {
  using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionBoundedVariable;
  using Plain = rosidl_typesupport_xcdr_cpp_tests::msg::BoundedVariable;
  auto handle = rosidl_typesupport_xcdr_cpp::get_message_type_support_handle<View>();
  auto pub_options = rmw_get_default_publisher_options();
  auto sub_options = rmw_get_default_subscription_options();
  auto * sub = rmw_create_subscription(
    node, handle, "/test_wide_reader", &rmw_qos_profile_default, &sub_options);
  ASSERT_NE(nullptr, sub) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_subscription(node, sub)) << rmw_get_error_string().str;
  });
  auto * publisher = rmw_create_publisher(
    node, rosidl_typesupport_cpp::get_message_type_support_handle<Plain>(),
    "/test_wide_reader", &rmw_qos_profile_default, &pub_options);
  ASSERT_NE(nullptr, publisher) << rmw_get_error_string().str;
  OSRF_TESTING_TOOLS_CPP_SCOPE_EXIT(
  {
    EXPECT_EQ(RMW_RET_OK, rmw_destroy_publisher(node, publisher)) << rmw_get_error_string().str;
  });
  size_t matched = 0;
  for (int i = 0; i < 100 && !matched; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_publisher_count_matched_subscriptions(publisher, &matched));
    if (!matched) {std::this_thread::sleep_for(std::chrono::milliseconds(20));}
  }
  ASSERT_GT(matched, 0u);
  Plain plain;
  plain.wide = std::u16string(u"A\0\u20ac", 3);
  plain.wide_array[0] = u"one";
  plain.wide_array[1] = u"two";
  plain.tail = 99;
  ASSERT_EQ(RMW_RET_OK, rmw_publish(publisher, &plain, nullptr)) << rmw_get_error_string().str;
  void * raw = nullptr;
  bool taken = false;
  for (int i = 0; i < 100 && !taken; ++i) {
    ASSERT_EQ(RMW_RET_OK, rmw_take_loaned_message(sub, &raw, &taken, nullptr))
      << rmw_get_error_string().str;
    if (!taken) {std::this_thread::sleep_for(std::chrono::milliseconds(20));}
  }
  ASSERT_TRUE(taken);
  ASSERT_NE(nullptr, raw);
  auto * view = static_cast<View *>(raw);
  EXPECT_EQ(plain.wide, view->wide().to_string());
  EXPECT_EQ(plain.wide_array[0], view->wide_array()[0].to_string());
  EXPECT_EQ(plain.wide_array[1], view->wide_array()[1].to_string());
  EXPECT_EQ(99u, view->tail());
  ASSERT_EQ(RMW_RET_OK, rmw_return_loaned_message_from_subscription(sub, raw))
    << rmw_get_error_string().str;
}
