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

#ifndef XCDR_SERVICE_HPP_
#define XCDR_SERVICE_HPP_

#include "fastdds/dds/subscriber/DataReader.hpp"
#include "rmw/rmw.h"
#include "rmw_fastrtps_shared_cpp/loan_manager.hpp"

namespace rmw_fastrtps_cpp
{

rmw_ret_t cleanup_xcdr_reader_loans(
  eprosima::fastdds::dds::DataReader * reader, rmw_fastrtps_shared_cpp::LoanManager * manager);

}  // namespace rmw_fastrtps_cpp

#endif  // XCDR_SERVICE_HPP_
