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

#ifndef RMW_FASTRTPS_SHARED_CPP__LOAN_MANAGER_HPP_
#define RMW_FASTRTPS_SHARED_CPP__LOAN_MANAGER_HPP_

#include <memory>
#include <mutex>
#include <new>
#include <utility>

#include "fastdds/dds/core/LoanableCollection.hpp"
#include "fastdds/dds/subscriber/SampleInfo.hpp"
#include "fastdds/utils/collections/ResourceLimitedVector.hpp"
#include "rcpputils/thread_safety_annotations.hpp"

namespace rmw_fastrtps_shared_cpp
{

struct GenericSequence : public eprosima::fastdds::dds::LoanableCollection
{
  void resize(size_type /*new_length*/) override
  {
    throw std::bad_alloc();
  }
};

struct LoanManager
{
  struct Item
  {
    enum class State {active, reserved, pending};
    GenericSequence data_seq{};
    eprosima::fastdds::dds::SampleInfoSeq info_seq{};
    void * view{nullptr};
    State state{State::active};
  };

  explicit LoanManager(const eprosima::fastdds::ResourceLimitedContainerConfig & items_cfg)
  : items(items_cfg)
  {
  }

  bool add_item(std::unique_ptr<Item> & item)
  {
    std::lock_guard<std::mutex> guard(mtx);
    try {
      return items.push_back(std::move(item)) != nullptr;
    } catch (const std::bad_alloc &) {
      return false;
    }
  }

  std::unique_ptr<Item> erase_item(void * loaned_message)
  {
    std::lock_guard<std::mutex> guard(mtx);
    for (auto it = items.begin(); it != items.end(); ++it) {
      if ((*it)->state == Item::State::active &&
        loaned_message == ((*it)->view ? (*it)->view : (*it)->data_seq.buffer()[0]))
      {
        auto result = std::move(*it);
        items.erase(it);
        return result;
      }
    }
    return nullptr;
  }

  bool reserve_item(std::unique_ptr<Item> & item)
  {
    item->state = Item::State::reserved;
    return add_item(item);
  }

  void activate_item(Item * item, void * view)
  {
    std::lock_guard<std::mutex> guard(mtx);
    item->view = view;
    item->state = Item::State::active;
  }

  Item * begin_return(void * view)
  {
    std::lock_guard<std::mutex> guard(mtx);
    for (auto & item : items) {
      if (item->state == Item::State::active && item->view == view) {
        item->state = Item::State::reserved;
        return item.get();
      }
    }
    return nullptr;
  }

  void mark_pending(Item * item)
  {
    std::lock_guard<std::mutex> guard(mtx);
    item->view = nullptr;
    item->state = Item::State::pending;
  }

  void remove_reserved(Item * item)
  {
    std::lock_guard<std::mutex> guard(mtx);
    for (auto it = items.begin(); it != items.end(); ++it) {
      if (it->get() == item) {
        items.erase(it);
        return;
      }
    }
  }

  template<typename Return>
  bool retry_pending(Return && return_loan)
  {
    std::lock_guard<std::mutex> guard(mtx);
    for (auto it = items.begin(); it != items.end(); ) {
      if ((*it)->state != Item::State::pending) {
        ++it;
        continue;
      }
      if (!return_loan(**it)) {
        return false;
      }
      it = items.erase(it);
    }
    return true;
  }

  bool empty()
  {
    std::lock_guard<std::mutex> guard(mtx);
    return items.empty();
  }

private:
  std::mutex mtx;
  using ItemVector = eprosima::fastdds::ResourceLimitedVector<std::unique_ptr<Item>>;
  ItemVector items RCPPUTILS_TSA_GUARDED_BY(mtx);
};

}  // namespace rmw_fastrtps_shared_cpp

#endif  // RMW_FASTRTPS_SHARED_CPP__LOAN_MANAGER_HPP_
