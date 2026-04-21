#pragma once

#include <algorithm>
#include <limits>
#include <map>
#include <memory>
#include <mutex>  // NOLINT
#include <string>
#include <utility>
#include <vector>

namespace fusion {

template <typename T> using ConstPtr = std::shared_ptr<T const>;

template <typename MsgType>
using TimestampedMsgQueue = std::map<double, ConstPtr<MsgType>>;

template <typename MsgType>
using TimestampedMsg = std::pair<double, ConstPtr<MsgType>>;

template <typename MsgType>
bool operator<(const TimestampedMsg<MsgType>& lhs,
               const TimestampedMsg<MsgType>& rhs) {
  return lhs.first < rhs.first;
}

template <typename MsgType> class MessageBuffer {
 public:
  explicit MessageBuffer(int max_size, double time_window)
      : max_size_(max_size), time_window_(time_window) {}
  ~MessageBuffer() = default;

  bool Add(double timestamp,
    const ConstPtr<MsgType>& message) {
    queue_[timestamp] = message;
    RemoveStaleData();
    return true;
  }

  bool IsValid(const ConstPtr<MsgType>& message) {
    return true;
  }

  TimestampedMsg<MsgType> Latest(double timestamp) {
    TimestampedMsg<MsgType> ret;
    ret.first = 0.0;
    ret.second = nullptr;
    auto it = RemoveStaleData(timestamp);
    while (it != queue_.end() && it->first <= timestamp) {
      if (IsValid(it->second)) {
        ret = *it;
      }
      it = queue_.erase(it);
    }
    latest_invoke_timestamp_ = timestamp;
    invoke_count_++;
    return ret;
  }

  void LatestMulti(
      double timestamp,
      std::vector<TimestampedMsg<MsgType> >* msgs) {
    if (msgs == nullptr) {
      return;
    }
    msgs->clear();
    auto it = RemoveStaleData(timestamp);
    while (it != queue_.end() && it->first <= timestamp) {
      msgs->push_back(*it);
      it = queue_.erase(it);
    }
    latest_invoke_timestamp_ = timestamp;
    invoke_count_++;
  }

  TimestampedMsg<MsgType> Latest() {
    TimestampedMsg<MsgType> ret;
    ret.first = 0.0;
    ret.second = nullptr;
    for (auto it = queue_.rbegin(); it != queue_.rend(); ++it) {
      if (IsValid(it->second)) {
        ret = *it;
        break;
      }
    }
    if (ret.second == nullptr && !queue_.empty()) {
      ret = *queue_.rbegin();
    }
    queue_.clear();
    invoke_count_++;
    return ret;
  }

  void LatestMulti(std::vector<TimestampedMsg<MsgType> >* msgs) {
    if (msgs == nullptr) {
      return;
    }
    msgs->clear();
    for (auto& it = queue_.begin(); it != queue_.end(); ++it) {
      msgs->push_back(*it);
    }
    queue_.clear();
    invoke_count_++;
  }

  bool IsEmpty() const { return queue_.empty(); }

  size_t Size() const { return queue_.size(); }

  int InvokeCount() const { return invoke_count_; }

  double LatestInvokeTimestamp() const { return latest_invoke_timestamp_; }

 protected:
  void RemoveStaleData() {
    int queue_size = queue_.size();
    auto it = queue_.begin();
    while (queue_size > max_size_) {
      it = queue_.erase(it);
      queue_size--;
    }
  }

  typename TimestampedMsgQueue<MsgType>::iterator
    RemoveStaleData(double timestamp) {
    typename TimestampedMsgQueue<MsgType>::iterator it = queue_.begin();
    while (it != queue_.end() && timestamp - it->first > time_window_) {
      it = queue_.erase(it);
    }
    return it;
  }

 protected:
  TimestampedMsgQueue<MsgType> queue_;
  int invoke_count_ = 0;
  double latest_invoke_timestamp_ = 0.0;
  int max_size_ = 10;
  double time_window_ = 1.0;
};

template <typename MsgType>
using MessageBufferMap = std::map<std::string, MessageBuffer<MsgType>>;

template <typename MsgType>
class MultiMessageBuffer {
 public:
  MultiMessageBuffer() = default;
  ~MultiMessageBuffer() = default;

  void Init(int max_buffer_size, double time_window) {
    max_buffer_size_ = max_buffer_size;
    time_window_ = time_window;
    buffers_.clear();
  }

  bool Add(const std::string& sensor_name,
    double timestamp, const ConstPtr<MsgType>& message) {
    auto it = buffers_.find(sensor_name);
    if (it == buffers_.end()) {
      auto res =
        buffers_.insert(std::make_pair(
          sensor_name, MessageBuffer<MsgType>(
          max_buffer_size_, time_window_)));
      it = res.first;
    }
    able_to_get_ = true;

    // std::cout << "[Add] sensor=" << sensor_name
    //   << " size=" << buffers_[sensor_name].Size()
    //   << " able_to_get=" << able_to_get_ << std::endl;

    return it->second.Add(timestamp, message);
  }

  void Latest(double timestamp,
    std::vector<ConstPtr<MsgType>>* msgs) {
    if (msgs == nullptr || buffers_.empty()) {
      return;
    }
    msgs->clear();
    typename MessageBufferMap<MsgType>::iterator start_it =
        buffers_.find(latest_query_sensor_);
    if (start_it == buffers_.end()) {
      start_it = buffers_.begin();
    } else {
      ++start_it;
      if (start_it == buffers_.end()) {
        start_it = buffers_.begin();
      }
    }
    TimestampedMsg<MsgType> tmsg;
    tmsg.first = 0.0;
    tmsg.second = nullptr;
    typename MessageBufferMap<MsgType>::iterator it = start_it;
    for (; it != buffers_.end(); ++it) {
      tmsg = it->second.Latest(timestamp);
      if (tmsg.second != nullptr) {
        break;
      }
    }
    if (it == buffers_.end()) {
        it = buffers_.begin();
      for (; it != start_it; ++it) {
        tmsg = it->second.Latest(timestamp);
        if (tmsg.second != nullptr) {
          break;
        }
      }
    }
    if (tmsg.second != nullptr) {
      msgs->push_back(tmsg.second);
      latest_query_sensor_ = it->first;
    }
    if (msgs->empty()) {
      able_to_get_ = false;
    }
  }

  void LatestMulti(double timestamp,
    std::vector<ConstPtr<MsgType>>* msgs) {
    if (msgs == nullptr || buffers_.empty()) {
      return;
    }
    msgs->clear();
    std::vector<TimestampedMsg<MsgType>> vmsg;
    typename MessageBufferMap<MsgType>::iterator start_it =
        buffers_.find(latest_query_sensor_);
    if (start_it == buffers_.end()) {
      start_it = buffers_.begin();
    } else {
      ++start_it;
      if (start_it == buffers_.end()) {
        start_it = buffers_.begin();
      }
    }
    typename MessageBufferMap<MsgType>::iterator it = start_it;
    for (; it != buffers_.end(); ++it) {
      it->second.LatestMulti(timestamp, &vmsg);
      if (!vmsg.empty()) {
        latest_query_sensor_ = it->first;
        break;
      }
    }
    if (it == buffers_.end()) {
      it = buffers_.begin();
      for (; it != start_it; ++it) {
        it->second.LatestMulti(timestamp, &vmsg);
        if (!vmsg.empty()) {
          latest_query_sensor_ = it->first;
          break;
        }
      }
    }
    std::sort(vmsg.begin(), vmsg.end());
    for (auto& elem : vmsg) {
      msgs->push_back(elem.second);
    }
    if (msgs->empty()) {
      able_to_get_ = false;
    }
  }

  void Latest(std::vector<ConstPtr<MsgType>>* msgs) {
    if (msgs == nullptr || buffers_.empty()) {
      return;
    }
    msgs->clear();
    typename MessageBufferMap<MsgType>::iterator start_it =
        buffers_.find(latest_query_sensor_);
    if (start_it == buffers_.end()) {
      start_it = buffers_.begin();
    } else {
      ++start_it;
      if (start_it == buffers_.end()) {
        start_it = buffers_.begin();
      }
    }
    TimestampedMsg<MsgType> tmsg;
    tmsg.first = 0.0;
    tmsg.second = nullptr;
    typename MessageBufferMap<MsgType>::iterator it = start_it;
    for (; it != buffers_.end(); ++it) {
      tmsg = it->second.Latest();
      if (tmsg.second != nullptr) {
        break;
      }
    }
    if (it == buffers_.end()) {
      it = buffers_.begin();
      for (; it != start_it; ++it) {
        tmsg = it->second.Latest();
        if (tmsg.second != nullptr) {
          break;
        }
      }
    }
    if (tmsg.second != nullptr) {
      msgs->push_back(tmsg.second);
      latest_query_sensor_ = it->first;
    }
    if (msgs->empty()) {
      able_to_get_ = false;
    }
  }

  void LatestMulti(std::vector<ConstPtr<MsgType>>* msgs) {
    if (msgs == nullptr || buffers_.empty()) {
      return;
    }
    msgs->clear();
    std::vector<TimestampedMsg<MsgType>> vmsg;
    typename MessageBufferMap<MsgType>::iterator start_it =
      buffers_.find(latest_query_sensor_);
    if (start_it == buffers_.end()) {
      start_it = buffers_.begin();
    } else {
      ++start_it;
      if (start_it == buffers_.end()) {
        start_it = buffers_.begin();
      }
    }
    typename MessageBufferMap<MsgType>::iterator it = start_it;
    for (; it != buffers_.end(); ++it) {
      it->second.LatestMulti(&vmsg);
      if (!vmsg.empty()) {
        latest_query_sensor_ = it->first;
        break;
      }
    }
    if (it == buffers_.end()) {
        it = buffers_.begin();
      for (; it != start_it; ++it) {
        it->second.LatestMulti(&vmsg);
        if (!vmsg.empty()) {
          latest_query_sensor_ = it->first;
          break;
        }
      }
    }
    std::sort(vmsg.begin(), vmsg.end());
    for (auto& elem : vmsg) {
      msgs->push_back(elem.second);
    }
    if (msgs->empty()) {
      able_to_get_ = false;
    }
  }

  bool IsEmpty() const {
    for (auto it = buffers_.begin(); it != buffers_.end(); ++it) {
      if (!it->second.IsEmpty()) {
        return false;
      }
    }
    return true;
  }

  bool AbleToGet() const { return IsEmpty() ? false : able_to_get_; }

  void SetAbleToGet() { able_to_get_ = true; }

 protected:
  MessageBufferMap<MsgType> buffers_;
  int max_buffer_size_ = 10;
  double time_window_ = 1.0;  // in second
  bool able_to_get_ = false;
  std::string latest_query_sensor_;
};

template <typename MsgType>
class NonTriggerAccessor {
 public:
  void Init(int max_buffer_size, double time_window) {
    max_buffer_size_ = max_buffer_size;
    time_window_ = time_window;
    buffers_.clear();
  }

  bool Add(const std::string& sensor_name, double ts,
           const ConstPtr<MsgType>& msg) {
    auto it = buffers_.find(sensor_name);
    if (it == buffers_.end()) {
      it = buffers_.emplace(
            sensor_name, MessageBuffer<MsgType>(max_buffer_size_, time_window_)).first;
    }
    able_to_get_ = true;
    return it->second.Add(ts, msg);
  }

  // 取某一个 sensor 在 timestamp 之前(<=)的最新一帧
  TimestampedMsg<MsgType> LatestFrom(const std::string& sensor_name, double timestamp) {
    TimestampedMsg<MsgType> ret{0.0, nullptr};
    auto it = buffers_.find(sensor_name);
    if (it == buffers_.end()) return ret;
    return it->second.Latest(timestamp);
  }

  bool IsEmpty(const std::string& sensor_name) const {
    auto it = buffers_.find(sensor_name);
    if (it == buffers_.end()) return true;
    return it->second.IsEmpty();
  }

  bool AnyData() const {
    for (const auto& kv : buffers_) {
      if (!kv.second.IsEmpty()) return true;
    }
    return false;
  }

  bool AbleToGet() const { return AnyData() ? able_to_get_ : false; }
  void SetAbleToGet() { able_to_get_ = true; }

 private:
  std::map<std::string, MessageBuffer<MsgType>> buffers_;
  int max_buffer_size_ = 10;
  double time_window_ = 1.0;
  bool able_to_get_ = false;
};


}  // namespace fusion_interface

