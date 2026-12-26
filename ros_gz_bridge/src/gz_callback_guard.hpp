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

#ifndef GZ_CALLBACK_GUARD_HPP_
#define GZ_CALLBACK_GUARD_HPP_

#include <atomic>
#include <mutex>

namespace ros_gz_bridge
{

/// \brief Lets a bridge wait for a Gazebo Transport callback that is already running.
///
/// Gazebo Transport runs a callback from a copy of its handler list, so neither
/// Unsubscribe() nor destroying the node waits for a callback that is in flight.
/// Without a wait, that callback can still be using (or dropping the last
/// reference to) the ROS publisher while the bridge is torn down and
/// rclcpp is shut down.
///
/// The callback and the bridge handle co-own one guard (a shared_ptr), so the
/// guard outlives the handle. The callback runs its body through Run(); the
/// handle calls Close() before it releases the publisher.
///
/// The mutex is not recursive: the function passed to Run() must not call Run()
/// or Close() on the same guard, and Close() must not be called from inside a
/// callback, or that thread deadlocks.
class GzCallbackGuard
{
public:
  /// \brief Run `fn` unless the guard is closed. The lock is held for all of `fn`.
  /// \return True if `fn` ran.
  template<typename F>
  bool Run(F && fn)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // Checked under the lock: a callback that holds it has already passed this test.
    if (closed_) {
      return false;
    }
    fn();
    return true;
  }

  /// \brief Block until a running callback returns, then make later callbacks no-ops.
  /// Do not hold the lock while calling into Gazebo Transport.
  void Close()
  {
    // Set before taking the lock. std::mutex is not fair, so callbacks queued back to back can
    // keep winning it; once closed_ is set, the next one returns at once and frees the lock.
    closed_ = true;
    std::lock_guard<std::mutex> lock(mutex_);
  }

private:
  std::mutex mutex_;
  std::atomic<bool> closed_{false};
};

}  // namespace ros_gz_bridge

#endif  // GZ_CALLBACK_GUARD_HPP_
