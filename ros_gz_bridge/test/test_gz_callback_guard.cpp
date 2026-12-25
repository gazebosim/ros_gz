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

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <thread>

#include "gz_callback_guard.hpp"

using ros_gz_bridge::GzCallbackGuard;

TEST(GzCallbackGuard, RunsTheCallbackWhileOpen)
{
  GzCallbackGuard guard;
  int calls = 0;
  EXPECT_TRUE(guard.Run([&calls] {++calls;}));
  EXPECT_EQ(1, calls);
}

TEST(GzCallbackGuard, SkipsTheCallbackOnceClosed)
{
  GzCallbackGuard guard;
  guard.Close();
  int calls = 0;
  EXPECT_FALSE(guard.Run([&calls] {++calls;}));
  EXPECT_EQ(0, calls);
}

// Gazebo Transport runs callbacks from a copy of its handler list, so an
// unsubscribe does not wait for a callback that is already running. Close()
// has to be that wait.
TEST(GzCallbackGuard, CloseWaitsForARunningCallback)
{
  GzCallbackGuard guard;
  std::promise<void> entered;
  std::promise<void> release;
  auto release_future = release.get_future();
  std::atomic<bool> callback_finished{false};

  std::thread gz_thread(
    [&]
    {
      guard.Run(
        [&]
        {
          entered.set_value();
          release_future.wait();
          callback_finished = true;
        });
    });
  entered.get_future().wait();

  std::atomic<bool> close_returned{false};
  std::thread closer(
    [&]
    {
      guard.Close();
      close_returned = true;
    });

  // Close() must still be blocked while the callback runs.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_FALSE(close_returned);

  release.set_value();
  closer.join();
  gz_thread.join();
  EXPECT_TRUE(callback_finished);
  EXPECT_TRUE(close_returned);
}
