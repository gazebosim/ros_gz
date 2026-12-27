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

// std::mutex is not fair: with callbacks queued back to back, the Gazebo thread
// can take the lock again before a waiting Close() gets it. Close() has to
// publish the closed state before it waits for the lock, so the next callback
// is skipped and the lock frees up.
TEST(GzCallbackGuard, CloseReturnsWhileCallbacksKeepArriving)
{
  // The starvation is rare (about 1 in 60 closes on one machine), so close many guards.
  for (int round = 0; round < 100; ++round) {
    GzCallbackGuard guard;
    std::atomic<bool> stop{false};
    std::atomic<int> ran{0};

    auto hammer = [&]
      {
        while (!stop) {
          guard.Run(
            [&]
            {
              ++ran;
              const auto end = std::chrono::steady_clock::now() + std::chrono::microseconds(200);
              while (std::chrono::steady_clock::now() < end) {}
            });
        }
      };
    std::thread first(hammer);
    std::thread second(hammer);
    while (ran < 100) {std::this_thread::yield();}

    auto closed = std::async(std::launch::async, [&guard] {guard.Close();});
    const bool returned = closed.wait_for(std::chrono::seconds(3)) == std::future_status::ready;

    stop = true;  // lets the hammering threads, and a stuck Close(), finish
    first.join();
    second.join();
    closed.wait();
    ASSERT_TRUE(returned) << "Close() did not return within 3 s of callbacks, round " << round;
  }
}
