// Copyright 2026 PAL Robotics S.L.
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

#ifndef POLICY_FRAMEWORK__CORE__LATEST_MESSAGE_HPP_
#define POLICY_FRAMEWORK__CORE__LATEST_MESSAGE_HPP_

#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace policy_framework
{

struct PluginContext;

/**
 * @brief The `<ctx.name>.topic` parameter (declared and validated once), or @p default_topic
 *        when it is empty. Shared by the topic input sources and topic observation terms.
 */
std::string topic_parameter(const PluginContext & ctx, const std::string & default_topic);

/**
 * @brief Subscription that hands the latest message over to the control cycle, real-time safe.
 *
 * Shared by the topic input sources and the topic observation terms. Not copyable or movable:
 * the subscription callback refers to this object.
 */
/// @brief What TopicCache needs of a LatestMessage of any message type.
class LatchedTopic
{
public:
  virtual ~LatchedTopic() = default;
  /// See LatestMessage::latch().
  virtual void latch() = 0;
};

template <typename MsgT>
class LatestMessage : public LatchedTopic
{
public:
  struct Received
  {
    std::shared_ptr<const MsgT> msg;  ///< Null until the first message arrives.
    double receive_time = 0.0;        ///< Seconds, node clock.
  };

  LatestMessage() = default;
  LatestMessage(const LatestMessage &) = delete;
  LatestMessage & operator=(const LatestMessage &) = delete;

  /// Subscribe to @p topic on @p node (replacing any previous subscription).
  void subscribe(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & topic)
  {
    clock_ = node->get_clock();
    sub_ = node->template create_subscription<MsgT>(
      topic, rclcpp::SystemDefaultsQoS(), [this](const std::shared_ptr<const MsgT> msg)
      { buffer_.set(Received{msg, clock_->now().seconds()}); });
  }

  /// @return The latest message and when it arrived. Real-time safe: never blocks, returns the
  ///         previous one while the subscription is writing.
  Received get()
  {
    if (auto received = buffer_.try_get())
    {
      last_ = std::move(*received);
    }
    return last_;
  }

  /// @return Current time of the node clock (the receive_time clock), seconds.
  double now() const { return clock_->now().seconds(); }

  /// Take the latest message as the one latched() returns. Real-time safe; call from the
  /// thread that reads latched().
  void latch() override { latched_ = get(); }

  /// @return The message taken by the last latch() (null before any). Real-time safe.
  const Received & latched() const { return latched_; }

private:
  rclcpp::Clock::SharedPtr clock_;
  typename rclcpp::Subscription<MsgT>::SharedPtr sub_;
  realtime_tools::RealtimeThreadSafeBox<Received> buffer_;
  Received last_;  ///< What get() returned last.
  Received latched_;
};

/**
 * @brief One LatestMessage per topic, shared by every reader of the topic (the topic
 *        observation terms of all the policies of a host), latched once per cycle.
 *
 * Two terms on one topic (e.g. the joint positions and the joint velocities of one reference
 * message) then read the same message in a cycle: with a subscription each, a message arriving
 * between their two reads would mix two messages in one observation. The host calls latch()
 * before every policy step, from the thread that steps.
 */
class TopicCache
{
public:
  /**
   * @brief The shared LatestMessage of @p topic, subscribed on @p node on first use.
   * @param topic Resolved against @p node, so `~/x` and its full name are the same topic.
   * @throws std::runtime_error when @p topic is already read with another message type.
   */
  template <typename MsgT>
  std::shared_ptr<LatestMessage<MsgT>> subscribe(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & topic)
  {
    const auto name = node->get_node_topics_interface()->resolve_topic_name(topic);
    auto & entry = entries_[name];
    if (!entry)
    {
      auto latest = std::make_shared<LatestMessage<MsgT>>();
      latest->subscribe(node, name);
      entry = latest;
      return latest;
    }
    // Null when the topic was first read with another message type.
    auto latest = std::dynamic_pointer_cast<LatestMessage<MsgT>>(entry);
    if (!latest)
    {
      throw std::runtime_error(
        "topic " + name + " is already read with another message type than " +
        rosidl_generator_traits::name<MsgT>());
    }
    return latest;
  }

  /// Latch every topic (LatestMessage::latch()). Real-time safe.
  void latch()
  {
    for (auto & [name, topic] : entries_)
    {
      topic->latch();
    }
  }

private:
  std::map<std::string, std::shared_ptr<LatchedTopic>> entries_;
};

}  // namespace policy_framework

#endif  // POLICY_FRAMEWORK__CORE__LATEST_MESSAGE_HPP_
