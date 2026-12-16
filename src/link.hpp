#pragma once

#include <ihrs/bridge/shm_ring_bridge.hpp>
#include <ihrs/core/context.hpp>
#include <ihrs/core/executor.hpp>
#include <ihrs/core/typed.hpp>

#include <csignal>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <utility>

/// The shared-memory segment of a topic: "/odom" -> "/robot_odom".
inline std::string segment_of(const std::string& topic) { return "/robot_" + topic.substr(1); }

/// Publishes a topic to the other programs.
template <typename T>
class Output {
public:
    Output(ihrs::core::NodeHandle node, const std::string& topic)
        : pub_(node.create_publisher<T>(topic)), sink_(node, topic, segment_of(topic)) {}

    void publish(const T& value) { pub_->publish(value); }

private:
    std::shared_ptr<ihrs::core::Pub<T>> pub_;
    ihrs::bridge::ShmRingTopicSink<T> sink_;
};

/// Receives a topic from another program, which may start later.
template <typename T>
class Input {
public:
    Input(ihrs::core::NodeHandle node, const std::string& topic,
          std::function<void(const T&)> callback, ihrs::ipc::Start start = ihrs::ipc::Start::Next)
        : sub_(node.create_subscriber<T>(topic, std::move(callback))),
          source_(node, topic, segment_of(topic), start) {}

private:
    std::shared_ptr<ihrs::core::Sub<T>> sub_; // before the source, which may deliver at once
    ihrs::bridge::ShmRingTopicSource<T> source_;
};

inline ihrs::core::Executor* g_executor = nullptr; // for the signal handler

/// Runs `node` at `hz` until Ctrl+C or exec.stop().
inline void run(ihrs::core::Executor& exec, ihrs::core::Node& node, double hz) {
    g_executor = &exec;
    const auto on_signal = [](int) { g_executor->stop(); };
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    exec.add_node(&node);
    exec.spin(hz);
    std::signal(SIGINT, SIG_DFL);
    std::signal(SIGTERM, SIG_DFL);
}
