#pragma once

#include <ihrs/bridge/shm_ring_bridge.hpp>
#include <ihrs/core/context.hpp>
#include <ihrs/core/executor.hpp>
#include <ihrs/core/typed.hpp>

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>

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
/// Must not outlive the executor.
template <typename T>
class Input {
public:
    Input(ihrs::core::Executor& exec, ihrs::core::NodeHandle node, const std::string& topic,
          std::function<void(const T&)> callback)
        : sub_(node.create_subscriber<T>(topic, std::move(callback))) {
        // InHouseROS 0.3 throws if the publisher is not there yet, so keep trying.
        timer_ = exec.add_timer(std::chrono::milliseconds(100), [this, &exec, node, topic] {
            try {
                source_.emplace(node, topic, segment_of(topic));
                exec.cancel_timer(timer_);
                std::cout << "connected to " << topic << std::endl;
            } catch (const std::runtime_error&) {
                // not yet
            }
        });
    }

    Input(const Input&) = delete;
    Input& operator=(const Input&) = delete;

private:
    std::shared_ptr<ihrs::core::Sub<T>> sub_;
    std::optional<ihrs::bridge::ShmRingTopicSource<T>> source_;
    ihrs::core::Executor::TimerId timer_{};
};

inline std::atomic<bool> g_interrupted{false};

/// Runs `node` at `hz` until Ctrl+C or exec.stop().
inline void run(ihrs::core::Executor& exec, ihrs::core::Node& node, double hz) {
    const auto on_signal = [](int) { g_interrupted = true; };
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    // Executor::stop() locks a mutex, so it cannot be called from the handler.
    const auto timer = exec.add_timer(std::chrono::milliseconds(50), [&exec] {
        if (g_interrupted) {
            exec.stop();
        }
    });
    exec.add_node(&node);
    exec.spin(hz);
    exec.cancel_timer(timer);
}
