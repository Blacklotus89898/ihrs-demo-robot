#pragma once

// The arm on the 3D rover: its size, its limits, the poses it uses, and the IK in the rover's
// frame (x forward, y left, z up, origin at the chassis centre).

#include "messages.hpp"

#include <ihrs/algo/kinematics/reach_arm.hpp>

#include <algorithm>
#include <array>
#include <numbers>
#include <optional>

using ihrs::algo::kinematics::ReachArmJoints;

/// The arm's base: on the deck, 0.25 m ahead of the centre.
inline constexpr double kArmBase[3] = {0.25, 0.0, 0.075};
/// The shoulder is 0.10 m above the base; upper arm, forearm, wrist to fingertips.
inline const ihrs::algo::kinematics::ReachArmGeometry kArmGeometry{0.10, 0.35, 0.30, 0.18};
inline const ihrs::algo::kinematics::ReachArmLimits kArmLimits{
    {-std::numbers::pi, -0.5, -2.8, -2.5, -std::numbers::pi},
    {std::numbers::pi, 2.2, 0.0, 2.5, std::numbers::pi}};
inline constexpr double kMaxOpening = 0.15; // m between the fingers
inline constexpr const char* kArmJointNames[5] = {"waist", "shoulder", "elbow", "wrist",
                                                  "roll"};

inline ReachArmJoints to_joints(const double (&j)[5]) { return {j[0], j[1], j[2], j[3], j[4]}; }

/// The joints that put the tool tip at (x, y, z) in the rover frame, pitched `pitch` below
/// horizontal and rolled `roll`, with the fingers `opening` apart; nullopt if out of reach.
inline std::optional<ArmCommand> arm_reach(double x, double y, double z, double pitch,
                                           double roll, double opening) {
    const ihrs::algo::Vector3 target(x - kArmBase[0], y - kArmBase[1], z - kArmBase[2]);
    const auto q = ihrs::algo::kinematics::solveReach(kArmGeometry, kArmLimits, target, pitch,
                                                      roll);
    if (!q) {
        return std::nullopt;
    }
    return ArmCommand{{q->waist, q->shoulder, q->elbow, q->wrist_pitch, q->wrist_roll},
                      std::clamp(opening, 0.0, kMaxOpening)};
}

/// Where the tool tip is, in the rover frame.
inline std::array<double, 3> arm_tip(const double (&joint)[5]) {
    const auto tip = ihrs::algo::kinematics::reachArmPoints(kArmGeometry, to_joints(joint)).tip;
    return {tip.x() + kArmBase[0], tip.y() + kArmBase[1], tip.z() + kArmBase[2]};
}

/// Folded up over the front of the deck, pointing down.
inline ArmCommand arm_stow() { return *arm_reach(0.40, 0, 0.35, std::numbers::pi / 2, 0, 0.10); }

/// Over the bin on the rear of the deck, pointing down. Its roll matches the waist's half
/// turn, so the wrist does not spin a held rock on the way.
inline ArmCommand arm_over_bin() {
    return *arm_reach(-0.18, 0, 0.30, std::numbers::pi / 2, std::numbers::pi, 0.10);
}

/// Keeps a command within the arm's limits.
inline ArmCommand clamp_arm(ArmCommand c) {
    const ReachArmJoints& lo = kArmLimits.min;
    const ReachArmJoints& hi = kArmLimits.max;
    const double l[5] = {lo.waist, lo.shoulder, lo.elbow, lo.wrist_pitch, lo.wrist_roll};
    const double h[5] = {hi.waist, hi.shoulder, hi.elbow, hi.wrist_pitch, hi.wrist_roll};
    for (int k = 0; k < 5; ++k) {
        c.joint[k] = std::clamp(c.joint[k], l[k], h[k]);
    }
    c.opening = std::clamp(c.opening, 0.0, kMaxOpening);
    return c;
}

/// Moving the arm one joint at a time from the keyboard. It starts from where the arm is,
/// so it needs one ArmState first.
struct ArmJog {
    static constexpr double kJointStep = 0.05;  // rad per press
    static constexpr double kOpeningStep = 0.01; // m per press

    ArmCommand command;
    int selected = 0; // index into kArmJointNames
    bool seeded = false;

    void seed(const ArmState& s) {
        for (int k = 0; k < 5; ++k) {
            command.joint[k] = s.joint[k];
        }
        command.opening = s.opening;
        command = clamp_arm(command);
        seeded = true;
    }

    /// w/s: move the selected joint; a/d: select another; [ ]: close, open; h: stow.
    /// False for other keys, and for every key before seed().
    bool press(char key) {
        if (!seeded) {
            return false;
        }
        switch (key) {
        case 'w': command.joint[selected] += kJointStep; break;
        case 's': command.joint[selected] -= kJointStep; break;
        case 'a': selected = (selected + 4) % 5; break;
        case 'd': selected = (selected + 1) % 5; break;
        case '[': command.opening -= kOpeningStep; break;
        case ']': command.opening += kOpeningStep; break;
        case 'h': command = arm_stow(); break;
        default: return false;
        }
        command = clamp_arm(command);
        return true;
    }
};
