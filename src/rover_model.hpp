#pragma once

// The MuJoCo model of the world and the rover, as MJCF text. The height field's samples are not
// in the text: the simulator copies the ground's samples() into the model after loading it.

#include "arm.hpp"
#include "terrain.hpp"

#include <cmath>
#include <random>

#include <cstdio>
#include <string>

inline constexpr double kWheelRadius = 0.12;  // m
inline constexpr double kTrack = 0.5;         // m between left and right wheels
inline constexpr double kMaxWheelSpeed3d = 10.0; // rad/s: 1.2 m/s
inline constexpr double kWheelBase = 0.4;     // m between front and rear wheels
inline constexpr double kChassisLift = 0.05;  // m from the chassis centre down to the axles

/// Height of the rover's body frame above the ground when it rests on flat ground.
inline constexpr double kRideHeight = kWheelRadius + kChassisLift;

// Collisions: the ground, the big rocks, the chassis, the wheels and the bin are contype 1,
// conaffinity 1. Loose rocks add conaffinity 4, which the fingers (contype 4, conaffinity 0)
// touch; so fingers touch loose rocks only, and the arm's links touch nothing.

/// The bin on the rear of the deck, in the rover frame (m).
inline constexpr double kBinMin[3] = {-0.28, -0.12, 0.075};
inline constexpr double kBinMax[3] = {-0.08, 0.12, 0.195};

/// One convex mesh per loose rock: two matching rings of 7 jittered points, so its sides are
/// upright and fingers squeezing it do not push it up or down, and a point on top.
inline constexpr double kRockHalfHeight = 0.3; // of its size across

inline std::string rock_meshes() {
    std::string xml;
    char text[64];
    const std::vector<SampleRock> rocks = sample_rocks();
    for (std::size_t k = 0; k < rocks.size(); ++k) {
        const SampleRock& r = rocks[k];
        std::mt19937 random(r.seed);
        std::uniform_real_distribution<double> jitter(0.75, 1.0);
        xml += "    <mesh name=\"rock" + std::to_string(k) + "\" vertex=\"";
        const double h = kRockHalfHeight * r.size;
        constexpr int kSides = 7;
        for (int i = 0; i < kSides; ++i) {
            const double turn = 2 * std::numbers::pi * i / kSides;
            const double radius = r.size / 2 * (i == 0 ? 1.0 : jitter(random));
            for (const double z : {-h, h}) {
                std::snprintf(text, sizeof text, "%.4f %.4f %.4f ", radius * std::cos(turn),
                              radius * std::sin(turn), z);
                xml += text;
            }
        }
        std::snprintf(text, sizeof text, "0 0 %.4f\"/>\n", 1.4 * h);
        xml += text;
    }
    return xml;
}

/// The loose rocks, dropped 1 cm above the ground.
inline std::string loose_rocks(const Ground& ground) {
    std::string xml;
    char line[400];
    const std::vector<SampleRock> rocks = sample_rocks();
    for (std::size_t k = 0; k < rocks.size(); ++k) {
        const SampleRock& r = rocks[k];
        std::snprintf(line, sizeof line,
                      "    <body name=\"rock%zu\" pos=\"%g %g %g\">\n"
                      "      <freejoint name=\"rock%zu\"/>\n"
                      "      <geom type=\"mesh\" mesh=\"rock%zu\" mass=\"%g\" group=\"0\" "
                      "contype=\"1\" conaffinity=\"5\" rgba=\".6 .52 .45 1\"/>\n"
                      "    </body>\n",
                      k, r.x, r.y, ground.height(r.x, r.y) + kRockHalfHeight * r.size + 0.01, k,
                      k, r.mass);
        xml += line;
    }
    return xml;
}

/// The arm on the front of the deck and the bin on the rear, inside the rover's body.
/// Joints turn so that the angles match arm.hpp: the shoulder, elbow and wrist pitch up about
/// -y; the roll turns about -x, the tool's direction, so that pointing down it turns about +z.
inline std::string arm_and_bin() {
    // MJCF angles are in degrees here (MuJoCo's default); the joints themselves run in radians.
    const auto deg = [](double rad) { return rad * 180 / std::numbers::pi; };
    char text[6000];
    std::snprintf(
        text, sizeof text,
        R"(      <geom type="box" size="0.1 0.12 0.005" pos="-0.18 0 0.08" group="1"
            rgba=".3 .3 .32 1"/>
      <geom type="box" size="0.005 0.12 0.06" pos="-0.08 0 0.135" group="1" rgba=".3 .3 .32 1"/>
      <geom type="box" size="0.005 0.12 0.06" pos="-0.28 0 0.135" group="1" rgba=".3 .3 .32 1"/>
      <geom type="box" size="0.1 0.005 0.06" pos="-0.18 0.12 0.135" group="1" rgba=".3 .3 .32 1"/>
      <geom type="box" size="0.1 0.005 0.06" pos="-0.18 -0.12 0.135" group="1" rgba=".3 .3 .32 1"/>
      <body name="arm_base" pos="%g %g %g">
        <geom type="cylinder" size="0.05 0.03" pos="0 0 0.03" mass="1" group="1" contype="0"
            conaffinity="0" rgba=".25 .25 .28 1"/>
        <body name="waist" gravcomp="1">
          <joint name="waist" type="hinge" axis="0 0 1" range="%g %g" armature="0.1" damping="1"/>
          <geom type="cylinder" size="0.04 0.04" pos="0 0 0.08" mass="0.5" group="1" contype="0"
              conaffinity="0" rgba=".85 .85 .85 1"/>
          <body name="upper_arm" pos="0 0 %g" gravcomp="1">
            <joint name="shoulder" type="hinge" axis="0 -1 0" range="%g %g" armature="0.1"
                damping="1"/>
            <geom type="capsule" fromto="0 0 0 %g 0 0" size="0.025" mass="1" group="1" contype="0"
                conaffinity="0" rgba=".9 .9 .9 1"/>
            <body name="forearm" pos="%g 0 0" gravcomp="1">
              <joint name="elbow" type="hinge" axis="0 -1 0" range="%g %g" armature="0.1"
                  damping="1"/>
              <geom type="capsule" fromto="0 0 0 %g 0 0" size="0.02" mass="0.8" group="1"
                  contype="0" conaffinity="0" rgba=".9 .9 .9 1"/>
              <body name="wrist" pos="%g 0 0" gravcomp="1">
                <joint name="wrist_pitch" type="hinge" axis="0 -1 0" range="%g %g" armature="0.02"
                    damping="0.2"/>
                <geom type="sphere" size="0.025" mass="0.2" group="1" contype="0" conaffinity="0"
                    rgba=".25 .25 .28 1"/>
                <body name="hand" gravcomp="1">
                  <joint name="wrist_roll" type="hinge" axis="-1 0 0" range="%g %g"
                      armature="0.02" damping="0.2"/>
                  <geom type="box" size="0.02 0.095 0.015" pos="0.08 0 0" mass="0.3" group="1"
                      contype="0" conaffinity="0" rgba=".25 .25 .28 1"/>
                  <site name="tip" pos="%g 0 0" size="0.005"/>
                  <body name="finger_l" gravcomp="1">
                    <joint name="finger_l" type="slide" axis="0 1 0" range="0 %g" armature="0.01"
                        damping="2"/>
                    <geom type="box" size="0.05 0.006 0.025" pos="0.13 0.006 0" mass="0.05"
                        group="1" contype="4" conaffinity="0" condim="4" friction="1.5 0.05 0.001"
                        rgba=".95 .6 .1 1"/>
                    <site name="pad_l" type="box" size="0.021 0.004 0.026" pos="0.16 0.002 0"/>
                  </body>
                  <body name="finger_r" gravcomp="1">
                    <joint name="finger_r" type="slide" axis="0 -1 0" range="0 %g" armature="0.01"
                        damping="2"/>
                    <geom type="box" size="0.05 0.006 0.025" pos="0.13 -0.006 0" mass="0.05"
                        group="1" contype="4" conaffinity="0" condim="4" friction="1.5 0.05 0.001"
                        rgba=".95 .6 .1 1"/>
                    <site name="pad_r" type="box" size="0.021 0.004 0.026" pos="0.16 -0.002 0"/>
                  </body>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
)",
        kArmBase[0], kArmBase[1], kArmBase[2], deg(kArmLimits.min.waist),
        deg(kArmLimits.max.waist), kArmGeometry.base_height, deg(kArmLimits.min.shoulder),
        deg(kArmLimits.max.shoulder), kArmGeometry.upper_arm, kArmGeometry.upper_arm,
        deg(kArmLimits.min.elbow), deg(kArmLimits.max.elbow), kArmGeometry.forearm,
        kArmGeometry.forearm, deg(kArmLimits.min.wrist_pitch), deg(kArmLimits.max.wrist_pitch),
        deg(kArmLimits.min.wrist_roll), deg(kArmLimits.max.wrist_roll), kArmGeometry.tool,
        kMaxOpening / 2, kMaxOpening / 2);
    return text;
}

/// After the four wheel motors: waist, shoulder, elbow, wrist pitch, wrist roll, two fingers.
inline std::string arm_actuators() {
    return R"(    <position name="arm_waist" joint="waist" kp="800" dampratio="1"
        forcerange="-60 60"/>
    <position name="arm_shoulder" joint="shoulder" kp="800" dampratio="1" forcerange="-60 60"/>
    <position name="arm_elbow" joint="elbow" kp="800" dampratio="1" forcerange="-60 60"/>
    <position name="arm_wrist_pitch" joint="wrist_pitch" kp="300" dampratio="1"
        forcerange="-20 20"/>
    <position name="arm_wrist_roll" joint="wrist_roll" kp="300" dampratio="1" forcerange="-20 20"/>
    <position name="arm_finger_l" joint="finger_l" kp="1000" dampratio="1" forcerange="-25 25"/>
    <position name="arm_finger_r" joint="finger_r" kp="1000" dampratio="1" forcerange="-25 25"/>
)";
}

inline std::string rover_mjcf(const Ground& ground = default_ground()) {
    std::string xml = R"(<mujoco model="rover">
  <option timestep="0.005" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <visual><global offwidth="1280" offheight="720"/></visual>
  <asset>
    <hfield name="terrain" nrow="161" ncol="161" size="8 8 3 0.5"/>
    <texture name="grid" type="2d" builtin="checker" width="512" height="512"
             rgb1=".55 .5 .4" rgb2=".5 .45 .36"/>
    <material name="ground" texture="grid" texrepeat="16 16" texuniform="true"/>
)";
    xml += rock_meshes();
    xml += R"(
    <texture name="sky" type="skybox" builtin="gradient" width="256" height="256"
             rgb1=".55 .7 .9" rgb2=".15 .2 .3"/>
  </asset>
  <worldbody>
    <light directional="true" pos="0 0 10" dir="0.3 0.2 -1"/>
    <geom name="ground" type="hfield" hfield="terrain" group="0" material="ground"/>
)";
    char line[512];
    for (const Rock& r : ground.rocks) {
        std::snprintf(line, sizeof line,
                      "    <geom type=\"ellipsoid\" size=\"%g %g %g\" pos=\"%g %g %g\" "
                      "group=\"0\" rgba=\".45 .43 .42 1\"/>\n",
                      r.radius, r.radius, r.height, r.x, r.y, ground.height(r.x, r.y));
        xml += line;
    }
    const double start_z =
        ground.height(kTerrainRoute[0][0], kTerrainRoute[0][1]) + kRideHeight + 0.03;
    std::snprintf(line, sizeof line, "    <body name=\"rover\" pos=\"%g %g %g\">\n",
                  kTerrainRoute[0][0], kTerrainRoute[0][1], start_z);
    xml += line;
    xml += R"(      <freejoint/>
      <geom type="box" size="0.3 0.2 0.075" mass="20" group="1" rgba=".85 .55 .2 1"/>
      <geom type="cylinder" size="0.05 0.04" pos="0.1 0 0.12" mass="0.5" group="1"
            rgba=".2 .2 .2 1"/>
      <site name="imu" pos="0 0 0"/>
      <site name="lidar" pos="0.1 0 0.2"/>
)";
    xml += arm_and_bin();
    const struct {
        const char* name;
        double x, y;
    } wheels[] = {{"fl", 0.2, 0.25}, {"fr", 0.2, -0.25}, {"rl", -0.2, 0.25}, {"rr", -0.2, -0.25}};
    for (const auto& w : wheels) {
        std::snprintf(line, sizeof line,
                      "      <body name=\"wheel_%s\" pos=\"%g %g %g\">\n"
                      "        <joint name=\"%s\" type=\"hinge\" axis=\"0 1 0\" "
                      "damping=\"0.05\"/>\n"
                      "        <geom type=\"cylinder\" size=\"%g 0.04\" euler=\"90 0 0\" "
                      "mass=\"1\" group=\"1\" friction=\"1.2 0.02 0.001\" "
                      "rgba=\".15 .15 .15 1\"/>\n"
                      "      </body>\n",
                      w.name, w.x, w.y, -kChassisLift, w.name, kWheelRadius);
        xml += line;
    }
    xml += "    </body>\n";
    xml += loose_rocks(ground); // after the rover: its free joint stays first in qpos and qvel
    xml += "  </worldbody>\n  <actuator>\n";
    for (const auto& w : wheels) {
        std::snprintf(line, sizeof line,
                      "    <velocity name=\"motor_%s\" joint=\"%s\" kv=\"40\" ctrlrange=\"%g %g\" "
                      "forcerange=\"-25 25\" forcelimited=\"true\"/>\n",
                      w.name, w.name, -kMaxWheelSpeed3d, kMaxWheelSpeed3d);
        xml += line;
    }
    xml += arm_actuators();
    xml += R"(  </actuator>
  <sensor>
    <accelerometer name="accel" site="imu"/>
    <gyro name="gyro" site="imu"/>
    <touch name="pad_l" site="pad_l"/>
    <touch name="pad_r" site="pad_r"/>
  </sensor>
</mujoco>
)";
    return xml;
}
