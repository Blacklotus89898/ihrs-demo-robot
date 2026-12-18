#pragma once

// The MuJoCo model of the world and the rover, as MJCF text. The height field's samples are not
// in the text: the simulator copies terrain_samples() into the model after loading it.

#include "terrain.hpp"

#include <cstdio>
#include <string>

inline constexpr double kWheelRadius = 0.12;  // m
inline constexpr double kTrack = 0.5;         // m between left and right wheels
inline constexpr double kMaxWheelSpeed3d = 10.0; // rad/s: 1.2 m/s
inline constexpr double kWheelBase = 0.4;     // m between front and rear wheels
inline constexpr double kChassisLift = 0.05;  // m from the chassis centre down to the axles

/// Height of the rover's body frame above the ground when it rests on flat ground.
inline constexpr double kRideHeight = kWheelRadius + kChassisLift;

inline std::string rover_mjcf() {
    std::string xml = R"(<mujoco model="rover">
  <option timestep="0.005" integrator="implicitfast"/>
  <visual><global offwidth="1280" offheight="720"/></visual>
  <asset>
    <hfield name="terrain" nrow="161" ncol="161" size="8 8 3 0.5"/>
    <texture name="grid" type="2d" builtin="checker" width="512" height="512"
             rgb1=".55 .5 .4" rgb2=".5 .45 .36"/>
    <material name="ground" texture="grid" texrepeat="16 16" texuniform="true"/>
    <texture name="sky" type="skybox" builtin="gradient" width="256" height="256"
             rgb1=".55 .7 .9" rgb2=".15 .2 .3"/>
  </asset>
  <worldbody>
    <light directional="true" pos="0 0 10" dir="0.3 0.2 -1"/>
    <geom name="ground" type="hfield" hfield="terrain" group="0" material="ground"/>
)";
    char line[512];
    for (const Rock& r : terrain_rocks()) {
        std::snprintf(line, sizeof line,
                      "    <geom type=\"ellipsoid\" size=\"%g %g %g\" pos=\"%g %g %g\" "
                      "group=\"0\" rgba=\".45 .43 .42 1\"/>\n",
                      r.radius, r.radius, r.height, r.x, r.y, terrain_height(r.x, r.y));
        xml += line;
    }
    const double start_z = terrain_height(kTerrainRoute[0][0], kTerrainRoute[0][1]) +
                           kRideHeight + 0.03;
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
    xml += "    </body>\n  </worldbody>\n  <actuator>\n";
    for (const auto& w : wheels) {
        std::snprintf(line, sizeof line,
                      "    <velocity name=\"motor_%s\" joint=\"%s\" kv=\"40\" ctrlrange=\"%g %g\" "
                      "forcerange=\"-25 25\" forcelimited=\"true\"/>\n",
                      w.name, w.name, -kMaxWheelSpeed3d, kMaxWheelSpeed3d);
        xml += line;
    }
    xml += R"(  </actuator>
  <sensor>
    <accelerometer name="accel" site="imu"/>
    <gyro name="gyro" site="imu"/>
  </sensor>
</mujoco>
)";
    return xml;
}
