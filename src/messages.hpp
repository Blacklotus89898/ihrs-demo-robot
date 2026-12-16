#pragma once

// What the programs send each other. Units: metres, radians, seconds.

struct Imu {
    double time{0};
    double accel_x{0};
    double gyro_z{0};
};

struct Odom {
    double time{0};
    double x{0}, y{0}, theta{0};
    double speed{0}, turn_rate{0};
};

struct Twist {
    double speed{0}, turn_rate{0};
};

struct Goal {
    double x{0}, y{0};
    int waypoint{0}; // index in the route
    int lap{0};      // laps completed
};
