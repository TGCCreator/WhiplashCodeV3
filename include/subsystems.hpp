#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"

extern ez::Drive chassis;

inline pros::Motor ClawRotation(21);
inline ez::Piston Claw('A');

inline pros::MotorGroup dr4b({-1, 17});
inline pros::Rotation dr4bRotation(5);


inline ez::PID dr4bPID{4, 0, 0, 5, "dr4b"};

void dr4b_set(double target);  // set lift target (degrees) and enable the PID
void dr4b_wait(double tolerance = 3, int timeout_ms = 2000);  // block until at target or timeout
double dr4b_pos();  // lift position in degrees (last good value if the sensor read fails)