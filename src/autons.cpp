#include "main.h"
#include "EZ-Template/util.hpp"

// These are out of 127
const int DRIVE_SPEED = 90;
const int TURN_SPEED = 110;
const int SWING_SPEED = 127;

// ===========================================================================
// Constants
// ===========================================================================
void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(7, 0.0, 0.0);            // Fwd/rev, used for odom and non-odom motions
  chassis.pid_heading_constants_set(6.5, 0.0, 0.0);        // Holds the robot straight going forward without odom
  chassis.pid_turn_constants_set(1.54, 0.0, 0.0);          // Turn in place
  chassis.pid_swing_constants_set(1.0, 0.0, 12.0);         // Swing
  chassis.pid_odom_angular_constants_set(0.1, 0.0, 0.0);   // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(1, 0.0, 32.5);  // Angular control for boomerang motions

  // Exit conditions
  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 500_ms);
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  // Slew constants
  chassis.slew_turn_constants_set(3_deg, 70);
  chassis.slew_drive_constants_set(3_in, 70);
  chassis.slew_swing_constants_set(3_in, 80);

  // How much turns are prioritized over driving in odom motions. 1.0 is the max
  chassis.odom_turn_bias_set(0.9);

  chassis.odom_look_ahead_set(7_in);           // How far ahead in the path the robot looks
  chassis.odom_boomerang_distance_set(16_in);  // Max distance from target that the carrot point can be
  chassis.odom_boomerang_dlead_set(0.625);     // How aggressive the end of boomerang motions are

  chassis.pid_angle_behavior_set(ez::shortest);  // Default turning behavior: shortest path

}

// Spins the robot and measures each tracker's distance to center.
void measure_offsets() {
  int iterations = 10;
  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  // Reset all trackers if they exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();

  for (int i = 0; i < iterations; i++) {
    // Reset pid targets and get ready for running an auton
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;  // Alternate the turn target every run

    // Turn to target at half power
    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    // Delta in angle
    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    // Delta in sensor values that exist
    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    // Radius that the robot traveled
    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  // Average all offsets
  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  // Set new offsets to trackers that exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);
}


void LeftSideStrip() {
  ClawRotation.tare_position();
  dr4b_set(0);  

  chassis.pid_drive_set(17_in, 127);
  chassis.pid_wait();

  ClawRotation.move_absolute(740, 127);  
  chassis.pid_turn_set(-88_deg, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(10_in, 127);
  chassis.pid_wait();

  Claw.set(true);
  pros::delay(600);

  chassis.pid_drive_set(-10_in, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(-176_deg, 127);
  chassis.pid_wait();

  dr4b_set(27);
  dr4b_wait(2, 800);

  chassis.pid_drive_set(17_in, 127);
  chassis.pid_wait();

  dr4b_set(15);
  dr4b_wait(2, 900);

  chassis.pid_drive_set(-15_in, 127);
  chassis.pid_wait();

  dr4b_set(-7);
  dr4b_wait(1, 1000);

  ClawRotation.move_absolute(670,127);
  pros::delay(600);

  chassis.pid_turn_set(-40_deg, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(18.5_in, 70);
  chassis.pid_wait();

  Claw.set(false);
  pros::delay(600);

  dr4b_set(27);
  dr4b_wait(2,800);

  ClawRotation.move_absolute(740,127);
  pros::delay(600);

  chassis.pid_turn_set(-147, 127);
  chassis.pid_wait();

  Claw.set(true);
  pros::delay(600);

  Claw.set(false);
  chassis.pid_turn_set(-80,127);
  chassis.pid_wait();

  ClawRotation.move_absolute(650,127);
  dr4b_set(-7);
  dr4b_wait(2,800);

  chassis.pid_drive_set(15, 127);
  chassis.pid_wait();

  Claw.set(true);
  pros::delay(600);

  chassis.pid_turn_set(-134, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(9.5, 60);
  chassis.pid_wait();

  Claw.set(false);
  pros::delay(600);

  dr4b_set(45);
  dr4b_wait(2,1100);

  chassis.pid_turn_set(113,127);
  chassis.pid_wait();

  chassis.pid_drive_set(2,127);
  chassis.pid_wait();
  
  Claw.set(true);
  pros::delay(600);
}

void LeftSideWithoutStrip() {
  ClawRotation.tare_position();
  dr4b_set(0);  

  chassis.pid_drive_set(17_in, 127);
  chassis.pid_wait();

  ClawRotation.move_absolute(740, 127);  
  chassis.pid_turn_set(-88_deg, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(10_in, 127);
  chassis.pid_wait();

  Claw.set(true);
  pros::delay(600);

  chassis.pid_drive_set(-10_in, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(-176_deg, 127);
  chassis.pid_wait();

  dr4b_set(30);
  dr4b_wait(2, 800);

  chassis.pid_drive_set(20_in, 127);
  chassis.pid_wait();

  dr4b_set(15);
  dr4b_wait(2, 900);

  chassis.pid_drive_set(-15_in, 127);
  chassis.pid_wait();
}

void RightSideStrip() {
  ClawRotation.tare_position();
  dr4b_set(0);  

  chassis.pid_drive_set(16_in, 127);
  chassis.pid_wait();

  ClawRotation.move_absolute(740, 127);  
  chassis.pid_turn_set(88_deg, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(10_in, 127);
  chassis.pid_wait();

  Claw.set(true);
  pros::delay(600);

  chassis.pid_drive_set(-10_in, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(176_deg, 127);
  chassis.pid_wait();

  dr4b_set(27);
  dr4b_wait(2, 800);

  chassis.pid_drive_set(13_in, 127);
  chassis.pid_wait();

  dr4b_set(15);
  dr4b_wait(2, 900);

  chassis.pid_drive_set(-15_in, 127);
  chassis.pid_wait();

  dr4b_set(-7);
  dr4b_wait(1, 1000);

  ClawRotation.move_absolute(670,127);
  pros::delay(600);

  chassis.pid_turn_set(40.5_deg, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(18.5_in, 70);
  chassis.pid_wait();

  Claw.set(false);
  pros::delay(600);

  dr4b_set(27);
  dr4b_wait(2,800);

  ClawRotation.move_absolute(740,127);
  pros::delay(600);

  chassis.pid_turn_set(147, 127);
  chassis.pid_wait();

  Claw.set(true);
  pros::delay(600);

  Claw.set(false);
  chassis.pid_turn_set(80,127);
  chassis.pid_wait();

  ClawRotation.move_absolute(650,127);
  dr4b_set(-7);
  dr4b_wait(2,800);

  chassis.pid_drive_set(15, 127);
  chassis.pid_wait();

  Claw.set(true);
  pros::delay(600);

  chassis.pid_turn_set(134, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(9.5, 60);
  chassis.pid_wait();

  Claw.set(false);
  pros::delay(600);

  dr4b_set(45);
  dr4b_wait(2,1100);

  chassis.pid_turn_set(-113,127);
  chassis.pid_wait();

  chassis.pid_drive_set(2,127);
  chassis.pid_wait();
  
  Claw.set(true);
  pros::delay(600);
}

void RightSideWithoutStrip() {
  ClawRotation.tare_position();
  dr4b_set(0);  

  chassis.pid_drive_set(17_in, 127);
  chassis.pid_wait();

  ClawRotation.move_absolute(740, 127);  
  chassis.pid_turn_set(88_deg, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(10_in, 127);
  chassis.pid_wait();

  Claw.set(true);
  pros::delay(600);

  chassis.pid_drive_set(-10_in, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(176_deg, 127);
  chassis.pid_wait();

  dr4b_set(30);
  dr4b_wait(2, 800);

  chassis.pid_drive_set(20_in, 127);
  chassis.pid_wait();

  dr4b_set(15);
  dr4b_wait(2, 900);

  chassis.pid_drive_set(-15_in, 127);
  chassis.pid_wait();
}

void AWPAuton() {}
void TeammateAWP() {}

void PIDTest() {
  chassis.pid_turn_set(90_deg, 60);
  chassis.pid_wait();
}

void Skills() {
  ClawRotation.tare_position();
  dr4b_set(0);  

  chassis.pid_drive_set(16_in, 127);
  chassis.pid_wait();

  ClawRotation.move_absolute(740, 127);  
  chassis.pid_turn_set(88_deg, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(10_in, 127);
  chassis.pid_wait();

  Claw.set(true);
  pros::delay(600);

  chassis.pid_drive_set(-10_in, 127);
  chassis.pid_wait();

  chassis.pid_turn_set(176_deg, 127);
  chassis.pid_wait();

  dr4b_set(35);
  dr4b_wait(2, 800);

  chassis.pid_drive_set(13_in, 127);
  chassis.pid_wait();

  dr4b_set(15);
  dr4b_wait(2, 900);

  chassis.pid_drive_set(-15_in, 127);
  chassis.pid_wait();

  dr4b_set(-7);
  dr4b_wait(1, 1000);

  ClawRotation.move_absolute(670,127);
  pros::delay(600);

  chassis.pid_turn_set(42.5_deg, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(18.5_in, 70);
  chassis.pid_wait();

  Claw.set(false);
  pros::delay(600);

  dr4b_set(27);
  dr4b_wait(2,800);

  ClawRotation.move_absolute(740,127);
  pros::delay(600);

  chassis.pid_turn_set(147, 127);
  chassis.pid_wait();

  Claw.set(true);
  pros::delay(600);

  Claw.set(false);
  chassis.pid_turn_set(80,127);
  chassis.pid_wait();

  ClawRotation.move_absolute(650,127);
  dr4b_set(-7);
  dr4b_wait(2,800);

  chassis.pid_drive_set(15, 127);
  chassis.pid_wait();

  Claw.set(true);
  pros::delay(600);

  chassis.pid_turn_set(135, 127);
  chassis.pid_wait();

  chassis.pid_drive_set(10.5, 60);
  chassis.pid_wait();

  Claw.set(false);
  pros::delay(600);

  dr4b_set(45);
  dr4b_wait(2,1100);

  chassis.pid_turn_set(-109,127);
  chassis.pid_wait();

  chassis.pid_drive_set(2,127);
  chassis.pid_wait();
  
  Claw.set(true);
  pros::delay(600);

  //Skills unique code

  chassis.pid_drive_set(-2,127);
  chassis.pid_wait();

  dr4b_set(0);
  dr4b_wait(2,900);

  chassis.pid_turn_set(-30,127);
  chassis.pid_wait();

  chassis.pid_drive_set(25,127);
  chassis.pid_wait();


}


void CAIMANAlphaTest() {
  const double start_x = 24.0, start_y = 24.0;
  const double radius = 6.0;  // inches

  chassis.odom_xyt_set(24_in, 24_in, 0_deg);

  for (int tick = 1; tick <= 10; tick++) {
    pros::delay(900);

    double dx = chassis.odom_x_get() - start_x;
    double dy = chassis.odom_y_get() - start_y;
    bool closeEnough = sqrt(dx * dx + dy * dy) <= radius;  

    if (tick == 8 && closeEnough) {
      chassis.pid_odom_set({{10_in, 10_in, 90_deg}, fwd, DRIVE_SPEED});
      chassis.pid_wait();
    }
  }
}


void CAIMANBetaTest() {
  const double start_x = 24.0, start_y = 24.0;
  const double radius = 6.0;  // inches

  chassis.odom_xyt_set(24_in, 24_in, 0_deg);

  for (int tick = 1; tick <= 10; tick++) {
    pros::delay(900);

    double dx = chassis.odom_x_get() - start_x;
    double dy = chassis.odom_y_get() - start_y;
    bool closeEnough = sqrt(dx * dx + dy * dy) <= radius; 

    if (tick == 8 && closeEnough) {
      chassis.pid_odom_set({{10_in, 10_in, 90_deg}, fwd, DRIVE_SPEED});
      chassis.pid_wait();
    }
  }
}


struct KeyPoint {
    double x;
    double y;
    double baseRisk;
    double strategicValue;
};


const KeyPoint keyPoints[] = {
    {12.0,  0.0, 15, 50},
    {0.0,  12.0, 10, 70},
    {12.0, 12.0, 20, 90}
};

const int keyPointCount = sizeof(keyPoints) / sizeof(keyPoints[0]);

//Globals
uint32_t matchStartTime = 0;

int CAIMANBestPoint = -1;
double CAIMANBestScore = -1000;
double CAIMANRiskTolerance = 15;
int previousBestPoint = -1;
double previousRiskTolerance = 15;
bool previousHighRisk = false;


void CAIMANRiskFunction() {
    double robotx = chassis.odom_x_get();
    double roboty = chassis.odom_y_get();

    double elapsedTime =
        (pros::millis() - matchStartTime) / 1000.0;

  //Time Risk evaluation
    double progress = elapsedTime / 20.0;

    if (progress > 1.0) progress = 1.0;
    if (progress < 0.0) progress = 0.0;

    CAIMANRiskTolerance = 15 + (progress * 35);

    CAIMANBestPoint = -1;
    CAIMANBestScore = -1000;

  //Key point distance evaluation
    for (int i = 0; i < keyPointCount; i++) {

        double distance = sqrt(
            pow(keyPoints[i].x - robotx, 2) +
            pow(keyPoints[i].y - roboty, 2)
        );

  //Dynamic risk evaluation
        double distanceRisk = distance * 2;

        double overallRisk =
            keyPoints[i].baseRisk + distanceRisk;

  //Check if in tolerance
        if (overallRisk > CAIMANRiskTolerance) {
            continue;
        }


  //Key point eligibility
        double score =
            keyPoints[i].strategicValue - overallRisk;


  //Selects key point
        if (score > CAIMANBestScore) {
            CAIMANBestScore = score;
            CAIMANBestPoint = i;
        }
    }

  //Point chosen, quick values for auton
    if (CAIMANBestPoint != -1) {
        double targetX = keyPoints[CAIMANBestPoint].x;
        double targetY = keyPoints[CAIMANBestPoint].y;
    }

  //CAIMAN Haptics

  //New key point chosen
  if (CAIMANBestPoint != previousBestPoint) {

      if (CAIMANBestPoint != -1) {
          master.rumble(".");
      }
      previousBestPoint = CAIMANBestPoint;
  }
}


void CAIMANMatchTask() {
    while (true) {
        CAIMANRiskFunction();
        CAIMANBetaMatches();
        pros::delay(50);
    }
}

void CAIMANSkillsTask() {
    while (true) {
        CAIMANRiskFunction();
        pros::delay(50);
    }
}


void CAIMANBetaMatches() {
  bool boundarytrigger = false;
  const double linesum = 60.375;
  const double marginval = 12.0;
  const double stopsum = linesum - std::sqrt(2.0) * marginval;

  double currentx = chassis.odom_x_get();
  double currenty = chassis.odom_y_get();

  if (boundarytrigger || currentx + currenty >= stopsum) {
    chassis.pid_drive_set(0,127);
  }


}
