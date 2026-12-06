#include "main.h"

#include <algorithm>
#include <cmath>


// ===========================================================================
// Globals
// ===========================================================================

ez::Drive chassis(
    {-10, -11},  // Left
    {9, 12},     // Right

    6,     // IMU
    2.75,  // Wheel Diameter
    450);  // Wheel RPM = cartridge * (motor gear / wheel gear)

// Making the port negative will reverse the sensor
// Port, Wheel Diameter, Distance to Center
ez::tracking_wheel horiz_tracker(8, 2, 2.375);  // Perpendicular
ez::tracking_wheel vert_tracker(7, 2, 3.625);   // Parallel


const bool dr4b_sensor_test = false;  // true = PID task never drives the motors

volatile bool dr4bPIDEnabled = false;  // shared between opcontrol and the PID task
bool dr4bManualHeld = false;


volatile bool dr4bSensorOK = true;
double dr4bLastPos = 0;

bool clawManualHeld = false;


// ---- dr4b tuning constants -------------------------------------------------
namespace {
constexpr double BOTTOM_TARGET_MAX = 2;       // target at/below this counts as "park at bottom"
constexpr double BOTTOM_POS_MAX = 4;          // and position at/below this counts as parked
constexpr double SENSOR_MAX_CENTIDEG = 100000;  // 1000 deg, far past the lift's range

constexpr double CLAW_ROTATION_PRESET = 630;  // UP button target
constexpr double dr4bMaxHeight = 65;


}

// Rotation sensor error reperations
double dr4b_pos() {
  int32_t raw = dr4bRotation.get_position();
  if (raw == PROS_ERR || std::abs(raw) > SENSOR_MAX_CENTIDEG) {
    dr4bSensorOK = false;
    return dr4bLastPos;
  }
  dr4bSensorOK = true;
  dr4bLastPos = raw / 100.0;
  return dr4bLastPos;
}

// Set a new lift target (degrees) and turn the PID on
void dr4b_set(double target) {
  target = std::clamp(target, 0.0, dr4bMaxHeight);

  if (!dr4bPIDEnabled) {
    double p = dr4b_pos();
    dr4bPID.target_set(p);
    dr4bPID.compute(p);
  }

  dr4bPID.target_set(target);
  dr4bPIDEnabled = true;
}


// Turn the PID off (optionally driving the motor directly) without racing the PID task
static void dr4b_pid_off_and_move(int speed) {
  dr4bPIDEnabled = false;
  dr4b.move(speed);
}


static void dr4b_pid_off_and_brake() {
  dr4bPIDEnabled = false;
  dr4b.brake();
}


// Block until the lift is within `tolerance` degrees of target, or the timeout hits
void dr4b_wait(double tolerance, int timeout_ms) {
  int waited = 0;
  while (fabs(dr4bPID.target_get() - dr4b_pos()) > tolerance && waited < timeout_ms) {
    pros::delay(ez::util::DELAY_TIME);
    waited += ez::util::DELAY_TIME;
  }
}



static void dr4b_run_pid() {
  double pos = dr4b_pos();

  if (!dr4bSensorOK) {
    // Lost the sensor: don't guess, just hold
    dr4b.brake();
    dr4bPIDEnabled = false;
    return;
  }

  if (dr4bPID.target_get() <= BOTTOM_TARGET_MAX && pos <= BOTTOM_POS_MAX) {
    // Parked at the bottom: stop pushing into the hard stop
    dr4b.brake();
    return;
  }

  double out = std::clamp(dr4bPID.compute(pos), -127.0, 127.0);
  dr4b.move(-out);  // negative = up
}


// Background PID
void dr4bPIDTask() {
  while (true) {
    if (dr4bPIDEnabled && !dr4b_sensor_test) {
      dr4b_run_pid(); 
    }
    pros::delay(ez::util::DELAY_TIME);
  }
}


// Simplifies printing tracker values to the brain screen
void screen_print_tracker(ez::tracking_wheel *tracker, std::string name, int line) {
  std::string tracker_value = "", tracker_width = "";
  if (tracker != nullptr) {
    tracker_value = name + " tracker: " + util::to_string_with_precision(tracker->get());
    tracker_width = "  width: " + util::to_string_with_precision(tracker->distance_to_center_get());
  }
  ez::screen_print(tracker_value + tracker_width, line);
}


void ez_screen_task() {
  while (true) {
    if (!pros::competition::is_connected()) {
      // Blank page for odom debugging
      if (chassis.odom_enabled() && !chassis.pid_tuner_enabled() && ez::as::page_blank_is_on(0)) {
        ez::screen_print("x: " + util::to_string_with_precision(chassis.odom_x_get()) +
                             "\ny: " + util::to_string_with_precision(chassis.odom_y_get()) +
                             "\na: " + util::to_string_with_precision(chassis.odom_theta_get()),
                         1);  // Don't override the top Page line

        screen_print_tracker(chassis.odom_tracker_left, "l", 4);
        screen_print_tracker(chassis.odom_tracker_right, "r", 5);
        screen_print_tracker(chassis.odom_tracker_back, "b", 6);
        screen_print_tracker(chassis.odom_tracker_front, "f", 7);
      }
    } else if (ez::as::page_blank_amount() > 0) {
      // Remove all blank pages when connected to a comp switch
      ez::as::page_blank_remove_all();
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}


void initialize() {
  ez::ez_template_print();
  pros::delay(500);  // Let legacy ports configure

  // Odom trackers
  chassis.odom_tracker_back_set(&horiz_tracker);
  chassis.odom_tracker_left_set(&vert_tracker);

  // Chassis controls
  chassis.opcontrol_curve_buttons_toggle(false);
  chassis.opcontrol_drive_activebrake_set(0.0);   // Active brake kP. ~2 recommended; 0 disables.
  chassis.opcontrol_curve_default_set(0.0, 0.0);  // Comment out if you have an SD card

  // Drive constants from autons.cpp
  default_constants();

  // ---- dr4b + claw setup ----
  dr4b.set_brake_mode_all(MOTOR_BRAKE_HOLD);
  ClawRotation.set_brake_mode(MOTOR_BRAKE_HOLD);

  dr4bRotation.reset_position();

  pros::Task dr4bTask(dr4bPIDTask);
  pros::Task ezScreenTask(ez_screen_task);

  // Autonomous selector
  ez::as::auton_selector.autons_add({
      //{"LeftStrip", LeftSideStrip},
      //{"LeftNoStrip", LeftSideWithoutStrip},
      //{"RightStrip", RightSideStrip},
      //{"RightNoStrip", RightSideWithoutStrip},
      {"Skills", Skills},
      //{"SoloAWP", SoloAWP},
      //{"AWP Teammate", TeammateAWP},
      //{"PIDTest", PIDTest},
  });

  chassis.initialize();
  ez::as::initialize();
  master.rumble(chassis.drive_imu_calibrated() ? "." : "---");

  // Start background tasks only after everything above exists
  dr4bTask = new pros::Task(dr4bPIDTask);
  ezScreenTask = new pros::Task(ez_screen_task);
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
  chassis.pid_targets_reset();
  chassis.drive_imu_reset();
  chassis.drive_sensor_reset();
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);  // Helps autonomous consistency

  ez::as::auton_selector.selected_auton_call();
}


// Off-field only: X+A runs the selected auton, and the PID tuner iterates
void ez_template_extras() {
  if (!pros::competition::is_connected()) {
    if (master.get_digital(DIGITAL_X) && master.get_digital(DIGITAL_A)) {
      pros::motor_brake_mode_e_t preference = chassis.drive_brake_get();
      autonomous();
      chassis.drive_brake_set(preference);
    }
    chassis.pid_tuner_iterate();
  } else if (chassis.pid_tuner_enabled()) {
    chassis.pid_tuner_disable();
  }
}

// Re-zeroes the lift if press B
static void handle_lift_rezero() {
  if (!master.get_digital_new_press(DIGITAL_B)) return;

  dr4bRotation.reset_position();
  dr4bLastPos = 0;
  dr4bManualHeld = false;
  dr4b_set(0);
}



static void Liftcode() {

  if (master.get_digital(DIGITAL_R1) || master.get_digital(DIGITAL_R2)) {
    double pos = dr4b_pos();

    int speed = master.get_digital(DIGITAL_L1) ? -127 : 127;

    // Prevent upward movement above maximum
    if (pos >= dr4bMaxHeight && speed < 0) {
        speed = 0;
    }

    // Prevent downward movement below zero
    if (pos <= 0 && speed > 0) {
        speed = 0;
    }

    dr4b_pid_off_and_move(speed);
    dr4bManualHeld = true;
    return;
  }

  if (dr4bManualHeld) {
    dr4bManualHeld = false;
    dr4b_pid_off_and_brake();
  }

  if (master.get_digital(DIGITAL_LEFT)) {
    dr4b_set(0);
    dr4b_wait(2,600);
  }

  if (master.get_digital(DIGITAL_RIGHT)) {
    dr4b_set(27);
    dr4b_wait(2,600);
  }

  if (master.get_digital(DIGITAL_LEFT) && master.get_digital_new_press(DIGITAL_B)) {
    dr4b.tare_position();
    master.rumble(".");
  }

}

// Y toggles the claw; R1/R2 rotate it; UP jumps to the preset
static void Clawcode() {
  Claw.button_toggle(master.get_digital(DIGITAL_Y));

  // Read once so a press made while R1/R2 is held isn't missed
  bool upPressed = master.get_digital_new_press(DIGITAL_UP);
  bool ClawTare = master.get_digital_new_press(DIGITAL_B) && master.get_digital_new_press(DIGITAL_DOWN);

  if (master.get_digital(DIGITAL_L1)) {
    ClawRotation.move(127);
    clawManualHeld = true;
  } else if (master.get_digital(DIGITAL_L2)) {
    ClawRotation.move(-127);
    clawManualHeld = true;
  } else if (upPressed) {
    ClawRotation.move_absolute(CLAW_ROTATION_PRESET, 127);
    clawManualHeld = false;
  } else if (ClawTare) {
    ClawRotation.tare_position();
    master.rumble("..");
    ClawTare = false;
  } else if (clawManualHeld) {
    // Stop only right when R1/R2 is released, so move_absolute isn't cancelled
    ClawRotation.move(0);
    clawManualHeld = false;
  }
}



void opcontrol() {

  while (true) {
    ez_template_extras();
    chassis.opcontrol_arcade_standard(ez::SPLIT);  // Other options: opcontrol_tank(), SINGLE (halo), arcade_flipped()

    handle_lift_rezero();
    Liftcode();
    Clawcode();
    

    pros::delay(ez::util::DELAY_TIME);  // Used for timer calculations! Keep this ez::util::DELAY_TIME
  }
}