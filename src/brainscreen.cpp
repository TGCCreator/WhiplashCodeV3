// 42747W Whiplash dashboard for the physical VEX V5 Brain.
#include "brainscreen.hpp"
#include "main.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

// Use the native text calls from the same V5 SDK that backs pros::screen.
// This avoids the temporary heap string in PROS 4.1.1's formatted screen print.
extern "C" {
void vexDisplaySmallStringAt(std::int32_t x, std::int32_t y, const char* format, ...);
void vexDisplayStringAt(std::int32_t x, std::int32_t y, const char* format, ...);
void vexDisplayBigStringAt(std::int32_t x, std::int32_t y, const char* format, ...);
}

namespace brain_ui {
namespace {

constexpr std::uint32_t bg = 0x0b0b0d, header = 0x131316, panel = 0x1b1b20, track = 0x29292f;
constexpr std::uint32_t red = 0xe10600, white = 0xf2f2f5, gray = 0x9c9ca6;
constexpr std::uint32_t green = 0x2ecc71, amber = 0xffb020;
constexpr auto small = pros::E_TEXT_SMALL, medium = pros::E_TEXT_MEDIUM, large = pros::E_TEXT_LARGE;
constexpr const char* titles[] = {"AUTON", "DIAGNOSTICS", "SENSORS", "PID / ODOM", "POSITION"};
constexpr int page_count = sizeof(titles) / sizeof(titles[0]);
enum Page { auton_page, diagnostics_page, sensors_page, tuning_page, position_page };
std::atomic<int> page{0};
std::atomic<int> selected_auton{0};

struct Rect {
  int x, y, width, height;

  bool contains(int px, int py) const {
    return px >= x && px < x + width && py >= y && py < y + height;
  }
};

constexpr Rect prev_nav{8, 201, 120, 37}, next_nav{352, 201, 120, 37};
constexpr Rect prev_auton{6, 50, 60, 130}, next_auton{414, 50, 60, 130};

constexpr int max_motors = 12;
constexpr double motor_temp_limit = 55.0;
constexpr auto telemetry_refresh_ms = 225u;
constexpr double radians_per_degree = 0.017453292519943295;

struct Motor { const char* name; int port; };
Motor motors[max_motors];
int motor_count = 0;

struct MotorReading {
  std::optional<double> temperature;
  std::optional<int> rpm;
  bool operator==(const MotorReading&) const = default;
};
struct TrackerReading {
  double angle;
  double inches;
  std::optional<double> degrees_per_second;
  bool operator==(const TrackerReading&) const = default;
};
struct Pose {
  double x, y, heading;
  bool operator==(const Pose&) const = default;
};
struct Telemetry {
  int charge = -1;
  int voltage_mv = -1;
  std::array<MotorReading, max_motors> motors;
  std::optional<TrackerReading> vertical, horizontal;
  std::optional<Pose> pose;
  std::optional<double> imu;
};
Telemetry latest, displayed;
pros::Mutex telemetry_lock;
std::uint32_t sampled_at = 0;

void add_motor(const char* name, int port) {
  if (motor_count < max_motors) motors[motor_count++] = {name, port};
}

bool auton_locked() {
  return pros::competition::is_connected() && !pros::competition::is_disabled();
}

int auton_count() { return static_cast<int>(ez::as::auton_selector.Autons.size()); }

void fill(Rect r, std::uint32_t color) {
  if (r.width <= 0 || r.height <= 0) return;
  pros::screen::set_pen(color);
  pros::screen::fill_rect(r.x, r.y, r.x + r.width - 1, r.y + r.height - 1);
}

void line(int x0, int y0, int x1, int y1, std::uint32_t color) {
  pros::screen::set_pen(color);
  pros::screen::draw_line(x0, y0, x1, y1);
}

void dot(int x, int y, int radius, std::uint32_t color) {
  pros::screen::set_pen(color);
  pros::screen::fill_circle(x, y, radius);
}

void print(int x, int y, const char* text, std::uint32_t color = white,
           pros::text_format_e_t font = small) {
  pros::screen::set_pen(color);
  switch (font) {
    case small: vexDisplaySmallStringAt(x, y, "%s", text); break;
    case medium: vexDisplayStringAt(x, y, "%s", text); break;
    case large: vexDisplayBigStringAt(x, y, "%s", text); break;
    default: break;
  }
}

void bar(Rect rect, double fraction, std::uint32_t color) {
  fill(rect, track);
  rect.width = static_cast<int>(std::clamp(fraction, 0.0, 1.0) * rect.width);
  fill(rect, color);
}

void button(Rect r, const char* label, int label_x) {
  fill(r, red);
  fill({r.x + 1, r.y + 1, r.width - 2, r.height - 2}, track);
  print(label_x, r.y + (r.height - 16) / 2, label, white, medium);
}

void draw_chrome(int index) {
  fill({0, 0, 480, 240}, bg);
  fill({0, 0, 480, 31}, header);
  fill({0, 0, 104, 31}, red);
  fill({0, 31, 480, 2}, 0x6e0a06);
  print(17, 6, "42747W", white, medium);
  print(116, 6, "WHIPLASH", white, medium);

  button(prev_nav, "< PREV", 31);
  button(next_nav, "NEXT >", 379);
  constexpr int title_x[] = {218, 191, 209, 196, 203};
  print(title_x[index], 202, titles[index], white, medium);
  for (int i = 0; i < page_count; ++i) dot(208 + 16 * i, 230, 3, i == index ? red : track);
}

void draw_charge(int battery) {
  fill({355, 0, 125, 31}, header);
  char charge[12] = "--%";
  if (battery >= 0) std::snprintf(charge, sizeof(charge), "%d%%", battery);
  print(365, 7, charge);
  const auto color = battery < 20 ? red : battery < 40 ? amber : green;
  bar({420, 10, 52, 10}, std::max(battery, 0) / 100.0, color);
}

void draw_auton() {
  const int count = auton_count();
  const int chosen = selected_auton.load();
  button(prev_auton, "<", 31);
  button(next_auton, ">", 439);
  fill({74, 70, 332, 77}, panel);
  fill({74, 70, 5, 77}, red);
  if (count == 0) {
    print(92, 93, "NO AUTONS", white, large);
    return;
  }

  const std::string& entry = ez::as::auton_selector.Autons[chosen].Name;
  const auto newline = entry.find('\n');
  std::string name = entry.substr(0, newline);
  const auto name_font = name.size() <= 18 ? large : medium;
  if (name.size() > 32) name = name.substr(0, 29) + "...";
  char status[30];
  std::snprintf(status, sizeof(status), "%s  %d / %d", auton_locked() ? "LOCKED" : "SELECTED", chosen + 1, count);
  print(92, 77, status, red);
  print(92, 94, name.c_str(), white, name_font);
  if (newline != std::string::npos) print(92, 128, entry.substr(newline + 1, 45).c_str(), gray);
}

void draw_diagnostics(int battery) {
  print(8, 42, "BATTERY", gray);
  const auto battery_color = battery < 20 ? red : battery < 40 ? amber : green;
  bar({72, 44, 170, 10}, std::max(battery, 0) / 100.0, battery_color);
  char value[32];
  const int battery_mv = displayed.voltage_mv;
  if (battery >= 0 && battery_mv >= 0 && battery_mv != PROS_ERR) {
    std::snprintf(value, sizeof(value), "%d%%  %.1fV", battery, battery_mv / 1000.0);
  } else {
    std::snprintf(value, sizeof(value), "--%%  --V");
  }
  print(252, 42, value);
  print(391, 42, "LIMIT 55C", red);

  const int rows = std::max(1, (motor_count + 1) / 2);
  const int height = std::min(28, 124 / rows);
  for (int i = 0; i < motor_count; ++i) {
    const int x = 8 + 236 * (i / rows), y = 66 + height * (i % rows);
    fill({x, y, 228, height - 3}, panel);
    const auto& reading = displayed.motors[i];
    std::snprintf(value, sizeof(value), "%s %d", motors[i].name, std::abs(motors[i].port));
    print(x + 6, y + 4, value);
    const double temperature = reading.temperature.value_or(0);
    const auto color = temperature >= motor_temp_limit ? red : temperature >= 45.0 ? amber : green;
    if (reading.temperature) {
      std::snprintf(value, sizeof(value), "%.1fC", temperature);
      print(x + 101, y + 4, value, color);
    } else {
      print(x + 101, y + 4, "--", gray);
    }
    bar({x + 149, y + 8, 17, 7}, temperature / motor_temp_limit, color);
    if (reading.rpm) {
      std::snprintf(value, sizeof(value), "%drpm", *reading.rpm);
      print(x + 169, y + 4, value);
    } else {
      print(x + 169, y + 4, "--", gray);
    }
  }
}

void draw_sensor(int x, const char* name, const std::optional<TrackerReading>& reading) {
  fill({x, 40, 150, 150}, panel);
  print(x + 32, 46, name, gray);
  const int cx = x + 75, cy = 107;
  dot(cx, cy, 39, track);
  dot(cx, cy, 33, panel);
  if (!reading) {
    print(cx - 12, cy - 9, "--", gray);
    print(x + 22, 153, "NO SENSOR DATA", gray);
    return;
  }

  const auto bearing = reading->angle * radians_per_degree;
  dot(cx + std::lround(std::sin(bearing) * 36),
      cy - std::lround(std::cos(bearing) * 36), 3, red);
  char value[24];
  std::snprintf(value, sizeof(value), "%5.1f", reading->angle);
  print(cx - 20, cy - 9, value);
  std::snprintf(value, sizeof(value), "%+.1f in", reading->inches);
  print(x + 19, 144, value);
  if (reading->degrees_per_second) {
    std::snprintf(value, sizeof(value), "%+.0f deg/s", *reading->degrees_per_second);
    print(x + 19, 163, value, gray);
  }
}

void print_number(int x, int y, const char* format, double value, pros::text_format_e_t font = small) {
  char buffer[24];
  std::snprintf(buffer, sizeof(buffer), format, value);
  print(x, y, buffer, white, font);
}

void draw_tuning(bool force_redraw = true) {
  const char* const names[] = {"DRIVE", "HEADING", "TURN", "SWING", "ODOM ANG", "BOOMERANG"};
  const ez::PID::Constants gains[] = {
    chassis.fwd_rev_drivePID.constants_get(), chassis.headingPID.constants_get(),
    chassis.turnPID.constants_get(), chassis.fwd_rev_swingPID.constants_get(),
    chassis.odom_angularPID.constants_get(), chassis.boomerangPID.constants_get()
  };
  const char* const odom[] = {"L TRK OFF", "B TRK OFF", "LOOKAHEAD", "BOOM DIST", "DLEAD", "TURN BIAS"};
  const auto* left = chassis.odom_tracker_left;
  const auto* back = chassis.odom_tracker_back;
  const double values[] = {left ? chassis.odom_tracker_left->distance_to_center_get() : NAN,
                           back ? chassis.odom_tracker_back->distance_to_center_get() : NAN,
                           chassis.odom_look_ahead_get(), chassis.odom_boomerang_distance_get(),
                           chassis.odom_boomerang_dlead_get(), chassis.odom_turn_bias_get()};
  std::array<double, 30> tuning{};
  auto output = tuning.begin();
  for (const auto& row : gains) {
    const double entries[] = {row.kp, row.ki, row.kd, row.start_i};
    output = std::copy(std::begin(entries), std::end(entries), output);
  }
  std::copy(std::begin(values), std::end(values), output);
  static std::array<double, 30> last{};
  const auto unchanged = [](double a, double b) { return a == b || (std::isnan(a) && std::isnan(b)); };
  if (!force_redraw && std::equal(tuning.begin(), tuning.end(), last.begin(), unchanged)) return;
  last = tuning;

  fill({8, 40, 304, 151}, panel);
  fill({318, 40, 154, 151}, panel);
  print(14, 44, "PID GAINS", red);
  print(326, 44, "ODOMETRY", red);
  constexpr int columns[] = {93, 143, 193, 242};
  const char* const labels[] = {"kP", "kI", "kD", "I-START"};
  for (int i = 0; i < 4; ++i) print(columns[i], 44, labels[i], gray);
  for (int row = 0; row < 6; ++row) {
    const int y = 64 + row * 21;
    line(14, y - 3, 303, y - 3, track);
    line(326, y - 3, 464, y - 3, track);
    print(14, y, names[row]);
    const double numbers[] = {gains[row].kp, gains[row].ki, gains[row].kd, gains[row].start_i};
    for (int i = 0; i < 4; ++i) print_number(columns[i], y, "%.4g", numbers[i]);
    print(326, y, odom[row], gray);
    if (std::isfinite(values[row])) print_number(406, y, row < 2 ? "%.2f in" : row < 4 ? "%.3g in" : "%.4g", values[row]);
    else print(406, y, "--", gray);
  }
}

void draw_position() {
  const char* const labels[] = {"X (IN)", "Y (IN)", "HEADING (DEG)"};
  const auto& pose = displayed.pose;
  const auto heading = pose ? std::optional<double>(pose->heading) : displayed.imu;
  const double values[] = {pose ? pose->x : 0.0, pose ? pose->y : 0.0, heading.value_or(0.0)};
  for (int row = 0; row < 3; ++row) {
    const int y = 40 + row * 51;
    fill({8, y, 214, 47}, panel);
    fill({8, y, 5, 47}, red);
    print(20, y + 3, labels[row], red);
    if (row == 2 ? heading.has_value() : pose.has_value()) {
      print_number(20, y + 16, "%.1f", values[row], large);
    }
    else print(20, y + 16, "--", white, large);
  }
  constexpr int cx = 350, cy = 115;
  dot(cx, cy, 68, 0x6e0a06);
  dot(cx, cy, 66, panel);
  print(cx - 13, 58, "FWD", gray);
  if (heading) {
    const double bearing = *heading * radians_per_degree;
    line(cx, cy, cx + std::lround(std::sin(bearing) * 41),
         cy - std::lround(std::cos(bearing) * 41), red);
  }
  if (displayed.imu) {
    char imu[20];
    std::snprintf(imu, sizeof(imu), "IMU %.1f", *displayed.imu);
    print(cx - 38, 172, imu, gray);
  } else {
    print(cx - 22, 172, "IMU --", gray);
  }
  dot(cx, cy, 5, white);
}

void draw_content(int current) {
  const int battery = displayed.charge;
  draw_charge(battery);
  fill({0, 34, 480, 164}, bg);
  switch (current) {
    case auton_page: draw_auton(); break;
    case diagnostics_page: draw_diagnostics(battery); break;
    case sensors_page: draw_sensor(86, "VERTICAL", displayed.vertical);
            draw_sensor(244, "HORIZONTAL", displayed.horizontal); break;
    case tuning_page: draw_tuning(); break;
    case position_page: draw_position(); break;
  }
}

void on_touch(int x, int y) {
  if (prev_nav.contains(x, y)) { prev_page(); return; }
  if (next_nav.contains(x, y)) { next_page(); return; }
  const int count = auton_count();
  if (page.load() != 0 || count < 2 || auton_locked()) return;
  const int direction = next_auton.contains(x, y) ? 1 : prev_auton.contains(x, y) ? -1 : 0;
  if (direction == 0) return;
  const int next = (selected_auton.load() + direction + count) % count;
  selected_auton.store(next);
  ez::as::auton_selector.auton_page_current = next;
  ez::as::auto_sd_update();
}

double round_tenth(double value) { return std::round(value * 10.0) / 10.0; }

double wrap_heading(double degrees) {
  const double angle = std::fmod(degrees, 360.0);
  const double positive = angle < 0.0 ? angle + 360.0 : angle;
  const double rounded = round_tenth(positive);
  return rounded >= 360.0 ? 0.0 : rounded;
}

std::optional<TrackerReading> read_tracker(ez::tracking_wheel* wheel) {
  if (!wheel) return std::nullopt;
  const int angle = wheel->smart_encoder.get_angle();
  const int position = wheel->smart_encoder.get_position();
  const double ticks_per_inch = wheel->ticks_per_inch();
  if (angle == PROS_ERR || position == PROS_ERR || !std::isfinite(ticks_per_inch) ||
      ticks_per_inch == 0.0) {
    return std::nullopt;
  }

  const int speed = wheel->smart_encoder.get_velocity();
  const auto velocity = speed == PROS_ERR ? std::nullopt : std::optional<double>(std::round(speed / 100.0));
  return TrackerReading{wrap_heading(angle / 100.0), round_tenth(position / ticks_per_inch), velocity};
}

void telemetry_task() {
  while (true) {
    Telemetry sample;
    const double charge = pros::battery::get_capacity();
    if (std::isfinite(charge) && charge >= 0.0 && charge <= 100.0) {
      sample.charge = std::lround(charge);
    }
    switch (page.load()) {
      case diagnostics_page: {
        const int voltage = pros::battery::get_voltage();
        if (voltage >= 0 && voltage != PROS_ERR) sample.voltage_mv = ((voltage + 50) / 100) * 100;
        for (int i = 0; i < motor_count; ++i) {
          const auto port = motors[i].port;
          const double temperature = pros::c::motor_get_temperature(port);
          const double rpm = pros::c::motor_get_actual_velocity(port);
          if (std::isfinite(temperature) && temperature >= 0.0 && temperature <= 200.0) {
            sample.motors[i].temperature = round_tenth(temperature);
          }
          if (std::isfinite(rpm) && std::abs(rpm) <= 9999) sample.motors[i].rpm = std::lround(rpm);
        }
        break;
      }
      case sensors_page:
        sample.vertical = read_tracker(chassis.odom_tracker_left);
        sample.horizontal = read_tracker(chassis.odom_tracker_back);
        break;
      case position_page: {
        if (chassis.drive_imu_calibrated()) {
          const double imu = chassis.drive_imu_get();
          if (std::isfinite(imu)) sample.imu = wrap_heading(imu);
        }
        if (chassis.odom_enabled()) {
          const auto pose = chassis.odom_pose_get();
          if (std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta)) {
            sample.pose = Pose{round_tenth(pose.x), round_tenth(pose.y), wrap_heading(pose.theta)};
          }
        }
        break;
      }
    }
    {
      // Do not hold the lock while reading smart ports or drawing the display.
      std::lock_guard guard(telemetry_lock);
      latest = sample;
      sampled_at = pros::millis();
    }
    pros::delay(170);
  }
}


void refresh_telemetry(int current, bool redraw = true) {
  Telemetry sample;
  {
    std::unique_lock guard(telemetry_lock, std::try_to_lock);
    if (!guard.owns_lock()) return;
    if (pros::millis() - sampled_at < 2000) sample = latest;
  }
  const bool charge_changed = sample.charge != displayed.charge;
  const bool diagnostics_changed = charge_changed ||
      sample.voltage_mv != displayed.voltage_mv || sample.motors != displayed.motors;
  const bool sensors_changed = sample.vertical != displayed.vertical || sample.horizontal != displayed.horizontal;
  const bool position_changed = sample.pose != displayed.pose || sample.imu != displayed.imu;
  displayed = sample;
  if (!redraw) return;
  if (charge_changed) draw_charge(displayed.charge);
  if (current == diagnostics_page && diagnostics_changed) draw_diagnostics(displayed.charge);
  if (current == sensors_page && sensors_changed) {
    draw_sensor(86, "VERTICAL", displayed.vertical);
    draw_sensor(244, "HORIZONTAL", displayed.horizontal);
  }
  if (current == tuning_page) draw_tuning(false);
  if (current == position_page && position_changed) draw_position();
}

void screen_task() {
  bool touching = false;
  int last_page = page.load();
  int last_auton = selected_auton.load();
  bool locked = auton_locked();
  draw_chrome(last_page);
  draw_content(last_page);
  auto last_refresh = pros::millis();
  while (true) {
    const auto touch = pros::screen::touch_status();
    if (touch.touch_status == pros::E_TOUCH_RELEASED) {
      touching = false;
    } else if (touch.touch_status == pros::E_TOUCH_PRESSED || touch.touch_status == pros::E_TOUCH_HELD) {
      if (!touching) on_touch(touch.x, touch.y);
      touching = true;
    }

    const int current_page = page.load();
    const int current_auton = selected_auton.load();
    const bool current_lock = auton_locked();
    if (current_page != last_page) {
      refresh_telemetry(current_page, false);
      draw_chrome(current_page);
      draw_content(current_page);
      last_page = current_page;
    } else if (current_page == auton_page && (current_lock != locked || current_auton != last_auton)) {
      draw_auton();
    }
    const auto now = pros::millis();
    if (now - last_refresh >= telemetry_refresh_ms) {
      refresh_telemetry(current_page);
      last_refresh = now;
    }
    last_auton = current_auton;
    locked = current_lock;
    pros::delay(20);
  }
}

}  // namespace

void set_page(int index) {
  if (index >= 0 && index < page_count) page.store(index);
}

void next_page() { set_page((page.load() + 1) % page_count); }
void prev_page() { set_page((page.load() + page_count - 1) % page_count); }

void run_selected_auton() {
  const int index = selected_auton.load();
  if (index >= 0 && index < auton_count()) ez::as::auton_selector.Autons[index].auton_call();
}

void init() {
  if (auton_count() > 0) {
    ez::as::auton_selector_initialize();
    auto& index = ez::as::auton_selector.auton_page_current;
    if (index < 0 || index >= auton_count()) index = 0;
    selected_auton.store(index);
  }
  for (const auto& motor : chassis.left_motors) add_motor("LEFT", motor.get_port());
  for (const auto& motor : chassis.right_motors) add_motor("RIGHT", motor.get_port());
  for (const auto port : dr4b.get_port_all()) add_motor("4BAR", port);
  add_motor("CLAW ROT", ClawRotation.get_port());
  // Both tasks yield so initialize() can return to normal PROS competition control.
  static pros::Task screen(screen_task, "Whiplash screen");
  static pros::Task telemetry(telemetry_task, "Whiplash telemetry");
}

}  // namespace brain_ui
