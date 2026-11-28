#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "recording_sha256.h"

// Driver-run recorder: drive a 15-second run by hand, save what the robot did to the SD card,
// then turn the saved file into auton code on a computer with tools/rec_to_auton.py.
// Position comes from the same odometry the auton motions use (left + right drive encoders + IMU),
// so a recorded point means the same thing to chassis.drive_to_point() during replay.

constexpr double recorder_limit_ms = 15000; // Length of the autonomous period.
constexpr double recorder_warn_ms = 12000;  // One buzz when 3 seconds are left.
constexpr double recorder_countdown_ms = 3000; // Preparation time, outside the 15-second run.
constexpr double recorder_period_ms = 10;   // One sample per driver loop (100 per second).
constexpr int recorder_capacity = static_cast<int>(recorder_limit_ms / recorder_period_ms) + 8;

struct RecorderSample {
  float t_ms;                  // Time since the countdown ended.
  float x, y, heading;         // Inches and degrees. Start = (0, 0, 0); heading is clockwise-positive.
  float left_in, right_in;     // Travel of each drive side since the start, from LF and RF.
  float left_volt, right_volt; // Voltage at LF and RF.
  float left_amp, right_amp;   // Current at LF and RF. High current with little travel = pushing or stalled.
  float lift_deg;              // DR4B bar angle.
  int intake_pct;              // Positive = L2 forward, negative = R2 reverse, 0 = stopped.
  bool grab, rotate, flippy;   // Pneumatic states.
};

constexpr char recorder_csv_header[] =
    "t_ms,x_in,y_in,heading_deg,left_in,right_in,left_volt,right_volt,left_amp,right_amp,"
    "lift_deg,intake_pct,grab,rotate,flippy\n";

// Writes one CSV row. Returns the number of characters written, or 0 if it does not fit.
inline int recorder_csv_line(char* out, size_t size, const RecorderSample& s) {
  const int n = snprintf(out, size, "%.0f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%d,%d,%d,%d\n",
      static_cast<double>(s.t_ms), static_cast<double>(s.x), static_cast<double>(s.y),
      static_cast<double>(s.heading), static_cast<double>(s.left_in), static_cast<double>(s.right_in),
      static_cast<double>(s.left_volt), static_cast<double>(s.right_volt),
      static_cast<double>(s.left_amp), static_cast<double>(s.right_amp),
      static_cast<double>(s.lift_deg), s.intake_pct, s.grab ? 1 : 0, s.rotate ? 1 : 0, s.flippy ? 1 : 0);
  return n > 0 && static_cast<size_t>(n) < size ? n : 0;
}

// --- Sending a run over the USB cable (when there is no SD card) ---
// Every line is "#" + body + "*" + CRC + "\n", so tools/rec_receive.py can drop damaged lines and
// ignore everything else the program prints. The CRC is CRC-16/CCITT-FALSE of the body, as 4 hex digits
// (Python: binascii.crc_hqx(body, 0xFFFF)).
//   #B <run id> <rows> SHA256 <column names>   start of a run requiring whole-file verification
//   #R <run id> <row number> <csv row>  one sample; row numbers start at 0
//   #E <run id> <rows> <SHA-256>        end of a run
//   #A <run id> <rows> <SHA-256>        computer confirms the verified file was saved to disk
// Legacy helpers can omit the hash marker/digest to read recordings from older firmware.
// The run id tells two recordings apart, so a receiver never mixes rows from different runs.
constexpr int recorder_usb_lines_per_tick = 3; // About 300 bytes per 10 ms loop, only after recording.

inline uint16_t recorder_crc16(const char* data, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(static_cast<unsigned char>(data[i])) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

// Appends "*CRC\n" to a body already written at out[1..] after the leading '#'.
// Returns the full line length, or 0 if it does not fit.
inline int recorder_frame(char* out, size_t size, int body_length) {
  if (body_length <= 0 || static_cast<size_t>(body_length) + 8 > size) return 0;
  const uint16_t crc = recorder_crc16(out + 1, static_cast<size_t>(body_length));
  const int tail = snprintf(out + 1 + body_length, size - 1 - body_length, "*%04X\n", crc);
  return tail == 6 ? 1 + body_length + tail : 0;
}

inline int recorder_usb_begin(char* out, size_t size, uint32_t run_id, int rows, bool with_hash = false) {
  // Column names without the trailing newline of the CSV header.
  const int n = snprintf(out, size, "#B %08lX %d %s%.*s", static_cast<unsigned long>(run_id), rows,
                         with_hash ? "SHA256 " : "",
                         static_cast<int>(sizeof(recorder_csv_header) - 2), recorder_csv_header);
  return n > 0 && static_cast<size_t>(n) < size ? recorder_frame(out, size, n - 1) : 0;
}

inline int recorder_usb_row(char* out, size_t size, uint32_t run_id, int row, const RecorderSample& s,
                            RecordingSha256* hash = nullptr) {
  const int n = snprintf(out, size, "#R %08lX %d ", static_cast<unsigned long>(run_id), row);
  if (n <= 0 || static_cast<size_t>(n) >= size) return 0;
  const int csv = recorder_csv_line(out + n, size - n, s);
  if (csv < 2) return 0;
  if (hash) hash->update(out + n, static_cast<size_t>(csv));
  return recorder_frame(out, size, n + csv - 2); // Drop the CSV row's newline; the frame adds its own.
}

inline int recorder_usb_end(char* out, size_t size, uint32_t run_id, int rows, const char* hash = nullptr) {
  const int n = snprintf(out, size, "#E %08lX %d%s%s", static_cast<unsigned long>(run_id), rows,
                         hash ? " " : "", hash ? hash : "");
  return n > 0 && static_cast<size_t>(n) < size ? recorder_frame(out, size, n - 1) : 0;
}

inline bool recorder_usb_ack_matches(const char* line, uint32_t run_id, int rows, const char* hash) {
  unsigned long received_id = 0;
  int received_rows = 0, consumed = 0;
  unsigned received_crc = 0;
  char received_hash[65] = {};
  const int fields = sscanf(line, "#A %8lx %d %64[0123456789abcdef]*%4x%n",
                            &received_id, &received_rows, received_hash, &received_crc, &consumed);
  const char* star = strrchr(line, '*');
  return fields == 4 && consumed == static_cast<int>(strlen(line)) && star &&
      received_id == run_id && received_rows == rows && strlen(received_hash) == 64 &&
      strcmp(received_hash, hash) == 0 &&
      received_crc == recorder_crc16(line + 1, static_cast<size_t>(star - line - 1));
}

// Button logic without hardware, so tests can check it on a computer.
//   idle      --A (sticks released)--> armed      The robot is zeroed here: this spot is (0, 0, 0).
//   armed     --3 seconds-->           recording  Starts automatically, even without driver input.
//   armed     --A-->                   armed      Restart the countdown and re-zero.
//   armed     --B-->                   idle       Cancelled; nothing is saved.
//   recording --B or 15 seconds-->     idle       Finished; the run is saved.
struct RecorderLogic {
  enum State { idle, armed, recording };
  enum Event { none, arm, start, warn, finish, cancel };
  State state = idle;
  double armed_ms = 0;
  double start_ms = 0;
  bool warned = false;

  double elapsed_ms(double now_ms) const { return state == recording ? now_ms - start_ms : 0; }

  int countdown_seconds(double now_ms) const {
    if (state != armed) return 0;
    const double remaining = recorder_countdown_ms - (now_ms - armed_ms);
    return remaining > 0 ? static_cast<int>(std::ceil(remaining / 1000.0)) : 0;
  }

  Event update(bool arm_press, bool stop_press, bool driver_input, double now_ms) {
    switch (state) {
      case idle:
        // Arm only with the sticks and buttons released, so the zero point is taken standing still.
        if (arm_press && !stop_press && !driver_input) { state = armed; armed_ms = now_ms; return arm; }
        return none;
      case armed:
        if (stop_press) { state = idle; return cancel; }
        if (arm_press) { armed_ms = now_ms; return arm; }
        if (now_ms - armed_ms >= recorder_countdown_ms) {
          state = recording;
          start_ms = now_ms;
          warned = false;
          return start;
        }
        return none; // Early driver input cannot skip the countdown.
      case recording:
        if (stop_press || now_ms - start_ms >= recorder_limit_ms) { state = idle; return finish; }
        if (!warned && now_ms - start_ms >= recorder_warn_ms) { warned = true; return warn; }
        return none;
    }
    return none;
  }
};

// Hardware side (src/recorder.cpp). Call recorder_tick() at the end of every driver loop.
//   allowed:      false on a competition switch or field control, so a match can never be interrupted.
//   driver_input: any stick outside its deadband or any action button held.
//   intake_pct:   the intake command sent this loop.
// Buttons: A starts a 3-second countdown, B stops (or cancels), holding and releasing Up sends the last run over USB.
// The last run stays in memory until the next recording or until the program stops.
// Returns true when it braked the drive itself (recording armed or finished,
// which also pauses to save): the caller must restart its drive ramps from 0.
bool recorder_tick(bool allowed, bool imu_ready, bool driver_input, int intake_pct, double now_ms, bool send_requested);
void recorder_cancel();              // Drop an armed or running recording, or stop a USB send.
bool recorder_counting_down();       // Pause driver commands until the countdown ends.
bool recorder_can_send();            // A completed run is available for USB transfer.
bool recorder_sending();             // A USB send is in progress: other code should not print.
const char* recorder_status();       // Short text for the controller screen (at most 19 characters).
const char* recorder_take_rumble();  // Rumble pattern to play once, or nullptr.
