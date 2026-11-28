#include "vex.h"
#include "recorder.h"

namespace {
RecorderLogic logic;
RecorderSample samples[recorder_capacity];
int sample_count = 0;      // Rows of the last finished (or current) run.
uint32_t run_id = 0;       // Identifies the run in memory when it is sent over USB.

bool unsaved = false;
bool confirm_drop = false; // A was pressed once while an unsaved run is in memory...
double confirm_ms = 0;     // ...at this time. The second A must follow within recorder_confirm_ms.
constexpr double recorder_confirm_ms = 3000;
int send_row = -1;         // -1: not sending. Otherwise the next row to send; sample_count = end line.
RecordingSha256 send_hash;
char expected_hash[65] = "";
bool awaiting_pc = false;
double pc_deadline_ms = 0;
double next_sample_ms = 0;
float left_start = 0, right_start = 0;
bool last_arm = false, last_stop = false, last_send = false;
int last_file_number = 0;
char status[24] = "";
const char* rumble = nullptr;

char csv[sizeof(recorder_csv_header) + recorder_capacity * 112];

void set_status(const char* text) {
  snprintf(status, sizeof(status), "%-19.19s", text); // Pad so a shorter text erases the old one.
}

RecorderSample read_sample(double t_ms, int intake_pct) {
  RecorderSample s;
  s.t_ms = t_ms;
  s.x = chassis.get_X_position();
  s.y = chassis.get_Y_position();
  s.heading = chassis.get_absolute_heading();
  s.left_in = chassis.get_left_position_in() - left_start;
  s.right_in = chassis.get_right_position_in() - right_start;
  s.left_volt = LF.voltage(volt);
  s.right_volt = RF.voltage(volt);
  s.left_amp = LF.current(amp);
  s.right_amp = RF.current(amp);
  s.lift_deg = dr4b_angle();
  s.intake_pct = intake_pct;
  s.grab = Grab.value();
  s.rotate = Rotate.value();
  s.flippy = Flippy.value();
  return s;
}

// Returns the number of the saved file (rec_NNN.csv), or 0 if saving failed.
int save() {
  if (!Brain.SDcard.isInserted()) return 0;
  size_t length = sizeof(recorder_csv_header) - 1;
  memcpy(csv, recorder_csv_header, length);
  for (int i = 0; i < sample_count; ++i) {
    const int n = recorder_csv_line(csv + length, sizeof(csv) - length, samples[i]);
    if (n == 0) return 0;
    length += n;
  }
  // Never overwrite an earlier run: take the first unused number.
  char name[16];
  for (int number = last_file_number + 1; number <= 999; ++number) {
    snprintf(name, sizeof(name), "rec_%03d.csv", number);
    if (Brain.SDcard.exists(name)) continue;
    const int32_t written = Brain.SDcard.savefile(name, reinterpret_cast<uint8_t*>(csv),
                                                  static_cast<int32_t>(length));
    if (written != static_cast<int32_t>(length)) return 0;
    last_file_number = number;
    return number;
  }
  return 0;
}

// Sends a few lines per driver loop, so driving stays responsive and the USB link is never flooded.
void send_some(double now_ms) {
  char line[160];
  for (int i = 0; i < recorder_usb_lines_per_tick && send_row >= 0; ++i) {
    int n;
    if (send_row < sample_count) {
      n = recorder_usb_row(line, sizeof(line), run_id, send_row, samples[send_row], &send_hash);
      ++send_row;
    } else {
      send_hash.hex(expected_hash);
      n = recorder_usb_end(line, sizeof(line), run_id, sample_count, expected_hash);
      send_row = -1;
      awaiting_pc = true;
      pc_deadline_ms = now_ms + 5000;
      set_status("PC verifying file");
    }
    if (n > 0) fputs(line, stdout);
  }
  fflush(stdout);
  if (send_row >= 0) {
    char text[24];
    snprintf(text, sizeof(text), "USB sending %d%%", send_row * 100 / (sample_count + 1));
    set_status(text);
  }
}

void start_send(double now_ms) {
  char line[200];
  send_hash = RecordingSha256();
  send_hash.update(recorder_csv_header, sizeof(recorder_csv_header) - 1);
  expected_hash[0] = '\0';
  awaiting_pc = false;
  const int n = recorder_usb_begin(line, sizeof(line), run_id, sample_count, true);
  if (n > 0) fputs(line, stdout);
  send_row = 0;
  confirm_drop = false; // A stopped or finished send needs a fresh confirmation before A drops the run.
  send_some(now_ms);
}

void receive_pc_confirmation() {
  static char line[128];
  static size_t length = 0;
  static bool overflow = false;
  // Non-blocking input keeps sampling and driver control responsive.
  for (int i = 0; i < 128; ++i) {
    const int ch = vexSerialReadChar(1);
    if (ch < 0) break;
    if (ch == '\n') {
      line[length] = '\0';
      if (!overflow && awaiting_pc && recorder_usb_ack_matches(line, run_id, sample_count, expected_hash)) {
        awaiting_pc = false;
        unsaved = false;
        confirm_drop = false;
        set_status("PC saved: SHA256 OK");
        rumble = ". .";
      }
      length = 0;
      overflow = false;
    } else if (ch != '\r') {
      if (length < sizeof(line) - 1) line[length++] = static_cast<char>(ch);
      else overflow = true;
    }
  }
}
} // namespace

void recorder_cancel() {
  // A run cut off partway is not a recording: drop it, so Up can never send it, and above all never
  // under the id of the previous run, which a receiver still missing rows would fill in with it.
  if (logic.state == RecorderLogic::recording) sample_count = 0;
  if (logic.state != RecorderLogic::idle) set_status("REC cancelled");
  if (send_row >= 0 || awaiting_pc) set_status("USB send stopped");
  logic.state = RecorderLogic::idle;
  send_row = -1;
  awaiting_pc = false;
}

bool recorder_sending() { return send_row >= 0; }

bool recorder_counting_down() { return logic.state == RecorderLogic::armed; }

const char* recorder_status() { return status; }

const char* recorder_take_rumble() {
  const char* pattern = rumble;
  rumble = nullptr;
  return pattern;
}

bool recorder_tick(bool allowed, bool imu_ready, bool driver_input, int intake_pct, double now_ms) {
  const bool arm = Controller.ButtonA.pressing();
  const bool stop = Controller.ButtonB.pressing();
  const bool send = Controller.ButtonUp.pressing();
  bool arm_press = arm && !last_arm;
  const bool stop_press = stop && !last_stop;
  const bool send_press = send && !last_send;
  last_arm = arm;
  last_stop = stop;
  last_send = send;
  bool stopped_drive = false; // Recording armed or finished: this call braked the drive.

  if (!allowed) {
    if (logic.state != RecorderLogic::idle || send_row >= 0 || awaiting_pc) recorder_cancel();
    return stopped_drive;
  }

  receive_pc_confirmation();
  if (awaiting_pc && now_ms >= pc_deadline_ms) {
    awaiting_pc = false;
    set_status("PC no ACK: Up retry");
    rumble = "...";
  }

  if (send_row >= 0) {
    if (stop_press) {
      recorder_cancel();
      rumble = "..";
    } else {
      send_some(now_ms);
    }
    return stopped_drive; // Recording cannot start while a send is running.
  }
  if (send_press && logic.state == RecorderLogic::idle) {
    if (sample_count == 0) {
      set_status("Nothing to send");
    } else {
      start_send(now_ms);
    }
    return stopped_drive;
  }

  // B while nothing is counting down, recording or sending: dismiss the recorder message and go back to
  // the normal driving screen. It also stops waiting for the PC and drops a pending "A again". The run
  // stays in memory, so Up can still send it.
  if (stop_press && logic.state == RecorderLogic::idle) {
    if (awaiting_pc) rumble = "..";
    awaiting_pc = false;
    confirm_drop = false;
    set_status("");
    return stopped_drive;
  }

  // Refuse to arm when the run could not be measured, and say why.
  if (arm_press && logic.state == RecorderLogic::idle) {
    if (!imu_ready || !chassis.Gyro.installed() || chassis.Gyro.isCalibrating()) {
      set_status("REC: IMU not ready");
      arm_press = false;
    } else if (driver_input) {
      set_status("REC: let go first");
    } else if (unsaved && !(confirm_drop && now_ms - confirm_ms < recorder_confirm_ms)) {
      // A new recording replaces the one in memory: ask before losing a run that is not on the SD card.
      // Only a second A soon after this warning counts, so a much later A cannot drop it unasked.
      set_status("Not saved! A again");
      rumble = "..";
      confirm_drop = true;
      confirm_ms = now_ms;
      arm_press = false;
    }
  }

  switch (logic.update(arm_press, stop_press, driver_input, now_ms)) {
    case RecorderLogic::arm:
      awaiting_pc = false;
      chassis.drive_stop(brake);
      stopped_drive = true;
      float_intake.stop(brake);
      dr4b_hold();
      // This spot and direction become (0, 0) and heading 0, exactly as autonomous() sets them.
      chassis.set_coordinates(0, 0, 0);
      confirm_drop = false;
      rumble = ".";
      break;
    case RecorderLogic::start:
      left_start = chassis.get_left_position_in();
      right_start = chassis.get_right_position_in();
      sample_count = 0;
      unsaved = false;
      run_id = timer::system(); // A new id from the first row on, so no row is ever sent under an old one.
      next_sample_ms = now_ms;
      rumble = "-"; // A distinct start signal after 3, 2, 1.
      break;
    case RecorderLogic::warn:
      rumble = ".";
      break;
    case RecorderLogic::cancel:
      set_status("REC cancelled");
      rumble = "..";
      break;
    case RecorderLogic::finish: {
      const double seconds = sample_count > 0 ? samples[sample_count - 1].t_ms / 1000.0 : 0;
      // Stop like the end of autonomous: saving takes a moment, and motors must not keep
      // running on their last command while this loop is busy writing the file.
      chassis.drive_stop(brake);
      float_intake.stop(brake);
      dr4b_hold();
      char text[24];
      if (!Brain.SDcard.isInserted()) {
        // Kept in memory: plug the USB cable into the Brain, start tools/rec_receive.py, press Up.
        unsaved = sample_count > 0;
        snprintf(text, sizeof(text), "%.1fs: USB, then Up", seconds);
        rumble = "-";
      } else {
        const int number = save();
        unsaved = number == 0 && sample_count > 0;
        if (number > 0) snprintf(text, sizeof(text), "Saved rec_%03d %.1fs", number, seconds);
        else snprintf(text, sizeof(text), "SD failed: Up = USB");
        rumble = number > 0 ? "-" : "...";
      }
      set_status(text);
      return true; // Braked, and the save above may have paused this loop.
    }
    case RecorderLogic::none:
      break;
  }

  if (logic.state == RecorderLogic::armed) {
    char text[24];
    snprintf(text, sizeof(text), "REC starts in %d", logic.countdown_seconds(now_ms));
    set_status(text);
    return stopped_drive;
  }
  if (logic.state != RecorderLogic::recording) return stopped_drive;
  if (now_ms >= next_sample_ms && sample_count < recorder_capacity) {
    samples[sample_count++] = read_sample(logic.elapsed_ms(now_ms), intake_pct);
    next_sample_ms += recorder_period_ms;
    if (next_sample_ms <= now_ms) next_sample_ms = now_ms + recorder_period_ms; // Skip missed times; never burst to catch up.
  }
  char text[24];
  snprintf(text, sizeof(text), "REC %.1fs / 15", logic.elapsed_ms(now_ms) / 1000.0);
  set_status(text);
  return stopped_drive;
}
