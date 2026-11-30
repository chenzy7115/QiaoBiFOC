/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
#include <unity.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>

#include "qiaobi_pid.h"
#include "qiaobi_lowpass_filter.h"
#include "qiaobi_svpwm.h"
#include "qiaobi_math.h"
#include "qiaobi_get_merge.h"
#include "qiaobi_console.h"

static unsigned long mock_time_us = 0;
unsigned long qb_test_micros() { return mock_time_us; }

QbTestSerial Serial;

static QiaoBiRuntimeSnapshot console_state;
static float console_targets[2] = {};
static bool console_clamped[2] = {};
static bool console_faulted = false;
static bool console_operation_ok = true;
static unsigned int console_command_notes = 0;

static void advanceUs(unsigned long elapsed) { mock_time_us += elapsed; }

void setUp() {
  mock_time_us = 1000;
  console_state = {};
  console_state.vbus = 12.6f;
  console_state.configured_voltage = 12.6f;
  console_state.target_limit = 0.5f;
  console_state.over_current_limit[0] = console_state.over_current_limit[1] = 1.5f;
  console_state.timeout_ms = 500;
  console_state.stream_enabled = true;
  console_state.report_interval_loops = 100;
  console_state.ready = true;
  console_state.enabled = true;
  console_state.fault_reason = "";
  console_state.recovery_guide = "";
  console_state.cycle_max_us = 1200;
  console_state.cycle_average_us = 1000;
  console_state.cycle_overruns = 2;
  for (int motor = 0; motor < 2; ++motor) {
    console_state.modes[motor] = QIAOBI_CONTROL_TORQUE;
    console_state.current_pid[motor] = {5.0f, 200.0f, 0.0f, 100000.0f, 7.27f};
    console_state.velocity_pid[motor] = {0.15f, 1.0f, 0.0f, 100000.0f, 0.5f};
    console_state.angle_pid[motor] = {2.0f, 0.0f, 0.0f, 100000.0f, 100.0f};
  }
  console_targets[0] = console_targets[1] = 0.0f;
  console_clamped[0] = console_clamped[1] = false;
  console_faulted = false;
  console_operation_ok = true;
  console_command_notes = 0;

  // Reset the console's file-local pending GET state between tests.
  QB_handleCommand("GET 1");
  QB_flushPendingGet();
  Serial.clear();
}

void tearDown() {}

bool QB_isFaulted() { return console_faulted; }
void QB_noteCommand() { ++console_command_notes; }

QiaoBiRuntimeSnapshot QB_runtimeSnapshot() {
  console_state.faulted = console_faulted;
  console_state.targets[0] = console_targets[0];
  console_state.targets[1] = console_targets[1];
  return console_state;
}

bool QB_setTarget(int motor, float target, bool* clamped) {
  if (!console_operation_ok) return false;
  console_targets[motor] = target;
  console_state.target_active[motor] = target != 0.0f;
  if (clamped != nullptr) *clamped = console_clamped[motor];
  return true;
}

float QB_getTarget(int motor) { return console_targets[motor]; }

bool QB_stopMotor(int motor) {
  if (!console_operation_ok) return false;
  console_targets[motor] = 0.0f;
  console_state.target_active[motor] = false;
  return true;
}

bool QB_setRuntimePid(int, int, char, float) { return console_operation_ok; }
bool QB_setRuntimeVoltage(float) { return console_operation_ok; }
bool QB_setTargetLimit(float) { return console_operation_ok; }
bool QB_setOverCurrentLimit(int, float) { return console_operation_ok; }
bool QB_setMaxVelocity(int, float) { return console_operation_ok; }

bool QB_setTimeout(bool enabled, uint32_t timeout_ms) {
  if (!console_operation_ok) return false;
  console_state.timeout_enabled = enabled;
  console_state.timeout_ms = timeout_ms;
  return true;
}

bool QB_setControlMode(int motor, QiaoBiControlMode mode) {
  if (!console_operation_ok) return false;
  console_state.modes[motor] = mode;
  return true;
}

bool QB_setReportConfig(bool enabled, bool extended, uint32_t interval_loops) {
  if (!console_operation_ok) return false;
  console_state.stream_enabled = enabled;
  console_state.extended_stream = extended;
  console_state.report_interval_loops = interval_loops;
  return true;
}

bool QB_requestClearFault() { return console_operation_ok; }
bool QB_calibrateCurrentOffsets() { return console_operation_ok; }
bool QB_alignRuntime(int) { return console_operation_ok; }
bool QB_zeroPosition(int) { return console_operation_ok; }
bool QB_saveConfig() { return console_operation_ok; }
bool QB_loadConfig() { return console_operation_ok; }
bool QB_saveAlignment() { return console_operation_ok; }
bool QB_loadAlignment() { return console_operation_ok; }
bool QB_factoryReset() { return console_operation_ok; }

static void assertEnglishAsciiOutput() {
  for (unsigned char byte : Serial.output) {
    TEST_ASSERT_TRUE(byte < 128);
  }
}

static void expectConsoleOutput(const char* command, const char* expected) {
  Serial.clear();
  QB_handleCommand(command);
  TEST_ASSERT_EQUAL_STRING(expected, Serial.output.c_str());
  assertEnglishAsciiOutput();
}

void test_pid_proportional_and_output_limit() {
  QiaoBiPIDController pid(2.0f, 0.0f, 0.0f, 0.0f, 3.0f);
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 3.0f, pid(2.0f));
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, -3.0f, pid(-2.0f));
}

void test_pid_trapezoidal_integral_uses_actual_dt() {
  QiaoBiPIDController pid(0.0f, 1.0f, 0.0f, 0.0f, 10.0f);
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.0005f, pid(1.0f));
  advanceUs(2000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.0025f, pid(1.0f));
}

void test_pid_ramp_limits_output_rate() {
  QiaoBiPIDController pid(1.0f, 0.0f, 0.0f, 2.0f, 10.0f);
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.002f, pid(1.0f));
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.004f, pid(1.0f));
}

void test_pid_non_finite_error_resets_to_zero() {
  QiaoBiPIDController pid(1.0f, 1.0f, 0.0f, 0.0f, 10.0f);
  advanceUs(1000);
  pid(1.0f);
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.0f, pid(NAN));
}

void test_lowpass_first_order_response() {
  QiaoBiLowPassFilter filter(0.01f);
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.9090909f, filter(10.0f));
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 1.7355372f, filter(10.0f));
}

void test_lowpass_non_finite_input_resets() {
  QiaoBiLowPassFilter filter(0.01f);
  advanceUs(1000);
  filter(10.0f);
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.0f, filter(INFINITY));
}

void test_svpwm_zero_voltage_has_balanced_duty() {
  float duties[3] = {};
  TEST_ASSERT_TRUE(QB_computeSvpwmDuties(0.0f, 1.0f, 12.6f, duties));
  for (float duty : duties) TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.5f, duty);
}

void test_svpwm_all_angles_stay_in_range() {
  for (int sector = 0; sector < 12; ++sector) {
    float duties[3] = {};
    const float angle = static_cast<float>(sector) * 0.5235987756f;
    TEST_ASSERT_TRUE(QB_computeSvpwmDuties(7.27f, angle, 12.6f, duties));
    for (float duty : duties) {
      TEST_ASSERT_TRUE(std::isfinite(duty));
      TEST_ASSERT_GREATER_OR_EQUAL(0.0f, duty);
      TEST_ASSERT_LESS_OR_EQUAL(1.0f, duty);
    }
  }
}

void test_svpwm_negative_voltage_matches_angle_shift() {
  float positive[3] = {};
  float negative[3] = {};
  float shifted[3] = {};
  const float shifted_angle = 0.7f + 3.14159265359f;
  TEST_ASSERT_TRUE(QB_computeSvpwmDuties(2.0f, 0.7f, 12.6f, positive));
  TEST_ASSERT_TRUE(QB_computeSvpwmDuties(-2.0f, 0.7f, 12.6f, negative));
  TEST_ASSERT_TRUE(QB_computeSvpwmDuties(2.0f, shifted_angle, 12.6f, shifted));
  for (int phase = 0; phase < 3; ++phase) {
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, shifted[phase], negative[phase]);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.0f - positive[phase], negative[phase]);
  }
}

void test_angle_normalization_wraps_negative_values() {
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 5.0f, QB_mathNormalizeAngle(-1.28318530718f));
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 1.0f, QB_mathNormalizeAngle(1.0f + 12.56637061436f));
}

void test_clarke_park_q_axis_values() {
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.57735026919f, QB_mathCalculateIq(1.0f, 0.0f, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, -1.0f, QB_mathCalculateIq(1.0f, 0.0f, 1.57079632679f));
}

void test_angle_wrap_counts_forward_and_reverse_turns() {
  int32_t rotations = 0;
  QB_mathUpdateWrappedAngle(6.2f, 0.1f, rotations);
  TEST_ASSERT_EQUAL_INT32(1, rotations);
  QB_mathUpdateWrappedAngle(0.1f, 6.2f, rotations);
  TEST_ASSERT_EQUAL_INT32(0, rotations);
  QB_mathUpdateWrappedAngle(1.0f, 2.0f, rotations);
  TEST_ASSERT_EQUAL_INT32(0, rotations);
}

void test_velocity_uses_wrapped_turn_delta() {
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 6283.185f, QB_mathCalculateVelocity(1, 1.0f, 0, 1.0f, 1000));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1000.0f, QB_mathCalculateVelocity(0, 1.0f, 0, 0.0f, 0));
}

void test_position_target_preserves_relative_offset_from_accumulated_angle() {
  const float max_offset = 6283.18530718f;
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 29808.553f,
                           QB_mathConstrainPositionTarget(29808.553f, 29807.553111, max_offset));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 6470.374f,
                           QB_mathConstrainPositionTarget(6470.374f, 6469.373939, max_offset));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, -2.0f,
                           QB_mathConstrainPositionTarget(-2.0f, -3.0, max_offset));
}

void test_position_target_clamps_to_current_angle_plus_or_minus_limit() {
  const float max_offset = 6283.18530718f;
  const double current_angle = 29807.553111;
  TEST_ASSERT_FLOAT_WITHIN(0.001f, static_cast<float>(current_angle + max_offset),
                           QB_mathConstrainPositionTarget(40000.0f, current_angle, max_offset));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, static_cast<float>(current_angle - max_offset),
                           QB_mathConstrainPositionTarget(20000.0f, current_angle, max_offset));
}

void test_svpwm_rejects_invalid_inputs() {
  float duties[3] = {};
  TEST_ASSERT_FALSE(QB_computeSvpwmDuties(NAN, 0.0f, 12.6f, duties));
  TEST_ASSERT_FALSE(QB_computeSvpwmDuties(1.0f, INFINITY, 12.6f, duties));
  TEST_ASSERT_FALSE(QB_computeSvpwmDuties(1.0f, 0.0f, 0.0f, duties));
}

void test_get_merge_preserves_pending_nonce_after_bare_get() {
  uint32_t nonce = 0;
  QB_mergeGetNonce(false, 7, nonce);
  TEST_ASSERT_EQUAL_UINT32(7, nonce);
  QB_mergeGetNonce(true, 0, nonce);
  TEST_ASSERT_EQUAL_UINT32(7, nonce);
}

void test_get_merge_preserves_first_nonce_and_upgrades_bare_response() {
  uint32_t nonce = 0;
  QB_mergeGetNonce(true, 0, nonce);
  QB_mergeGetNonce(true, 8, nonce);
  TEST_ASSERT_EQUAL_UINT32(8, nonce);
  QB_mergeGetNonce(true, 9, nonce);
  TEST_ASSERT_EQUAL_UINT32(8, nonce);
}

void test_console_startup_and_help_are_english() {
  Serial.clear();
  QB_printStartupHelp();
  TEST_ASSERT_EQUAL_STRING(
      "READY: a bare number sets the shared target for both motors (A); 0 stops; type HELP for commands.\n"
      "Independent control: M0 <A> / M1 <A>; online tuning: P0 <value> / I0 <value>; use FAULT? to query faults.\n",
      Serial.output.c_str());
  assertEnglishAsciiOutput();

  Serial.clear();
  QB_printConsoleHelp();
  TEST_ASSERT_EQUAL_STRING(
      "Command help (case-insensitive, arguments separated by spaces):\n"
      "  <number> / T <number>       Set targets for both motors using their current modes; default torque units are A; 0 stops\n"
      "  M0 <number> / M1 <number>    Set one motor target: torque A, velocity rad/s, position rad\n"
      "  STOP / M0 0 / M1 0            Stop; position mode holds the current coordinate and removes output without returning to absolute zero\n"
      "  P0/P1, I0/I1, D0/D1, R0/R1 <value>  Current-loop P/I/D/output ramp\n"
      "  VP0/VI0/VD0/VR0/VL0 <value>, AP0/AI0/AD0/AR0/AL0 <value>  M0 velocity/angle loops\n"
      "  VP1/VI1/VD1/VR1/VL1 <value>, AP1/AI1/AD1/AR1/AL1 <value>  M1 velocity/angle loops\n"
      "  LIMIT <A> / VB <V> / OC0|OC1 <A> / MAXVEL0|MAXVEL1 <rad/s|0>\n"
      "  TIMEOUT ON|OFF [ms]      Stop on serial timeout; default OFF, default timeout 500 ms\n"
      "  MODE0|MODE1 TORQUE|VEL|POS|VELPOS   Default TORQUE\n"
      "  STREAM ON|OFF|STD|EXT [loops]      Default STD, default 101 loops\n"
      "  GET [nonce] / PING / FAULT? [nonce] / CLEAR\n"
      "  CAL / ALIGN [0|1|ALL] / ZERO0|ZERO1 (STOP before ZERO)\n"
      "  SAVE/LOAD [CONFIG|ALIGN] / FACTORY (STOP before NVS operations)\n"
      "WARNING: PID changes or enabling protection may affect stability; start with small targets and allow safe mechanical motion.\n",
      Serial.output.c_str());
  assertEnglishAsciiOutput();

  console_state.modes[0] = QIAOBI_CONTROL_VELOCITY;
  console_state.modes[1] = QIAOBI_CONTROL_POSITION;
  Serial.clear();
  QB_printStartupHelp();
  TEST_ASSERT_EQUAL_STRING(
      "READY: a bare number sets targets using each motor's current mode; 0 stops (position mode does not return to zero); type HELP for commands.\n"
      "Current modes: M0=VEL M1=POS; use M0/M1 <target> for independent control.\n",
      Serial.output.c_str());
  assertEnglishAsciiOutput();
}

void test_console_success_responses_are_english() {
  expectConsoleOutput("P0 1.5", "P0 = 1.5\n");
  expectConsoleOutput("STREAM STD 101",
                      "M0_current(A),M1_current(A),M0_accumulated_angle(rad),M0_velocity(rad/s),target_current(A)\nOK\n");
  expectConsoleOutput("TIMEOUT ON 500", "TIMEOUT ON\n");
  expectConsoleOutput("TIMEOUT OFF", "TIMEOUT OFF\n");
  expectConsoleOutput("MODE0 VEL", "OK\n");
  expectConsoleOutput("CLEAR", "CLEAR accepted: alignment will run again\n");
  expectConsoleOutput("CAL", "Current offset calibration complete\n");
  expectConsoleOutput("ALIGN ALL", "Alignment complete\n");
  expectConsoleOutput("ZERO0", "Position zero set\n");
  expectConsoleOutput("SAVE CONFIG", "OK\n");
  expectConsoleOutput("LOAD ALIGN", "OK\n");
  expectConsoleOutput("FACTORY", "NVS cleared and default runtime parameters restored\n");
  expectConsoleOutput("STOP", "M0/M1 stopped (position mode holds current coordinates and removes output)\n");
}

void test_console_error_responses_are_english() {
  console_operation_ok = false;
  expectConsoleOutput("", "ERR empty command; use a bare number to set both motor targets, or type HELP for help\n");
  expectConsoleOutput("   ", "ERR too many arguments; type HELP for help\n");
  expectConsoleOutput(std::string(64, 'X').c_str(), "ERR command too long; type HELP for help\n");
  expectConsoleOutput("P0", "ERR unrecognized command P0; type HELP for help\n");
  expectConsoleOutput("P0 nope", "ERR P0 requires a finite numeric value; type HELP for help\n");
  expectConsoleOutput("P0 nan", "ERR P0 requires a finite numeric value; type HELP for help\n");
  expectConsoleOutput("M0 nan", "ERR target must be a finite number and cannot be set while a fault is latched\n");
  expectConsoleOutput("GET 0", "ERR GET nonce must be a decimal integer with 1 to 10 digits\n");
  expectConsoleOutput("GET 12345678901", "ERR GET nonce must be a decimal integer with 1 to 10 digits\n");
  expectConsoleOutput("GET 1 2", "ERR GET nonce must be a decimal integer with 1 to 10 digits\n");
  expectConsoleOutput("FAULT? 0", "ERR FAULT? nonce must be a decimal integer with 1 to 10 digits\n");
  expectConsoleOutput("FAULT? 12345678901", "ERR FAULT? nonce must be a decimal integer with 1 to 10 digits\n");
  expectConsoleOutput("M0 1", "ERR failed to set target\n");
  expectConsoleOutput("STOP", "ERR stop command failed\n");
  expectConsoleOutput("P0 2", "ERR P0 is outside the safe range or a fault is active\n");
  expectConsoleOutput("LIMIT 1", "ERR value is outside the allowed range, or the overcurrent threshold must be above the target limit\n");
  expectConsoleOutput("TIMEOUT BAD", "ERR TIMEOUT must be followed by ON or OFF\n");
  expectConsoleOutput("TIMEOUT ON nope", "ERR timeout must be an integer number of milliseconds\n");
  expectConsoleOutput("TIMEOUT ON 1", "ERR timeout is outside the allowed range\n");
  expectConsoleOutput("MODE0 BAD", "ERR invalid mode or system not ready\n");
  expectConsoleOutput("STREAM BAD", "ERR STREAM must be followed by ON/OFF/STD/EXT\n");
  expectConsoleOutput("STREAM ON nope", "ERR report interval must be an integer number of loops\n");
  expectConsoleOutput("STREAM ON 0", "ERR report interval is outside the allowed range 1-10000\n");
  expectConsoleOutput("CLEAR", "ERR CLEAR is not allowed in the current state\n");
  expectConsoleOutput("CAL", "ERR stop and clear all faults before calibration\n");
  expectConsoleOutput("ALIGN BAD", "ERR ALIGN must be followed by 0, 1, or ALL\n");
  expectConsoleOutput("ALIGN 0", "ERR alignment failed; motion stopped\n");
  expectConsoleOutput("ZERO0", "ERR STOP and ensure the system is ready before setting zero\n");
  expectConsoleOutput("SAVE BAD", "ERR SAVE/LOAD must be followed by CONFIG, ALIGN, or no argument\n");
  expectConsoleOutput("SAVE CONFIG", "ERR NVS operation failed, data validation failed, or STOP was not issued before the operation\n");
  expectConsoleOutput("FACTORY", "ERR STOP before restoring defaults\n");
  expectConsoleOutput("NOPE", "ERR unrecognized command NOPE; type HELP for help\n");
}

void test_console_target_parsing_and_numeric_formats_are_preserved() {
  expectConsoleOutput("m0 .25", "M0 target 0.2500 A\n");
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.25f, console_targets[0]);

  console_clamped[0] = true;
  expectConsoleOutput("M0 2", "M0 target clamped to 2.0000 A\n");

  console_clamped[0] = false;
  console_clamped[1] = true;
  expectConsoleOutput("T 2", "M0 target 2.0000 A\nM1 target clamped to 2.0000 A\n");

  console_targets[0] = console_targets[1] = 0.0f;
  console_clamped[0] = console_clamped[1] = false;
  expectConsoleOutput(".25", "0.25\n");
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.25f, console_targets[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.25f, console_targets[1]);
}

void test_console_nonce_merge_and_status_keys_are_preserved() {
  Serial.clear();
  QB_handleCommand("GET 9");
  TEST_ASSERT_EQUAL_STRING("", Serial.output.c_str());
  QB_handleCommand("GET");
  QB_flushPendingGet();
  TEST_ASSERT_EQUAL_STRING(
      "GET 9\n"
      "VBUS=12.6000 V VB=12.6000 V TARGET_LIMIT=0.5000 A TIMEOUT=OFF/500 ms\n"
      "M0 TARGET=0.00000 A MODE=TORQUE ACTIVE=0 OC=1.5000 A MAXVEL=OFF\n"
      "M0 CURRENT P=5 I=200 D=0 RAMP=1e+05 LIMIT=7.27\n"
      "M0 VELOCITY P=0.15 I=1 D=0 RAMP=1e+05 LIMIT=0.5\n"
      "M0 ANGLE P=2 I=0 D=0 RAMP=1e+05 LIMIT=100\n"
      "M1 TARGET=0.00000 A MODE=TORQUE ACTIVE=0 OC=1.5000 A MAXVEL=OFF\n"
      "M1 CURRENT P=5 I=200 D=0 RAMP=1e+05 LIMIT=7.27\n"
      "M1 VELOCITY P=0.15 I=1 D=0 RAMP=1e+05 LIMIT=0.5\n"
      "M1 ANGLE P=2 I=0 D=0 RAMP=1e+05 LIMIT=100\n"
      "READY=1 ENABLED=1 FAULTED=0 REASON=\n"
      "STREAM=ON FORMAT=STD INTERVAL=100 loops CYCLE(max/avg)=1200/1000 us OVERRUN=2\n",
      Serial.output.c_str());
  assertEnglishAsciiOutput();

  Serial.clear();
  QB_flushPendingGet();
  TEST_ASSERT_EQUAL_STRING("", Serial.output.c_str());
}

void test_console_telemetry_headers_preserve_csv_column_counts() {
  Serial.clear();
  QB_printTelemetryHeader();
  TEST_ASSERT_EQUAL_STRING(
      "M0_current(A),M1_current(A),M0_accumulated_angle(rad),M0_velocity(rad/s),target_current(A)\n",
      Serial.output.c_str());
  TEST_ASSERT_EQUAL_UINT(4, static_cast<unsigned>(std::count(Serial.output.begin(), Serial.output.end(), ',')));
  assertEnglishAsciiOutput();

  console_state.modes[0] = QIAOBI_CONTROL_VELOCITY;
  Serial.clear();
  QB_printTelemetryHeader();
  TEST_ASSERT_EQUAL_STRING(
      "M0_current(A),M1_current(A),M0_accumulated_angle(rad),M0_velocity(rad/s),M0_target(rad/s)\n",
      Serial.output.c_str());
  TEST_ASSERT_EQUAL_UINT(4, static_cast<unsigned>(std::count(Serial.output.begin(), Serial.output.end(), ',')));
  assertEnglishAsciiOutput();

  console_state.extended_stream = true;
  Serial.clear();
  QB_printTelemetryHeader();
  TEST_ASSERT_EQUAL_STRING(
      "timestamp_ms,M0_Iq_A,M1_Iq_A,M0_angle_rad,M0_velocity_rad_s,M0_target(rad/s),M1_angle_rad,M1_velocity_rad_s,M1_target(A),fault\n",
      Serial.output.c_str());
  TEST_ASSERT_EQUAL_UINT(9, static_cast<unsigned>(std::count(Serial.output.begin(), Serial.output.end(), ',')));
  assertEnglishAsciiOutput();
}

void test_console_fault_status_and_recovery_guidance_are_english() {
  console_faulted = true;
  console_state.fault_reason = "M0 software overcurrent protection";
  console_state.recovery_guide = "STOP/power off first; check the OC threshold";
  expectConsoleOutput("FAULT? 42",
                      "FAULT? 42 FAULTED=1 REASON=M0 software overcurrent protection GUIDE=STOP/power off first; check the OC threshold\n");
  expectConsoleOutput("0.1", "ERR target command rejected while a fault is latched; use FAULT? for the reason\n");
  expectConsoleOutput("T 0.1", "ERR target must be a finite number and cannot be set while a fault is latched\n");

  Serial.clear();
  QB_reportFaultIfDue();
  TEST_ASSERT_EQUAL_STRING(
      "Fault latched: M0 software overcurrent protection\n"
      "Recovery guide: STOP/power off first; check the OC threshold\n",
      Serial.output.c_str());
  assertEnglishAsciiOutput();
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_pid_proportional_and_output_limit);
  RUN_TEST(test_pid_trapezoidal_integral_uses_actual_dt);
  RUN_TEST(test_pid_ramp_limits_output_rate);
  RUN_TEST(test_pid_non_finite_error_resets_to_zero);
  RUN_TEST(test_lowpass_first_order_response);
  RUN_TEST(test_lowpass_non_finite_input_resets);
  RUN_TEST(test_svpwm_zero_voltage_has_balanced_duty);
  RUN_TEST(test_svpwm_all_angles_stay_in_range);
  RUN_TEST(test_svpwm_negative_voltage_matches_angle_shift);
  RUN_TEST(test_angle_normalization_wraps_negative_values);
  RUN_TEST(test_clarke_park_q_axis_values);
  RUN_TEST(test_angle_wrap_counts_forward_and_reverse_turns);
  RUN_TEST(test_velocity_uses_wrapped_turn_delta);
  RUN_TEST(test_position_target_preserves_relative_offset_from_accumulated_angle);
  RUN_TEST(test_position_target_clamps_to_current_angle_plus_or_minus_limit);
  RUN_TEST(test_svpwm_rejects_invalid_inputs);
  RUN_TEST(test_get_merge_preserves_pending_nonce_after_bare_get);
  RUN_TEST(test_get_merge_preserves_first_nonce_and_upgrades_bare_response);
  RUN_TEST(test_console_startup_and_help_are_english);
  RUN_TEST(test_console_success_responses_are_english);
  RUN_TEST(test_console_error_responses_are_english);
  RUN_TEST(test_console_target_parsing_and_numeric_formats_are_preserved);
  RUN_TEST(test_console_nonce_merge_and_status_keys_are_preserved);
  RUN_TEST(test_console_telemetry_headers_preserve_csv_column_counts);
  RUN_TEST(test_console_fault_status_and_recovery_guidance_are_english);
  return UNITY_END();
}
