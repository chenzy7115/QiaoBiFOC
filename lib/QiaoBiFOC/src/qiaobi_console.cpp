/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
// GNU General Public License：串口控制台实现，兼容原裸浮点数目标协议。
#include "qiaobi_console.h"
#include "qiaobi_config.h"
#include "qiaobi_get_merge.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
uint8_t qbSplitTokens(char* text, char* tokens[], uint8_t capacity) {
  uint8_t count = 0;
  char* context = nullptr;
  for (char* token = strtok_r(text, " \t\r", &context); token != nullptr;
       token = strtok_r(nullptr, " \t\r", &context)) {
    if (count == capacity) return capacity + 1;
    for (char* p = token; *p != '\0'; ++p) {
      if (*p >= 'a' && *p <= 'z') *p = static_cast<char>(*p - 'a' + 'A');
    }
    tokens[count++] = token;
  }
  return count;
}

bool qbParseFloatToken(const char* text, float& value) {
  if (text == nullptr || *text == '\0') return false;
  char* end = nullptr;
  value = strtof(text, &end);
  return end != text && *end == '\0' && isfinite(value);
}

bool qbParseIntegerToken(const char* text, long& value) {
  if (text == nullptr || *text == '\0') return false;
  char* end = nullptr;
  value = strtol(text, &end, 10);
  return end != text && *end == '\0';
}

bool qbParseNonce(const char* text, uint32_t& value) {
  if (text == nullptr || *text < '1' || *text > '9' || strlen(text) > 10) return false;
  for (const char* p = text; *p != '\0'; ++p) {
    if (*p < '0' || *p > '9') return false;
  }
  char* end = nullptr;
  const unsigned long parsed = strtoul(text, &end, 10);
  if (end == text || *end != '\0' || parsed > 4294967295UL) return false;
  value = static_cast<uint32_t>(parsed);
  return true;
}

const char* qbTargetUnit(QiaoBiControlMode mode) {
  return mode == QIAOBI_CONTROL_TORQUE ? "A" : (mode == QIAOBI_CONTROL_VELOCITY ? "rad/s" : "rad");
}

void qbPrintTargetResponse(int motor, float applied, bool clamped) {
  const char* unit = qbTargetUnit(QB_runtimeSnapshot().modes[motor]);
  if (clamped) {
    Serial.printf("M%d target clamped to %.4f %s\n", motor, applied, unit);
  } else {
    Serial.printf("M%d target %.4f %s\n", motor, applied, unit);
  }
}

void qbPrintPid(int motor, const char* name, const QiaoBiPidSnapshot& pid) {
  Serial.printf("M%d %s P=%.5g I=%.5g D=%.5g RAMP=%.5g LIMIT=%.5g\n",
                motor, name, pid.p, pid.i, pid.d, pid.ramp, pid.limit);
}

const char* qbModeName(QiaoBiControlMode mode) {
  switch (mode) {
    case QIAOBI_CONTROL_VELOCITY: return "VEL";
    case QIAOBI_CONTROL_POSITION: return "POS";
    case QIAOBI_CONTROL_VELOCITY_POSITION: return "VELPOS";
    default: return "TORQUE";
  }
}

void qbPrintGet(const QiaoBiRuntimeSnapshot& state) {
  if (!isfinite(state.vbus)) {
    Serial.printf("VBUS=NA V VB=%.4f V TARGET_LIMIT=%.4f A TIMEOUT=%s/%lu ms\n",
                  state.configured_voltage, state.target_limit,
                  state.timeout_enabled ? "ON" : "OFF",
                  static_cast<unsigned long>(state.timeout_ms));
  } else {
    Serial.printf("VBUS=%.4f V VB=%.4f V TARGET_LIMIT=%.4f A TIMEOUT=%s/%lu ms\n",
                  state.vbus, state.configured_voltage, state.target_limit,
                  state.timeout_enabled ? "ON" : "OFF",
                  static_cast<unsigned long>(state.timeout_ms));
  }
  for (int motor = 0; motor < 2; ++motor) {
    Serial.printf("M%d TARGET=%.5f %s MODE=%s ACTIVE=%s OC=%.4f A MAXVEL=%s",
                  motor, state.targets[motor], qbTargetUnit(state.modes[motor]),
                  qbModeName(state.modes[motor]), state.target_active[motor] ? "1" : "0",
                  state.over_current_limit[motor],
                  state.max_velocity[motor] > 0.0f ? "" : "OFF");
    if (state.max_velocity[motor] > 0.0f) {
      Serial.printf("%.4f rad/s", state.max_velocity[motor]);
    }
    Serial.println();
    qbPrintPid(motor, "CURRENT", state.current_pid[motor]);
    qbPrintPid(motor, "VELOCITY", state.velocity_pid[motor]);
    qbPrintPid(motor, "ANGLE", state.angle_pid[motor]);
  }
  Serial.printf("READY=%s ENABLED=%s FAULTED=%s REASON=%s\n",
                state.ready ? "1" : "0", state.enabled ? "1" : "0",
                state.faulted ? "1" : "0", state.fault_reason);
  Serial.printf("STREAM=%s FORMAT=%s INTERVAL=%lu loops CYCLE(max/avg)=%lu/%lu us OVERRUN=%lu\n",
                state.stream_enabled ? "ON" : "OFF", state.extended_stream ? "EXT" : "STD",
                static_cast<unsigned long>(state.report_interval_loops),
                static_cast<unsigned long>(state.cycle_max_us),
                static_cast<unsigned long>(state.cycle_average_us),
                static_cast<unsigned long>(state.cycle_overruns));
}

bool qbParseMotor(const char* token, int& motor) {
  if (strcmp(token, "0") == 0) {
    motor = 0;
    return true;
  }
  if (strcmp(token, "1") == 0) {
    motor = 1;
    return true;
  }
  return false;
}
}  // namespace

// GET 应答合并标志：一轮循环内多条 GET 只触发一次完整状态打印。
static bool g_get_response_pending = false;
static uint32_t g_get_response_nonce = 0;

void QB_flushPendingGet() {
  if (!g_get_response_pending) return;
  g_get_response_pending = false;
  const uint32_t nonce = g_get_response_nonce;
  g_get_response_nonce = 0;
  if (nonce != 0) Serial.printf("GET %lu\n", static_cast<unsigned long>(nonce));
  qbPrintGet(QB_runtimeSnapshot());
}

void QB_printStartupHelp() {
  const QiaoBiRuntimeSnapshot state = QB_runtimeSnapshot();
  if (state.modes[0] == QIAOBI_CONTROL_TORQUE && state.modes[1] == QIAOBI_CONTROL_TORQUE) {
    Serial.println("READY: a bare number sets the shared target for both motors (A); 0 stops; type HELP for commands.");
    Serial.println("Independent control: M0 <A> / M1 <A>; online tuning: P0 <value> / I0 <value>; use FAULT? to query faults.");
    return;
  }
  Serial.println("READY: a bare number sets targets using each motor's current mode; 0 stops (position mode does not return to zero); type HELP for commands.");
  Serial.printf("Current modes: M0=%s M1=%s; use M0/M1 <target> for independent control.\n",
                qbModeName(state.modes[0]), qbModeName(state.modes[1]));
}

void QB_printConsoleHelp() {
  Serial.println("Command help (case-insensitive, arguments separated by spaces):");
  Serial.println("  <number> / T <number>       Set targets for both motors using their current modes; default torque units are A; 0 stops");
  Serial.println("  M0 <number> / M1 <number>    Set one motor target: torque A, velocity rad/s, position rad");
  Serial.println("  STOP / M0 0 / M1 0            Stop; position mode holds the current coordinate and removes output without returning to absolute zero");
  Serial.println("  P0/P1, I0/I1, D0/D1, R0/R1 <value>  Current-loop P/I/D/output ramp");
  Serial.println("  VP0/VI0/VD0/VR0/VL0 <value>, AP0/AI0/AD0/AR0/AL0 <value>  M0 velocity/angle loops");
  Serial.println("  VP1/VI1/VD1/VR1/VL1 <value>, AP1/AI1/AD1/AR1/AL1 <value>  M1 velocity/angle loops");
  Serial.println("  LIMIT <A> / VB <V> / OC0|OC1 <A> / MAXVEL0|MAXVEL1 <rad/s|0>");
  Serial.println("  TIMEOUT ON|OFF [ms]      Stop on serial timeout; default OFF, default timeout 500 ms");
  Serial.println("  MODE0|MODE1 TORQUE|VEL|POS|VELPOS   Default TORQUE");
  Serial.println("  STREAM ON|OFF|STD|EXT [loops]      Default STD, default 101 loops");
  Serial.println("  GET [nonce] / PING / FAULT? [nonce] / CLEAR");
  Serial.println("  CAL / ALIGN [0|1|ALL] / ZERO0|ZERO1 (STOP before ZERO)");
  Serial.println("  SAVE/LOAD [CONFIG|ALIGN] / FACTORY (STOP before NVS operations)");
  Serial.println("WARNING: PID changes or enabling protection may affect stability; start with small targets and allow safe mechanical motion.");
}

void QB_reportFaultIfDue() {
  const QiaoBiRuntimeSnapshot state = QB_runtimeSnapshot();
  static uint32_t last_report_ms = 0;
  if (!state.faulted) {
    last_report_ms = millis();
    return;
  }
  const uint32_t now = millis();
  if (last_report_ms == 0 || static_cast<uint32_t>(now - last_report_ms) >=
                                qiaobi_config::kFaultReportIntervalMs) {
    Serial.printf("Fault latched: %s\nRecovery guide: %s\n", state.fault_reason,
                  state.recovery_guide);
    last_report_ms = now;
  }
}

void QB_printTelemetryHeader() {
  const QiaoBiRuntimeSnapshot state = QB_runtimeSnapshot();
  if (state.extended_stream) {
    Serial.print("timestamp_ms,M0_Iq_A,M1_Iq_A,M0_angle_rad,M0_velocity_rad_s,M0_target(");
    Serial.print(qbTargetUnit(state.modes[0]));
    Serial.print("),M1_angle_rad,M1_velocity_rad_s,M1_target(");
    Serial.print(qbTargetUnit(state.modes[1]));
    Serial.println("),fault");
  } else if (state.modes[0] == QIAOBI_CONTROL_TORQUE) {
    Serial.println("M0_current(A),M1_current(A),M0_accumulated_angle(rad),M0_velocity(rad/s),target_current(A)");
  } else {
    Serial.printf("M0_current(A),M1_current(A),M0_accumulated_angle(rad),M0_velocity(rad/s),M0_target(%s)\n",
                  qbTargetUnit(state.modes[0]));
  }
}

void QB_handleCommand(const char* command) {
  if (command == nullptr || *command == '\0') {
    Serial.println("ERR empty command; use a bare number to set both motor targets, or type HELP for help");
    return;
  }

  char copy[qiaobi_config::kSerialCommandBufferSize];
  const size_t length = strlen(command);
  if (length >= sizeof(copy)) {
    Serial.println("ERR command too long; type HELP for help");
    return;
  }
  QB_noteCommand();
  memcpy(copy, command, length + 1);
  char* tokens[6] = {nullptr};
  const uint8_t token_count = qbSplitTokens(copy, tokens, 6);
  auto applyTarget = [](int motor, float target, bool* clamped) {
    if (target == 0.0f) {
      if (clamped != nullptr) *clamped = false;
      return QB_stopMotor(motor);
    }
    return QB_setTarget(motor, target, clamped);
  };

  // 完全保留源例程：裸浮点数同时作为 M0/M1 的电流目标。
  float numeric = 0.0f;
  if (token_count == 1 && qbParseFloatToken(tokens[0], numeric)) {
    if (QB_isFaulted()) {
      Serial.println("ERR target command rejected while a fault is latched; use FAULT? for the reason");
      return;
    }
    bool clamped0 = false;
    bool clamped1 = false;
    const bool ok0 = applyTarget(0, numeric, &clamped0);
    const bool ok1 = applyTarget(1, numeric, &clamped1);
    if (!ok0 || !ok1) {
      Serial.println("ERR failed to set target");
      return;
    }
    if (!clamped0) Serial.println(QB_getTarget(0));
    else qbPrintTargetResponse(0, QB_getTarget(0), true);
    if (!clamped1) return;  // 默认路径仍只回显一次目标数值。
    qbPrintTargetResponse(1, QB_getTarget(1), true);
    return;
  }

  if (token_count == 0 || token_count > 6) {
    Serial.println("ERR too many arguments; type HELP for help");
    return;
  }
  const char* name = tokens[0];
  auto requireValue = [&]() -> float {
    float value = 0.0f;
    if (token_count != 2 || !qbParseFloatToken(tokens[1], value)) {
      Serial.printf("ERR %s requires a finite numeric value; type HELP for help\n", name);
      return NAN;
    }
    return value;
  };

  if (strcmp(name, "HELP") == 0) {
    QB_printConsoleHelp();
  } else if (strcmp(name, "GET") == 0) {
    uint32_t incoming_nonce = 0;
    if (token_count == 2) {
      if (!qbParseNonce(tokens[1], incoming_nonce)) {
        Serial.println("ERR GET nonce must be a decimal integer with 1 to 10 digits");
        return;
      }
    } else if (token_count != 1) {
      Serial.println("ERR GET nonce must be a decimal integer with 1 to 10 digits");
      return;
    }
    QB_mergeGetNonce(g_get_response_pending, incoming_nonce, g_get_response_nonce);
    // 同一轮循环内可能积压多条 GET；只输出一次，并保留首个待确认 nonce。
    g_get_response_pending = true;
  } else if (strcmp(name, "PING") == 0 && token_count == 1) {
    // 静默保活：仅重置固件失联计时，不在控制循环里打印，避免串口阻塞。
  } else if (strcmp(name, "FAULT?") == 0) {
    if (token_count != 1 && token_count != 2) {
      Serial.println("ERR FAULT? nonce must be a decimal integer with 1 to 10 digits");
      return;
    }
    uint32_t nonce = 0;
    if (token_count == 2 && !qbParseNonce(tokens[1], nonce)) {
      Serial.println("ERR FAULT? nonce must be a decimal integer with 1 to 10 digits");
      return;
    }
    const QiaoBiRuntimeSnapshot state = QB_runtimeSnapshot();
    if (nonce != 0) {
      Serial.printf("FAULT? %lu FAULTED=%s REASON=%s GUIDE=%s\n",
                    static_cast<unsigned long>(nonce), state.faulted ? "1" : "0",
                    state.fault_reason, state.recovery_guide);
    } else {
      Serial.printf("FAULTED=%s REASON=%s GUIDE=%s\n", state.faulted ? "1" : "0",
                    state.fault_reason, state.recovery_guide);
    }
  } else if (strcmp(name, "STOP") == 0 && token_count == 1) {
    const bool ok = QB_stopMotor(0) && QB_stopMotor(1);
    Serial.println(ok ? "M0/M1 stopped (position mode holds current coordinates and removes output)"
                      : "ERR stop command failed");
  } else if ((strcmp(name, "M0") == 0 || strcmp(name, "M1") == 0 ||
              strcmp(name, "T") == 0) && token_count == 2) {
    float target = NAN;
    if (!qbParseFloatToken(tokens[1], target) || QB_isFaulted()) {
      Serial.println("ERR target must be a finite number and cannot be set while a fault is latched");
      return;
    }
    bool clamped0 = false;
    bool clamped1 = false;
    bool ok = true;
    if (strcmp(name, "M0") == 0) ok = applyTarget(0, target, &clamped0);
    if (strcmp(name, "M1") == 0) ok = applyTarget(1, target, &clamped1);
    if (strcmp(name, "T") == 0) {
      ok = applyTarget(0, target, &clamped0) && applyTarget(1, target, &clamped1);
    }
    if (!ok) {
      Serial.println("ERR failed to set target");
      return;
    }
    if (strcmp(name, "M0") == 0) qbPrintTargetResponse(0, QB_getTarget(0), clamped0);
    if (strcmp(name, "M1") == 0) qbPrintTargetResponse(1, QB_getTarget(1), clamped1);
    if (strcmp(name, "T") == 0) {
      qbPrintTargetResponse(0, QB_getTarget(0), clamped0);
      if (clamped1) qbPrintTargetResponse(1, QB_getTarget(1), true);
    }
  } else if (token_count == 2 &&
             (strcmp(name, "P0") == 0 || strcmp(name, "I0") == 0 ||
              strcmp(name, "D0") == 0 || strcmp(name, "R0") == 0 ||
              strcmp(name, "P1") == 0 || strcmp(name, "I1") == 0 ||
              strcmp(name, "D1") == 0 || strcmp(name, "R1") == 0 ||
              strcmp(name, "VP0") == 0 || strcmp(name, "VI0") == 0 ||
              strcmp(name, "VD0") == 0 || strcmp(name, "VR0") == 0 ||
              strcmp(name, "VL0") == 0 || strcmp(name, "AP0") == 0 ||
              strcmp(name, "AI0") == 0 || strcmp(name, "AD0") == 0 ||
              strcmp(name, "AR0") == 0 || strcmp(name, "AL0") == 0 ||
              strcmp(name, "VP1") == 0 || strcmp(name, "VI1") == 0 ||
              strcmp(name, "VD1") == 0 || strcmp(name, "VR1") == 0 ||
              strcmp(name, "VL1") == 0 || strcmp(name, "AP1") == 0 ||
              strcmp(name, "AI1") == 0 || strcmp(name, "AD1") == 0 ||
              strcmp(name, "AR1") == 0 || strcmp(name, "AL1") == 0)) {
    const float value = requireValue();
    if (!isfinite(value) || QB_isFaulted()) return;
    const int motor = name[strlen(name) - 1] == '0' ? 0 : 1;
    const int loop = name[0] == 'P' || name[0] == 'I' || name[0] == 'D' || name[0] == 'R' ? 0
                     : (name[0] == 'V' ? 1 : 2);
    const char field = loop == 0 ? name[0] : name[1];
    if (!QB_setRuntimePid(motor, loop, field, value)) {
      Serial.printf("ERR %s is outside the safe range or a fault is active\n", name);
      return;
    }
    Serial.printf("%s = %.6g\n", name, value);
  } else if (strcmp(name, "LIMIT") == 0 || strcmp(name, "VB") == 0 ||
             strcmp(name, "OC0") == 0 || strcmp(name, "OC1") == 0 ||
             strcmp(name, "MAXVEL0") == 0 || strcmp(name, "MAXVEL1") == 0) {
    const float value = requireValue();
    if (!isfinite(value)) return;
    bool ok = false;
    if (strcmp(name, "LIMIT") == 0) ok = QB_setTargetLimit(value);
    if (strcmp(name, "VB") == 0) ok = QB_setRuntimeVoltage(value);
    if (strcmp(name, "OC0") == 0) ok = QB_setOverCurrentLimit(0, value);
    if (strcmp(name, "OC1") == 0) ok = QB_setOverCurrentLimit(1, value);
    if (strcmp(name, "MAXVEL0") == 0) ok = QB_setMaxVelocity(0, value);
    if (strcmp(name, "MAXVEL1") == 0) ok = QB_setMaxVelocity(1, value);
    Serial.println(ok ? "OK" : "ERR value is outside the allowed range, or the overcurrent threshold must be above the target limit");
  } else if (strcmp(name, "TIMEOUT") == 0 && (token_count == 2 || token_count == 3)) {
    bool enabled = false;
    if (strcmp(tokens[1], "ON") == 0) enabled = true;
    else if (strcmp(tokens[1], "OFF") != 0) {
      Serial.println("ERR TIMEOUT must be followed by ON or OFF");
      return;
    }
    uint32_t timeout_ms = qiaobi_config::kSerialCommandTimeoutMs;
    if (token_count == 3) {
      long parsed = 0;
      if (!qbParseIntegerToken(tokens[2], parsed)) {
        Serial.println("ERR timeout must be an integer number of milliseconds");
        return;
      }
      timeout_ms = static_cast<uint32_t>(parsed);
    }
    Serial.println(QB_setTimeout(enabled, timeout_ms)
                       ? (enabled ? "TIMEOUT ON" : "TIMEOUT OFF")
                       : "ERR timeout is outside the allowed range");
  } else if ((strcmp(name, "MODE0") == 0 || strcmp(name, "MODE1") == 0) && token_count == 2) {
    const int motor = strcmp(name, "MODE0") == 0 ? 0 : 1;
    QiaoBiControlMode mode = QIAOBI_CONTROL_TORQUE;
    bool valid = true;
    if (strcmp(tokens[1], "TORQUE") == 0) mode = QIAOBI_CONTROL_TORQUE;
    else if (strcmp(tokens[1], "VEL") == 0) mode = QIAOBI_CONTROL_VELOCITY;
    else if (strcmp(tokens[1], "POS") == 0) mode = QIAOBI_CONTROL_POSITION;
    else if (strcmp(tokens[1], "VELPOS") == 0) mode = QIAOBI_CONTROL_VELOCITY_POSITION;
    else valid = false;
    Serial.println(valid && QB_setControlMode(motor, mode) ? "OK" : "ERR invalid mode or system not ready");
  } else if (strcmp(name, "STREAM") == 0 && (token_count == 2 || token_count == 3)) {
    bool enabled = true;
    bool extended = QB_runtimeSnapshot().extended_stream;
    if (strcmp(tokens[1], "OFF") == 0) enabled = false;
    else if (strcmp(tokens[1], "ON") != 0 && strcmp(tokens[1], "STD") != 0 &&
             strcmp(tokens[1], "EXT") != 0) {
      Serial.println("ERR STREAM must be followed by ON/OFF/STD/EXT");
      return;
    }
    if (strcmp(tokens[1], "EXT") == 0) extended = true;
    if (strcmp(tokens[1], "STD") == 0) extended = false;
    uint32_t loops = qiaobi_config::kSerialReportIntervalLoops;
    if (token_count == 3) {
      long parsed = 0;
      if (!qbParseIntegerToken(tokens[2], parsed)) {
        Serial.println("ERR report interval must be an integer number of loops");
        return;
      }
      loops = static_cast<uint32_t>(parsed);
    }
    if (!QB_setReportConfig(enabled, extended, loops)) {
      Serial.println("ERR report interval is outside the allowed range 1-10000");
      return;
    }
    if (enabled) QB_printTelemetryHeader();
    Serial.println("OK");
  } else if (strcmp(name, "CLEAR") == 0 && token_count == 1) {
    Serial.println(QB_requestClearFault() ? "CLEAR accepted: alignment will run again" : "ERR CLEAR is not allowed in the current state");
  } else if (strcmp(name, "CAL") == 0 && token_count == 1) {
    Serial.println(QB_calibrateCurrentOffsets() ? "Current offset calibration complete" : "ERR stop and clear all faults before calibration");
  } else if (strcmp(name, "ALIGN") == 0 && token_count <= 2) {
    int motor = 2;
    if (token_count == 2) {
      if (strcmp(tokens[1], "ALL") == 0) motor = 2;
      else if (!qbParseMotor(tokens[1], motor)) {
        Serial.println("ERR ALIGN must be followed by 0, 1, or ALL");
        return;
      }
    }
    Serial.println(QB_alignRuntime(motor) ? "Alignment complete" : "ERR alignment failed; motion stopped");
  } else if ((strcmp(name, "ZERO0") == 0 || strcmp(name, "ZERO1") == 0) && token_count == 1) {
    Serial.println(QB_zeroPosition(strcmp(name, "ZERO0") == 0 ? 0 : 1)
                       ? "Position zero set"
                       : "ERR STOP and ensure the system is ready before setting zero");
  } else if ((strcmp(name, "SAVE") == 0 || strcmp(name, "LOAD") == 0) && token_count <= 2) {
    const bool save = strcmp(name, "SAVE") == 0;
    bool alignment = false;
    bool config = false;
    if (token_count == 1) config = alignment = true;
    else if (strcmp(tokens[1], "CONFIG") == 0) config = true;
    else if (strcmp(tokens[1], "ALIGN") == 0) alignment = true;
    else {
      Serial.println("ERR SAVE/LOAD must be followed by CONFIG, ALIGN, or no argument");
      return;
    }
    bool ok = true;
    if (save && config) ok = QB_saveConfig();
    if (save && alignment) ok = QB_saveAlignment() && ok;
    if (!save && config) ok = QB_loadConfig();
    if (!save && alignment) ok = QB_loadAlignment();
    Serial.println(ok ? "OK" : "ERR NVS operation failed, data validation failed, or STOP was not issued before the operation");
  } else if (strcmp(name, "FACTORY") == 0 && token_count == 1) {
    Serial.println(QB_factoryReset() ? "NVS cleared and default runtime parameters restored" : "ERR STOP before restoring defaults");
  } else {
    Serial.printf("ERR unrecognized command %s; type HELP for help\n", name);
  }
}
