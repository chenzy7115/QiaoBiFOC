#pragma once

#include "qiaobi_native_test.h"

#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#define HIGH 1
#define LOW 0

using std::isfinite;

inline unsigned long millis() { return qb_test_micros() / 1000UL; }

class QbTestSerial {
 public:
  std::string output;

  void clear() { output.clear(); }

  size_t print(const char* text) {
    output += text;
    return strlen(text);
  }

  size_t print(float value) {
    char buffer[64];
    const int length = snprintf(buffer, sizeof(buffer), "%.2f", static_cast<double>(value));
    output.append(buffer, static_cast<size_t>(length));
    return static_cast<size_t>(length);
  }

  size_t println(const char* text) {
    output += text;
    output += '\n';
    return strlen(text) + 1;
  }

  size_t println(float value) {
    const size_t length = print(value);
    output += '\n';
    return length + 1;
  }

  size_t println() {
    output += '\n';
    return 1;
  }

  int printf(const char* format, ...) {
    char buffer[1024];
    va_list args;
    va_start(args, format);
    const int length = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    if (length <= 0) return length;
    const size_t count = static_cast<size_t>(length) < sizeof(buffer)
                             ? static_cast<size_t>(length)
                             : sizeof(buffer) - 1;
    output.append(buffer, count);
    return static_cast<int>(count);
  }

  size_t write(const uint8_t* buffer, size_t count) {
    output.append(reinterpret_cast<const char*>(buffer), count);
    return count;
  }

  void begin(unsigned long) {}
  void setTxBufferSize(int) {}
};

extern QbTestSerial Serial;
