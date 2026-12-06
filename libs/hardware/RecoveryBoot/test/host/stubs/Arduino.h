#pragma once
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>

inline void delay(unsigned long) {}
inline unsigned long millis() { return 0; }

struct FakeSerial {
  explicit operator bool() const { return false; }
  int printf(const char*, ...) { return 0; }
};
inline FakeSerial Serial;

class String : public std::string {
 public:
  String(const char* s) : std::string(s) {}
  String(const std::string& s) : std::string(s) {}
};
inline String operator+(const String& a, const char* b) { return String(static_cast<const std::string&>(a) + b); }
