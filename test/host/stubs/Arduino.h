#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdarg.h>
#include <vector>
#include <functional>
#define OUTPUT 1
#define LOW 0
#define HIGH 1
inline uint32_t millis() { return 100000; }
inline void delay(uint32_t) {}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
class Stream {
public:
    std::vector<uint8_t> rx, tx;
    size_t rxpos = 0;
    std::function<void(const std::vector<uint8_t>&)> onFrame;   // called with each complete request
    size_t write(const uint8_t *d, size_t n) { for (size_t i = 0; i < n; i++) write(d[i]); return n; }
    size_t write(uint8_t b) { tx.push_back(b); if (b == 0x77 && tx.size() >= 7 && onFrame) { auto f = tx; tx.clear(); onFrame(f); } return 1; }
    void flush() {}
    size_t readBytes(uint8_t *d, size_t n) { size_t k = 0; while (k < n && rxpos < rx.size()) d[k++] = rx[rxpos++]; return k; }
};
struct SerialStub { void printf(const char *f, ...) { va_list a; va_start(a, f); vprintf(f, a); va_end(a); } void println() { puts(""); } };
static SerialStub Serial;
