#pragma once
// Minimal stand-ins for the Pico SDK so the header-only drivers run on a PC.
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <deque>
#include <vector>
#include <functional>
typedef unsigned int uint;

// ---- time ----
inline uint64_t g_now_us = 0;
inline uint64_t time_us_64() { return g_now_us; }
inline void sleep_ms(uint32_t ms) { g_now_us += (uint64_t)ms * 1000; }
inline void busy_wait_us_32(uint32_t us) { g_now_us += us; }
inline void tight_loop_contents() {}

// ---- errors / stdio ----
#define PICO_OK 0
#define PICO_ERROR_TIMEOUT (-1)
#define PICO_ERROR_GENERIC (-2)
inline std::deque<int> g_stdin;
inline int getchar_timeout_us(uint32_t) { if (g_stdin.empty()) return PICO_ERROR_TIMEOUT; int c = g_stdin.front(); g_stdin.pop_front(); return c; }

// ---- i2c ----
struct i2c_inst_t { int id; };
inline i2c_inst_t g_i2c0{0}, g_i2c1{1};
#define i2c0 (&g_i2c0)
#define i2c1 (&g_i2c1)
struct FakeI2C {
    std::vector<std::vector<uint8_t>> writes;   // every write
    bool ack_write = true;
    int read_result = -999;                     // -999: return full length
    std::vector<uint8_t> next_read;
};
inline FakeI2C g_fi2c;
inline int i2c_write_timeout_us(i2c_inst_t*, uint8_t, const uint8_t* src, size_t len, bool, uint) {
    if (!g_fi2c.ack_write) return PICO_ERROR_GENERIC;
    g_fi2c.writes.emplace_back(src, src + len); return (int)len;
}
inline int i2c_read_timeout_us(i2c_inst_t*, uint8_t, uint8_t* dst, size_t len, bool, uint) {
    if (g_fi2c.read_result != -999 && g_fi2c.read_result < 0) return g_fi2c.read_result;
    size_t n = g_fi2c.next_read.size() < len ? g_fi2c.next_read.size() : len;
    memcpy(dst, g_fi2c.next_read.data(), n);
    return g_fi2c.read_result == -999 ? (int)len : g_fi2c.read_result;
}

// ---- gpio / sync ----
#define GPIO_OUT 1
#define GPIO_IN 0
inline void gpio_init(uint) {}
inline void gpio_pull_up(uint) {}
inline void gpio_put(uint, bool) {}
inline void gpio_set_dir(uint, bool) {}
inline bool gpio_get(uint) { return true; }
inline uint32_t save_and_disable_interrupts() { return 0; }
inline void restore_interrupts(uint32_t) {}

// ---- adc ----
#define ADC_BASE_PIN 26u
#define NUM_ADC_CHANNELS 5u
inline int g_adc_selected = -1; inline uint16_t g_adc_value = 0; inline int g_adc_inits = 0;
inline void adc_init() { g_adc_inits++; }
inline void adc_gpio_init(uint) {}
inline void adc_select_input(uint ch) { g_adc_selected = (int)ch; }
inline uint16_t adc_read() { return g_adc_value; }

// ---- uart ----
struct uart_inst_t { int id; };
inline uart_inst_t g_uart1{1};
#define uart1 (&g_uart1)
#define UART_PARITY_NONE 0
inline std::deque<uint8_t> g_uart_rx;
inline void uart_set_format(uart_inst_t*, uint, uint, int) {}
inline void uart_set_fifo_enabled(uart_inst_t*, bool) {}
inline bool uart_is_readable(uart_inst_t*) { return !g_uart_rx.empty(); }
inline char uart_getc(uart_inst_t*) { char c = (char)g_uart_rx.front(); g_uart_rx.pop_front(); return c; }

// ---- flash ----
#define PICO_FLASH_SIZE_BYTES (4u * 1024u * 1024u)
#define FLASH_SECTOR_SIZE 4096u
#define FLASH_PAGE_SIZE 256u
inline std::vector<uint8_t> g_flash(PICO_FLASH_SIZE_BYTES, 0xFF);
#define XIP_BASE ((uintptr_t)g_flash.data())
inline int g_flash_erases = 0, g_flash_programs = 0;
inline void flash_range_erase(uint32_t off, size_t n) { g_flash_erases++; memset(&g_flash[off], 0xFF, n); }
inline void flash_range_program(uint32_t off, const uint8_t* d, size_t n) { g_flash_programs++; for (size_t i = 0; i < n; i++) g_flash[off + i] &= d[i]; }
inline int flash_safe_execute(void (*fn)(void*), void* p, uint32_t) { fn(p); return PICO_OK; }
