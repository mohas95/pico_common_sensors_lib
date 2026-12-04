#pragma once
// Small helper for storing calibration records in flash.
//
// Flash map (counted in 4 KB sectors from the END of flash):
//   sectors  1-16 : reserved for pico_captive_connect (last 64 KB)
//   sector  17+2n : DFR_PH_Analog, slot n (n = 0..3)
//   sector  18+2n : DFR_EC_Analog, slot n (n = 0..3)
// so this library uses the 32 KB just below that, and slot 0 matches v0.1.
//
// Writes go through flash_safe_execute(), which disables interrupts and, if
// core 1 is running and called flash_safe_execute_core_init(), pauses it.

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cstdio>

#include "pico/stdlib.h"
#include "pico/flash.h"
#include "hardware/flash.h"

namespace pcs_flash {

constexpr uint32_t FIRST_SECTOR_FROM_END = 17;
constexpr uint8_t MAX_SLOTS = 4;

// Byte offset (from the start of flash) of the sector `n` sectors from the end.
inline uint32_t sectorFromEnd(uint32_t n) {
    return (uint32_t)PICO_FLASH_SIZE_BYTES - n * (uint32_t)FLASH_SECTOR_SIZE;
}

// Read `len` bytes stored at `offset`.
inline void read(uint32_t offset, void *out, size_t len) {
    memcpy(out, (const void *)(XIP_BASE + offset), len);
}

struct WriteOp {
    uint32_t offset;
    const uint8_t *page;   // nullptr = erase only
};

inline void doWrite_(void *param) {
    const WriteOp *op = (const WriteOp *)param;
    flash_range_erase(op->offset, FLASH_SECTOR_SIZE);
    if (op->page) flash_range_program(op->offset, op->page, FLASH_PAGE_SIZE);
}

inline bool run_(const WriteOp &op) {
    int rc = flash_safe_execute(doWrite_, (void *)&op, 1000);
    if (rc != PICO_OK) {
        printf("[flash] write failed (rc=%d). If core 1 is running, call "
               "flash_safe_execute_core_init() on it.\n", rc);
        return false;
    }
    return true;
}

// Erase the sector at `offset` and store up to 256 bytes at its start.
inline bool write(uint32_t offset, const void *data, size_t len) {
    if (len > FLASH_PAGE_SIZE) return false;
    static uint8_t page[FLASH_PAGE_SIZE] __attribute__((aligned(4)));
    memset(page, 0xFF, sizeof(page));
    memcpy(page, data, len);
    return run_(WriteOp{offset, page});
}

inline bool erase(uint32_t offset) { return run_(WriteOp{offset, nullptr}); }

// Simple additive checksum over all bytes but the trailing uint32_t
// (kept identical to v0.1 so existing calibrations still load).
template <typename T>
uint32_t checksum(const T &rec) {
    const uint8_t *b = reinterpret_cast<const uint8_t *>(&rec);
    uint32_t sum = 0;
    for (size_t i = 0; i < sizeof(T) - sizeof(uint32_t); i++) sum += b[i];
    return sum;
}

}  // namespace pcs_flash
