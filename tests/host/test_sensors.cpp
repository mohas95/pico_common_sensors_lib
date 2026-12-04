// Host-side unit tests for pico_common_sensors_lib.
// Runs on a PC with fake Pico hardware (see fake/). From this folder:
//   g++ -std=c++17 -Wall -Wextra -Wno-deprecated-declarations -fsanitize=address,undefined -Ifake -I../../include test_sensors.cpp -o test_sensors && ./test_sensors

#include <cstdio>
#include <cmath>
#include "pico_common_sensors.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)
#define NEAR(a, b, tol) CHECK(std::fabs((double)(a) - (double)(b)) < (tol))

static void reset_hw() {
    g_now_us = 0;
    g_fi2c = FakeI2C{};
    g_uart_rx.clear();
    g_stdin.clear();
}

static void advance_ms(uint32_t ms) { g_now_us += (uint64_t)ms * 1000; }

static std::vector<uint8_t> sht_frame(uint16_t t, uint16_t h) {
    uint8_t a[2] = {(uint8_t)(t >> 8), (uint8_t)t}, b[2] = {(uint8_t)(h >> 8), (uint8_t)h};
    return {a[0], a[1], SHT35::crc8(a, 2), b[0], b[1], SHT35::crc8(b, 2)};
}

static void test_crcs() {
    const uint8_t beef[2] = {0xBE, 0xEF};
    CHECK(SHT35::crc8(beef, 2) == 0x92);                       // Sensirion datasheet example
    const uint8_t rom[7] = {0x02, 0x1C, 0xB8, 0x01, 0x00, 0x00, 0x00};
    CHECK(OneWireSensor::crc8(rom, 7) == 0xA2);                // Maxim app note example
}

static void test_sht35_polling() {
    reset_hw();
    SHT35 s(i2c0);
    s.init();
    CHECK(std::isnan(s.getData().at("temperature_c")));       // keys exist before first read
    CHECK(!s.read());
    CHECK(g_fi2c.writes.empty());                               // nothing before one sample period
    advance_ms(1000);
    CHECK(!s.read());                                           // command sent, waiting
    CHECK(g_fi2c.writes.size() == 1 && g_fi2c.writes[0][0] == 0x24 && g_fi2c.writes[0][1] == 0x00);
    advance_ms(10);
    CHECK(!s.read());                                           // conversion not done yet
    g_fi2c.next_read = sht_frame(0x6666, 0x8000);
    advance_ms(15);
    CHECK(s.read());                                            // collected
    CHECK(s.ok());
    NEAR(s.temperature(), 25.0, 0.01);
    NEAR(s.getData().at("humidity_pct"), 50.0, 0.01);
    CHECK(!s.isStale(1000));

    // CRC failure -> NAN, ok false
    advance_ms(1000);
    s.read();
    auto bad = sht_frame(0x6666, 0x8000);
    bad[2] ^= 1;
    g_fi2c.next_read = bad;
    advance_ms(25);
    CHECK(s.read());
    CHECK(!s.ok());
    CHECK(std::isnan(s.getData().at("temperature_c")) && std::isnan(s.humidity()));
    CHECK(s.consecutiveFailures() == 1);

    // Sensor not answering the command -> failure reported at request time
    g_fi2c.ack_write = false;
    advance_ms(1000);
    CHECK(s.read());
    CHECK(!s.ok() && s.consecutiveFailures() == 2);
    advance_ms(6000);
    CHECK(s.isStale(5000));
}

static std::vector<uint8_t> k30_frame(uint8_t status, int16_t ppm) {
    uint8_t hi = (uint8_t)((uint16_t)ppm >> 8), lo = (uint8_t)ppm;
    return {status, hi, lo, (uint8_t)(status + hi + lo)};
}

static void test_k30() {
    using D = K30::Decode;
    float v;
    auto f = k30_frame(0x21, 600);
    CHECK(K30::decode(f.data(), v) == D::Ok && v == 600.0f);
    f = k30_frame(0x21, -25);                                   // signed per SenseAir guide
    CHECK(K30::decode(f.data(), v) == D::Ok && v == -25.0f);
    f = k30_frame(0x21, 600); f[3] ^= 1;
    CHECK(K30::decode(f.data(), v) == D::BadChecksum);
    f = k30_frame(0x20, 600);
    CHECK(K30::decode(f.data(), v) == D::Incomplete);
    f = k30_frame(0x31, 600);
    CHECK(K30::decode(f.data(), v) == D::BadStatus);

    // Normal cycle: request bytes per the guide, 20 ms wait, 4-byte read
    reset_hw();
    K30 k(i2c1);
    k.init();
    advance_ms(1000);
    CHECK(!k.read());
    CHECK(g_fi2c.writes.size() == 1 && g_fi2c.writes[0] == std::vector<uint8_t>({0x22, 0x00, 0x08, 0x2A}));
    g_fi2c.next_read = k30_frame(0x21, 812);
    advance_ms(15);
    CHECK(!k.read());                                           // still inside the 20 ms wait
    advance_ms(6);
    CHECK(k.read() && k.ok() && k.co2() == 812.0f);

    // Busy sensor NACKs the read once, then answers: no failure reported
    advance_ms(1000);
    k.read();
    g_fi2c.read_result = PICO_ERROR_GENERIC;
    advance_ms(21);
    CHECK(!k.read());                                           // retry scheduled, not a failure
    CHECK(k.consecutiveFailures() == 0);
    g_fi2c.read_result = -999;
    g_fi2c.next_read = k30_frame(0x20, 0);                      // "incomplete" -> retry again
    advance_ms(50);
    CHECK(!k.read());
    g_fi2c.next_read = k30_frame(0x21, 905);
    advance_ms(50);
    CHECK(k.read() && k.ok() && k.co2() == 905.0f);

    // Busy at request time: the write is retried
    advance_ms(1000);
    g_fi2c.ack_write = false;
    g_fi2c.writes.clear();
    CHECK(!k.read());
    g_fi2c.ack_write = true;
    advance_ms(50);
    CHECK(!k.read());
    CHECK(g_fi2c.writes.size() == 1);                           // retried request went out
    g_fi2c.next_read = k30_frame(0x21, 700);
    advance_ms(21);
    CHECK(k.read() && k.ok() && k.co2() == 700.0f);

    // Sensor gone: 3 retries, then one failure with NAN
    advance_ms(1000);
    k.read();
    g_fi2c.read_result = PICO_ERROR_TIMEOUT;
    advance_ms(21);
    int finished = 0;
    for (int i = 0; i < 4; i++) { if (k.read()) finished++; advance_ms(50); }
    CHECK(finished == 1 && !k.ok() && std::isnan(k.co2()) && std::isnan(k.getData().at("co2_ppm")));

    // Next cycle recovers
    g_fi2c.read_result = -999;
    g_fi2c.next_read = k30_frame(0x21, 650);
    advance_ms(1000);
    k.read();
    advance_ms(21);
    CHECK(k.read() && k.ok() && k.consecutiveFailures() == 0);
}

static void test_ezo_retry() {
    reset_hw();
    O2EZO o(i2c1);
    o.init();
    advance_ms(1000);
    o.read();
    g_fi2c.next_read = {254, 0};                                // still processing
    advance_ms(901);
    CHECK(!o.read());
    g_fi2c.next_read = {1, '2', '0', '.', '9', 0};
    advance_ms(50);
    CHECK(o.read() && o.ok());
    NEAR(o.o2(), 20.9, 1e-4);
}

static void test_ezo() {
    float v;
    uint8_t status = 0;
    const uint8_t ok[] = {1, '2', '0', '.', '9', '5', 0, 0};
    CHECK(O2EZO::decode(ok, sizeof(ok), v, &status) && std::fabs(v - 20.95f) < 1e-4);
    const uint8_t busy[] = {254, 0};
    CHECK(!O2EZO::decode(busy, 2, v, &status) && status == 254);
    const uint8_t junk[] = {1, 'a', 'b', 0};
    CHECK(!O2EZO::decode(junk, 4, v));
    CHECK(!O2EZO::decode(ok, -1, v));
}

static void test_ds18b20_decode() {
    uint8_t sp[9] = {0x91, 0x01, 0x4B, 0x46, 0x7F, 0xFF, 0x0F, 0x10, 0};   // +25.0625 C
    sp[8] = OneWireSensor::crc8(sp, 8);
    float t;
    CHECK(DS18B20_onewire::decode(sp, t));
    NEAR(t, 25.0625, 1e-4);
    uint8_t neg[9] = {0x5E, 0xFF, 0x4B, 0x46, 0x7F, 0xFF, 0x02, 0x10, 0};  // -10.125 C
    neg[8] = OneWireSensor::crc8(neg, 8);
    CHECK(DS18B20_onewire::decode(neg, t));
    NEAR(t, -10.125, 1e-4);
    uint8_t power_on[9] = {0x50, 0x05, 0x4B, 0x46, 0x7F, 0xFF, 0x0C, 0x10, 0};
    power_on[8] = OneWireSensor::crc8(power_on, 8);
    CHECK(!DS18B20_onewire::decode(power_on, t));               // 85 C rejected
    sp[0] ^= 0x01;
    CHECK(!DS18B20_onewire::decode(sp, t));                     // CRC catches a flipped bit
    uint8_t ff[9];
    memset(ff, 0xFF, 9);
    CHECK(!DS18B20_onewire::decode(ff, t));
}

static void test_analog() {
    reset_hw();
    g_adc_inits = 0;
    AnalogSensor a(27, [](float v) -> SensorData { return {{"mv", v * 1000.0f}}; }, 3.3f, 500, 8);
    AnalogSensor b(26, [](float v) -> SensorData { return {{"v", v}}; });
    a.init();
    b.init();
    CHECK(g_adc_inits == 1);                                    // adc_init only once
    g_adc_value = 2048;
    CHECK(!a.read());
    advance_ms(500);
    CHECK(a.read() && a.ok());
    CHECK(g_adc_selected == 1);                                 // GPIO 27 -> channel 1
    NEAR(a.getData().at("mv"), 1650.0, 0.01);

    AnalogSensor legacy(2, 27, [](float v) -> SensorData { return {{"v", v}}; });
    legacy.init();                                              // prints a channel mismatch note
    CHECK(legacy.channel() == 1);

    AnalogSensor badpin(5, [](float v) -> SensorData { return {{"v", v}}; });
    badpin.init();
    advance_ms(500);
    CHECK(badpin.read() && !badpin.ok());
}

static void feed(DFR_A02YYUW_Ultrasonic &u, std::initializer_list<uint8_t> bytes) {
    for (uint8_t b : bytes) g_uart_rx.push_back(b);
    (void)u;
}

static void test_ultrasonic() {
    reset_hw();
    DFR_A02YYUW_Ultrasonic u(uart1, 1000, 1000);
    u.init();
    // garbage, a frame with a bad checksum, then a valid 1234 mm frame (0x04D2)
    feed(u, {0x12, 0x34, 0xFF, 0x04, 0xD2, 0x00, 0xFF, 0x04, 0xD2, (uint8_t)(0xFF + 0x04 + 0xD2)});
    CHECK(!u.read());                                           // parsed, but not time to report yet
    advance_ms(1000);
    CHECK(u.read() && u.ok());
    NEAR(u.distance_mm(), 1234.0, 0.01);
    // no frames for > timeout -> one failure report
    advance_ms(1500);
    CHECK(u.read() && !u.ok() && std::isnan(u.getData().at("distance_mm")));
    CHECK(!u.read());
    // processByte directly
    CHECK(!u.processByte(0xFF, 0));
    CHECK(!u.processByte(0x00, 0));
    CHECK(!u.processByte(0x64, 0));
    CHECK(u.processByte(0x63, 0));                              // 0xFF+0x00+0x64 = 0x163 -> 0x63
}

static void test_ph() {
    reset_hw();
    DFR_PH_Analog ph;
    ph.begin();                                                 // empty flash -> defaults
    NEAR(ph.readPH(1500.0f), 7.0, 1e-4);
    NEAR(ph.readPH(2032.44f), 4.0, 1e-4);
    // Warmer probe: same voltage means a pH closer to 7 (Nernst slope grows with T)
    const float warm = ph.readPH(2032.44f, 35.0f);
    NEAR(warm, 7.0 - 3.0 * 298.15 / 308.15, 1e-3);
    CHECK(warm > 4.0f);
    NEAR(ph.readPH(1500.0f, 35.0f), 7.0, 1e-4);                 // pivot stays at pH 7

    CHECK(ph.calibrate(1510.0f));                               // pH 7 buffer
    CHECK(ph.calibrate(2000.0f));                               // pH 4 buffer
    CHECK(!ph.calibrate(1700.0f));                              // in neither window
    DFR_PH_Analog reloaded;
    reloaded.begin();
    NEAR(reloaded.neutralVoltage(), 1510.0, 1e-3);
    NEAR(reloaded.acidVoltage(), 2000.0, 1e-3);

    DFR_PH_Analog second(false, 1720, 2210, 1200, 1678, "PH2", 1);
    second.begin();
    NEAR(second.neutralVoltage(), DFR_PH_Analog::DEFAULT_NEUTRAL_MV, 1e-3);   // separate slot
    CHECK(second.flashOffset() != ph.flashOffset());

    // Slot 0 offsets match v0.1, and a v0.1 record still loads
    CHECK(ph.flashOffset() == PICO_FLASH_SIZE_BYTES - 17 * FLASH_SECTOR_SIZE);
    DFR_EC_Analog ec0;
    CHECK(ec0.flashOffset() == PICO_FLASH_SIZE_BYTES - 18 * FLASH_SECTOR_SIZE);
    // no overlap between any slot and pico_captive_connect's last 64 KB
    DFR_EC_Analog ec3(false, "EC", 3);
    CHECK(second.flashOffset() + FLASH_SECTOR_SIZE <= PICO_FLASH_SIZE_BYTES - 64 * 1024);
    CHECK(ec3.flashOffset() == PICO_FLASH_SIZE_BYTES - 24 * FLASH_SECTOR_SIZE);

    struct V1 { uint32_t magic; float n; float a; uint32_t sum; } v1{0x50484341, 1490.0f, 2020.0f, 0};
    const uint8_t *bytes = (const uint8_t *)&v1;
    for (size_t i = 0; i < sizeof(V1) - 4; i++) v1.sum += bytes[i];
    memset(&g_flash[ph.flashOffset()], 0xFF, FLASH_SECTOR_SIZE);
    memcpy(&g_flash[ph.flashOffset()], &v1, sizeof(v1));
    DFR_PH_Analog legacy;
    legacy.begin();
    NEAR(legacy.neutralVoltage(), 1490.0, 1e-3);

    DFR_PH_Analog clearing(true);
    clearing.begin();                                           // clear happens in begin(), not the constructor
    NEAR(clearing.neutralVoltage(), DFR_PH_Analog::DEFAULT_NEUTRAL_MV, 1e-3);
}

static void test_ec() {
    reset_hw();
    DFR_EC_Analog ec;
    ec.begin();
    const float mv = 1.413f * DFR_EC_Analog::RES2 * DFR_EC_Analog::ECREF / 1000.0f;   // ~231.7 mV
    NEAR(ec.readEC(mv), 1.413, 1e-3);
    NEAR(ec.readEC(mv, 35.0f), 1.413 / (1.0 + 0.0185 * 10.0), 1e-3);
    CHECK(ec.calibrate(mv * 1.1f));                             // probe reads 10% high -> K ~0.909
    NEAR(ec.kLow(), 1.0 / 1.1, 1e-3);
    NEAR(ec.readEC(mv * 1.1f), 1.413, 1e-3);
    CHECK(!ec.calibrate(50.0f));                                // not a buffer
    DFR_EC_Analog reloaded;
    reloaded.begin();
    NEAR(reloaded.kLow(), 1.0 / 1.1, 1e-3);
}

struct FakeProbe : DFR_AnalogSensor {
    int calls = 0;
    float last = 0;
    bool calibrate(float v, float) override { calls++; last = v; return true; }
    const char *label() const override { return "FAKE"; }
};

static void test_cal_manager() {
    reset_hw();
    FakeProbe p;
    DFR_CalibrationManager m(p, 10.0f, 20, 30000);
    CHECK(!m.handleCommand("hello"));
    CHECK(m.handleCommand("calibration") && m.isCalibrating());
    for (int i = 0; i < 20; i++) { m.task(1500.0f + (i % 2)); advance_ms(500); }
    CHECK(m.isCalibrating() && p.calls == 0);                   // 19 stable deltas so far
    m.task(1500.0f);
    CHECK(!m.isCalibrating() && p.calls == 1 && m.lastResult() == DFR_CalibrationManager::Result::Success);

    m.start();
    for (int i = 0; i < 100; i++) { m.task(1500.0f + (i % 2) * 50.0f); advance_ms(500); }
    CHECK(!m.isCalibrating() && m.lastResult() == DFR_CalibrationManager::Result::Timeout);
    CHECK(p.calls == 1);
}

static void test_bangbang() {
    bangbangController c(1000.0f, 100.0f, 0.0f, 10000.0f);
    CHECK(c.update(800.0f));                                    // below 900 -> ON
    CHECK(c.update(1050.0f));                                   // inside band -> stays ON
    CHECK(!c.update(1150.0f));                                  // above 1100 -> OFF
    CHECK(!c.update(950.0f));                                   // inside band -> stays OFF
    CHECK(c.update(850.0f));
    CHECK(!c.update(NAN) && c.inFault());                       // sensor failure -> OFF
    CHECK(c.update(850.0f) && !c.inFault());
    CHECK(!c.update(-5.0f) && c.inFault());                     // implausible -> OFF
    CHECK(!c.update(20000.0f) && c.inFault());
    CHECK(c.handleCommand("setpoint 500") && c.getSetpoint() == 500.0f);
    CHECK(!c.handleCommand("bogus 1"));
    CHECK(!c.handleCommand("setpoint"));
    bangbangController a(0, 0, 0, 1), b(0, 0, 0, 1);            // per-instance serial buffers
    g_stdin = {'s', 'e', 't'};
    a.pollSerial(); a.pollSerial(); a.pollSerial();
    g_stdin = {'\n'};
    b.pollSerial();                                             // b has an empty line: no command
    CHECK(b.getSetpoint() == 0.0f);
}

static void test_utils() {
    SensorData d{{"a", 1.5f}, {"b", NAN}, {"q\"k", 2.0f}};
    CHECK(make_json_payload(d) == "{\"a\": 1.50, \"b\": null, \"q\\\"k\": 2.00}");
    CHECK(make_json_payload({}) == "{}");
    SensorData dst{{"a", 0.0f}};
    mergeData(dst, d);
    CHECK(dst.size() == 3 && dst["a"] == 1.5f);

    reset_hw();
    SerialCommandReader r;
    for (char ch : std::string("calibration\r")) g_stdin.push_back(ch);
    const char *line = nullptr;
    for (int i = 0; i < 20 && !line; i++) line = r.poll();
    CHECK(line && std::string(line) == "calibration");
}

int main() {
    test_crcs();
    test_sht35_polling();
    test_k30();
    test_ezo();
    test_ezo_retry();
    test_ds18b20_decode();
    test_analog();
    test_ultrasonic();
    test_ph();
    test_ec();
    test_cal_manager();
    test_bangbang();
    test_utils();
    printf(fails ? "%d FAILURES\n" : "ALL TESTS PASSED\n", fails);
    return fails != 0;
}
