// Host test of the VL53L5CX code: ST's driver, the Domino bus layer and
// src/depth_driver.cpp run against a simulated sensor. No hardware involved.
#include <stdio.h>
#include <stdlib.h>
#include <vector>

#include "depth_driver.h"

static int checks = 0;
#define CHECK(x) do { ++checks; if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); exit(1); } } while (0)

struct FakeSensor final : DepthPort {
  // Sensor
  bool fitted = true, busStuck = false, boots = true, ranging = false, tear = false;
  uint8_t id = 0xF0, revision = 0x02, page = 0, stream = 0;
  std::vector<uint8_t> mem = std::vector<uint8_t>(0x10000);
  std::vector<uint8_t> dci = std::vector<uint8_t>(0x10000);
  uint32_t programBytes = 0, frameEveryMs = 200, frameAtMs = 0;
  int16_t mm[64] = {};
  uint8_t zoneStatus[64], targets[64];
  // Bus and robot
  uint32_t now = 0, transfers = 0, whileOff = 0, longest = 0, enables = 0;
  int failNext = 0;
  uint32_t failEvery = 0;
  bool enabled = false, upset = false, intWired = true, signalled = false;

  FakeSensor() {
    for (int i = 0; i < 64; ++i) { zoneStatus[i] = 5; targets[i] = 1; mm[i] = 1000 + i; }
  }
  bool answers(uint8_t address, size_t length) {
    ++transfers;
    now += 1;
    if (!enabled) ++whileOff;
    if (length > longest) longest = static_cast<uint32_t>(length);
    if (failNext > 0) { --failNext; return false; }
    if (failEvery && transfers % failEvery == 0) return false;
    return fitted && enabled && !busStuck && address == 0x29;
  }
  void command() {  // the last byte of the command area was written
    const uint8_t *c = &mem[0x2FFF - 11];
    if (c[7] == 0x0F && c[8] == 0x00 && c[9] == 0x02) {  // read settings
      const uint16_t index = c[0] << 8 | c[1];
      const uint16_t size = c[2] << 4 | c[3] >> 4;
      for (int i = 0; i < size; ++i) mem[0x2C04 + 4 + i] = dci[index + i];
      if (index == 0x5440) {  // size of the frame it is going to send
        for (int i = 0; i < size; ++i) mem[0x2C04 + 4 + i] = 0;
        const uint32_t bytes = frame().size();
        mem[0x2C04 + 4 + 10] = bytes >> 8;
        mem[0x2C04 + 4 + 11] = bytes & 0xFF;
      }
    } else if (mem[0x2FFC] == 0 && mem[0x2FFD] == 3) {
      ranging = true;
      frameAtMs = now;
    } else if (mem[0x2FFC] == 5 && mem[0x2FFD] == 1) {  // write settings
      const uint16_t size = (mem[0x2FFE] << 8 | mem[0x2FFF]) - 8;
      const uint8_t *from = &mem[0x3000 - (size + 12)];
      const uint16_t index = from[0] << 8 | from[1];
      for (int i = 0; i < size; ++i) dci[index + i] = from[4 + i];
    }
  }
  bool write(uint8_t address, const uint8_t *data, size_t length) override {
    if (!answers(address, length)) return false;
    uint16_t reg = data[0] << 8 | data[1];
    for (size_t i = 2; i < length; ++i, ++reg) {
      if (reg == 0x7FFF && length == 3) { page = data[i]; continue; }
      if (page >= 9) { ++programBytes; continue; }
      if (page != 2) continue;
      mem[reg] = data[i];
      if (reg == 0x2FFF) command();
    }
    return true;
  }
  bool writeRead(uint8_t address, const uint8_t *out, size_t outLength, uint8_t *in,
                 size_t inLength) override {
    if (!answers(address, inLength) || outLength != 2) return false;
    const uint16_t reg = out[0] << 8 | out[1];
    std::vector<uint8_t> f;
    if (page == 2 && reg < 0x400 && ranging) f = frame();
    for (size_t i = 0; i < inLength; ++i) {
      const uint16_t at = static_cast<uint16_t>(reg + i);
      in[i] = 0;
      if (page == 0) in[i] = at == 0 ? id : at == 1 ? revision : at == 6 ? (boots ? 1 : 0) : 0;
      else if (page == 1) in[i] = at == 0x21 ? 0x10 : 0;
      else if (at >= 0x2C00 && at < 0x2C04) { const uint8_t s[4] = {2, 3, 0, 0}; in[i] = s[at - 0x2C00]; }
      else if (at < f.size()) in[i] = f[at];
      else in[i] = mem[at];
    }
    return true;
  }
  static void block(std::vector<uint8_t> *f, uint32_t header, const std::vector<uint8_t> &data) {
    for (int s = 24; s >= 0; s -= 8) f->push_back(header >> s);
    for (size_t i = 0; i < data.size(); i += 4)
      for (int k = 3; k >= 0; --k) f->push_back(data[i + k]);
  }
  std::vector<uint8_t> frame() {
    std::vector<uint8_t> f = {stream, 5, 5, 0x10, 0, 0, 0, 0, 0x12, stream, 0, 0, 0, 0, 0, 0x0D};
    block(&f, 0x54B400C0, std::vector<uint8_t>(12));
    block(&f, 0x54C00040, std::vector<uint8_t>(4));
    std::vector<uint8_t> t(targets, targets + 64), s(zoneStatus, zoneStatus + 64), d;
    for (int16_t v : mm) { const int16_t q = v * 4; d.push_back(q & 0xFF); d.push_back(q >> 8 & 0xFF); }
    block(&f, 0xDB840401, t);
    block(&f, 0xDF440402, d);
    block(&f, 0xE0840401, s);
    f.resize(f.size() + 8);
    f.push_back(0x12); f.push_back(tear ? stream + 1 : stream); f.push_back(0); f.push_back(0);
    return f;
  }
  void tick() {
    if (ranging && frameEveryMs && now - frameAtMs >= frameEveryMs) {
      frameAtMs = now; stream = (stream + 1) % 200; signalled = true;
    }
  }
  void delayMs(uint32_t ms) override { now += ms; tick(); }
  uint32_t nowMs() override { return now; }
  void enable(bool on) override { if (on && !enabled) ++enables; enabled = on; }
  bool dataSignalled() override { const bool s = signalled && intWired; signalled = false; return s; }
  bool motionSensorUpset() override { return upset; }
};

static void run(DepthDriver &d, FakeSensor &s, uint32_t ms) {
  const uint32_t until = s.now + ms;
  while (static_cast<int32_t>(until - s.now) > 0) { d.step(); s.delayMs(10); }
}

int main() {
  {  // Normal start and readings
    FakeSensor s; DepthDriver d(s);
    d.begin();
    run(d, s, 1000);
    CHECK(s.transfers == 0 && !s.enabled);
    run(d, s, 1000);
    CHECK(d.state() == DepthState::Running && s.programBytes == 0x15000);
    CHECK(s.longest <= 64);
    CHECK(s.dci[0x5450 + 3] * s.dci[0x5450 + 2] == 64);
    run(d, s, 10000);
    CHECK(d.state() == DepthState::Running && d.frames() >= 45 && d.frames() <= 55);
    CHECK(d.frame().validZones == 64 && d.frame().nearestMm == 1000 && d.frame().mm[63] == 1063);
    CHECK(d.restarts() == 0 && s.whileOff == 0);
    s.mm[17] = 321; s.zoneStatus[0] = 6; s.targets[1] = 0; s.mm[2] = 5; s.zoneStatus[3] = 9; s.mm[4] = 4500;
    run(d, s, 500);
    CHECK(d.frame().nearestMm == 321 && d.frame().mm[17] == 321 && d.frame().validZones == 60);
    CHECK(d.frame().mm[0] == 0 && d.frame().mm[1] == 0 && d.frame().mm[2] == 0 && d.frame().mm[3] == 1003);
    for (auto &t : s.targets) t = 0;
    run(d, s, 500);
    CHECK(d.frame().validZones == 0 && d.frame().nearestMm == 0);
    // Traffic while running stays small.
    const uint32_t before = s.transfers;
    run(d, s, 10000);
    CHECK(s.transfers - before < 1000);
  }
  {  // INT not connected
    FakeSensor s; s.intWired = false; DepthDriver d(s);
    d.begin(); run(d, s, 12000);
    CHECK(d.state() == DepthState::Running && d.frames() >= 40);
  }
  {  // Not fitted: three short looks, then silence with LPn low
    FakeSensor s; s.fitted = false; DepthDriver d(s);
    d.begin(); run(d, s, 20000);
    CHECK(d.state() == DepthState::NotFound && !s.enabled && s.enables == 3 && s.transfers <= 9);
    const uint32_t before = s.transfers;
    run(d, s, 600000);
    CHECK(s.transfers == before && !s.enabled);
  }
  {  // Powered a little late
    FakeSensor s; s.fitted = false; DepthDriver d(s);
    d.begin(); run(d, s, 2500); s.fitted = true; run(d, s, 5000);
    CHECK(d.state() == DepthState::Running);
  }
  for (int kind = 0; kind < 2; ++kind) {  // VL53L8CX, or some other chip at 0x29
    FakeSensor s; if (kind) s.id = 0xEA; else s.revision = 0x0C;
    DepthDriver d(s); d.begin(); run(d, s, 20000);
    CHECK(d.state() == DepthState::WrongDevice && !s.enabled && s.programBytes == 0);
  }
  {  // Answers but never boots: every attempt ends, at most four attempts
    FakeSensor s; s.boots = false; DepthDriver d(s);
    d.begin(); run(d, s, 200000);
    CHECK(d.state() == DepthState::Stopped && d.restarts() == 3 && s.enables == 4 && !s.enabled);
  }
  {  // Bus dies during the program upload
    FakeSensor s; FakeSensor *p = &s;
    // 400 transfers in, everything fails from there on.
    struct Killer final : DepthPort {
      FakeSensor *in;
      explicit Killer(FakeSensor *f) : in(f) {}
      bool write(uint8_t a, const uint8_t *b, size_t n) override { if (in->transfers > 400) in->busStuck = true; return in->write(a, b, n); }
      bool writeRead(uint8_t a, const uint8_t *o, size_t on, uint8_t *i, size_t n) override { return in->writeRead(a, o, on, i, n); }
      void delayMs(uint32_t ms) override { in->delayMs(ms); }
      uint32_t nowMs() override { return in->nowMs(); }
      void enable(bool on) override { in->enable(on); }
      bool dataSignalled() override { return in->dataSignalled(); }
      bool motionSensorUpset() override { return in->motionSensorUpset(); }
    } killer(p);
    DepthDriver k(killer); k.begin(); s.now += 1500;
    const uint32_t from = s.now;
    k.step();
    CHECK(k.state() == DepthState::Waiting && k.restarts() == 1 && !s.enabled);
    CHECK(s.now - from < 1000 && s.transfers < 410);  // gives up at once, no endless loop
  }
  {  // Single lost transfers are repeated
    FakeSensor s; s.failEvery = 37; DepthDriver d(s);
    d.begin(); run(d, s, 20000);
    CHECK(d.state() == DepthState::Running && d.restarts() == 0 && d.frames() > 50);
  }
  {  // Unplugged while running, then back
    FakeSensor s; DepthDriver d(s); d.begin(); run(d, s, 5000);
    CHECK(d.state() == DepthState::Running);
    s.fitted = false; run(d, s, 3000);
    CHECK(d.state() == DepthState::Waiting && !s.enabled && d.restarts() == 1);
    s.fitted = true; run(d, s, 9000);
    CHECK(d.state() == DepthState::Running);
  }
  {  // Frames stop although the bus works
    FakeSensor s; DepthDriver d(s); d.begin(); run(d, s, 5000);
    s.frameEveryMs = 0; run(d, s, 200000);
    CHECK(d.state() == DepthState::Stopped && d.restarts() == 3 && !s.enabled);
  }
  {  // Torn frames are never used
    FakeSensor s; DepthDriver d(s); d.begin(); run(d, s, 5000);
    const uint32_t good = d.frames(); s.tear = true; s.mm[0] = 100;
    run(d, s, 900);
    CHECK(d.frames() == good && d.frame().nearestMm == 1000);
  }
  for (int when = 0; when < 2; ++when) {  // The motion sensor has trouble: off until restart
    FakeSensor s; DepthDriver d(s); d.begin();
    if (when) run(d, s, 5000);
    s.upset = true; run(d, s, 5000);
    CHECK(d.state() == DepthState::Stopped && !s.enabled);
    s.upset = false; const uint32_t before = s.transfers; run(d, s, 100000);
    CHECK(d.state() == DepthState::Stopped && s.transfers == before);
  }
  {  // The clock wraps after 49 days
    FakeSensor s; s.now = 0xFFFFF000u; DepthDriver d(s); d.begin(); run(d, s, 20000);
    CHECK(d.state() == DepthState::Running && d.frames() > 50);
  }
  {  // Damaged frames: any single changed or missing piece is refused or stays in range
    FakeSensor s; const std::vector<uint8_t> f = s.frame(); DepthFrame out;
    CHECK(depthParseFrame(f.data(), f.size(), &out));
    for (uint32_t n = 0; n < f.size(); ++n) CHECK(!depthParseFrame(f.data(), n, &out));
    srand(1);
    for (int i = 0; i < 200000; ++i) {
      std::vector<uint8_t> bad = f;
      for (int k = 0; k < 4; ++k) bad[rand() % bad.size()] = rand();
      DepthFrame r = {};
      if (!depthParseFrame(bad.data(), bad.size(), &r)) continue;
      bool ok = r.validZones <= 64;
      for (int16_t v : r.mm) ok = ok && (v == 0 || (v >= kDepthMinMm && v <= kDepthMaxMm));
      if (!ok) CHECK(false);
    }
    ++checks;
  }
  printf("depth sensor: PASS (%d checks)\n", checks);
  return 0;
}
