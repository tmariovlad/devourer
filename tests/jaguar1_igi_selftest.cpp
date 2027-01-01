/* Headless guard for the Jaguar1 receive start gain (IGI, BB 0xC50 path A /
 * 0xE50 path B, byte 0): the default bring-up writes 0x1c, DeviceConfig rx.igi
 * replaces it on both paths, a value outside the vendor's range is refused, and
 * nothing later in the life of the device moves it.
 *
 * It runs the real RtlJaguarDevice bring-up against a register file that
 * answers the few polls the bring-up waits on. What it cannot cover is what the
 * gain does to reception; that needs the chip. */
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "InitialGain.h"
#include "RtlAdapter.h"
#include "jaguar1/RtlJaguarDevice.h"

static int failures = 0;

#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      failures++;                                                              \
    }                                                                          \
  } while (0)

namespace {

class FakeChip final : public devourer::IRtlTransport {
public:
  explicit FakeChip(uint16_t pid) : _pid(pid) {}

  /* Every write that touches byte 0 of the two gain registers, in order. */
  std::vector<std::pair<uint16_t, uint8_t>> gain_writes;
  /* The register reads back this value whatever was written, when set. */
  int stuck_path_b = -1;

  uint8_t peek(uint16_t reg) const { return _mem[reg]; }

  bool is_usb() const override { return true; }
  uint8_t read8(uint16_t r) override {
    switch (r) {
    case 0x0005: /* power sequencer: request bits clear themselves */
      return _mem[r] & ~0x03;
    case 0x0006: /* power ready */
      return _mem[r] | 0x02;
    case 0x0033: /* EFUSE byte ready */
      return _mem[r] | 0x80;
    case 0x0030: /* EFUSE data: unprogrammed */
      return 0xFF;
    case 0x0080: /* firmware download: checksum good, firmware ready */
      return _mem[r] | 0x44;
    case 0x01E3: /* LLT access: idle */
      return _mem[r] & 0x3F;
    case 0x041A: /* transmit queues empty */
      return _mem[r] | 0x30;
    case 0x0E50:
      return stuck_path_b >= 0 ? static_cast<uint8_t>(stuck_path_b) : _mem[r];
    default:
      return _mem[r];
    }
  }
  uint16_t read16(uint16_t r) override {
    return static_cast<uint16_t>(read8(r) | (read8(r + 1) << 8));
  }
  uint32_t read32(uint16_t r) override {
    return read16(r) | (static_cast<uint32_t>(read16(r + 2)) << 16);
  }
  bool write8(uint16_t r, uint8_t v) override {
    _mem[r] = v;
    if (r == 0x0C50 || r == 0x0E50)
      gain_writes.emplace_back(r, v);
    return true;
  }
  bool write16(uint16_t r, uint16_t v) override {
    return write8(r, static_cast<uint8_t>(v)) &&
           write8(r + 1, static_cast<uint8_t>(v >> 8));
  }
  bool write32(uint16_t r, uint32_t v) override {
    return write16(r, static_cast<uint16_t>(v)) &&
           write16(r + 2, static_cast<uint16_t>(v >> 16));
  }
  bool write_bytes(uint16_t r, const uint8_t *p, size_t n) override {
    for (size_t i = 0; i < n; ++i)
      write8(static_cast<uint16_t>(r + i), p[i]);
    return true;
  }
  bool tx_async(uint8_t, uint8_t *, size_t, unsigned) override { return true; }
  int tx_sync(uint8_t, uint8_t *, size_t n, int) override {
    return static_cast<int>(n);
  }
  void rx_loop(int, int, const std::function<void(const uint8_t *, int)> &,
               const std::function<bool()> &) override {}
  devourer::UsbLinkInfo usb_info() const override {
    devourer::UsbLinkInfo u;
    u.valid = true;
    u.speed = devourer::kUsbSpeedHigh;
    u.vid = 0x0BDA;
    u.pid = _pid;
    u.bulk_out_eps = {0x02, 0x03, 0x04};
    return u;
  }

private:
  uint16_t _pid;
  std::array<uint8_t, 0x10004> _mem{};
};

struct Rig {
  std::shared_ptr<FakeChip> chip;
  std::unique_ptr<RtlJaguarDevice> dev;

  explicit Rig(const devourer::DeviceConfig &cfg, uint16_t pid = 0x8812)
      : chip(std::make_shared<FakeChip>(pid)) {
    auto logger = std::make_shared<Logger>();
    logger->set_level(Logger::Level::Error);
    dev = std::make_unique<RtlJaguarDevice>(RtlAdapter(chip, logger, cfg),
                                            logger, cfg);
  }
  uint8_t a() const { return chip->peek(0x0C50); }
  uint8_t b() const { return chip->peek(0x0E50); }
};

constexpr SelectedChannel k165{165, 0, CHANNEL_WIDTH_20};

/* Each path holds `expect`, written once, right after the tables. */
void check_bring_up(const Rig &r, uint8_t expect) {
  CHECK(r.a() == expect);
  CHECK(r.b() == expect);
  const auto &w = r.chip->gain_writes;
  CHECK(w.size() >= 3);
  if (w.size() < 3)
    return;
  /* The tables end by seeding path B with 0x20; one write per path follows. */
  const size_t n = w.size();
  CHECK(w[n - 3].first == 0x0E50 && w[n - 3].second == 0x20);
  CHECK(w[n - 2].first == 0x0C50 && w[n - 2].second == expect);
  CHECK(w[n - 1].first == 0x0E50 && w[n - 1].second == expect);
}

void test_range() {
  using devourer::jaguar1_igi_valid;
  CHECK(devourer::kJaguar1IgiDefault == 0x1C);
  CHECK(!jaguar1_igi_valid(-1));
  CHECK(!jaguar1_igi_valid(0));
  CHECK(!jaguar1_igi_valid(0x1B));
  CHECK(jaguar1_igi_valid(0x1C));
  CHECK(jaguar1_igi_valid(0x5A));
  CHECK(!jaguar1_igi_valid(0x5B));
  CHECK(!jaguar1_igi_valid(0x7F));
  CHECK(!jaguar1_igi_valid(0x11C)); /* 0x1c once narrowed to a byte */
}

void test_default() {
  Rig r{devourer::DeviceConfig{}};
  CHECK(!r.dev->GetInitialGain().valid); /* nothing read before bring-up */
  r.dev->InitWrite(k165);
  check_bring_up(r, 0x1C);
  const auto g = r.dev->GetInitialGain();
  CHECK(g.valid && g.path_a == 0x1C && g.path_b == 0x1C);
}

void test_override_survives() {
  devourer::DeviceConfig cfg;
  cfg.rx.igi = 0x2A;
  Rig r{cfg};
  r.dev->InitWrite(k165); /* runs the armed I/Q calibration as well */
  check_bring_up(r, 0x2A);
  const auto g = r.dev->GetInitialGain();
  CHECK(g.valid && g.path_a == 0x2A && g.path_b == 0x2A);

  r.chip->gain_writes.clear();
  r.dev->SetMonitorChannel({157, 0, CHANNEL_WIDTH_20});
  r.dev->SetMonitorChannel({157, 1, CHANNEL_WIDTH_40});
  r.dev->SetMonitorChannel({157, 1, CHANNEL_WIDTH_80});
  r.dev->SetMonitorChannel({6, 0, CHANNEL_WIDTH_20}); /* band change */
  r.dev->SetMonitorChannel(k165);
  r.dev->FastRetune(161, false);
  r.dev->FastRetune(165, true);
  r.dev->FastSetBandwidth(CHANNEL_WIDTH_10);
  r.dev->FastSetBandwidth(CHANNEL_WIDTH_20);
  r.dev->SetTxPowerOffsetQdb(-8);
  (void)r.dev->GetRxEnergy(true);
  CHECK(r.chip->gain_writes.empty());
  CHECK(r.a() == 0x2A && r.b() == 0x2A);
}

void test_out_of_range_is_refused() {
  for (int bad : {0x00, 0x1B, 0x5B, 0x7F, 0xFF}) {
    devourer::DeviceConfig cfg;
    cfg.rx.igi = static_cast<uint8_t>(bad);
    Rig r{cfg};
    r.dev->InitWrite(k165);
    check_bring_up(r, 0x1C);
  }
}

/* The dynamic gain loop is off by default. When it is switched on it walks the
 * same register from the false-alarm count, which would undo a fixed value. */
void test_dynamic_gain_loop_yields() {
  devourer::DeviceConfig cfg;
  cfg.tuning.phydm_watchdog = true;
  {
    Rig r{cfg};
    r.dev->InitWrite(k165);
    /* Two pairs instead of one: the loop's first tick wrote as well. */
    const auto &w = r.chip->gain_writes;
    CHECK(w.size() >= 4 && w[w.size() - 4] == std::make_pair(uint16_t{0x0C50}, uint8_t{0x1C}));
  }
  cfg.rx.igi = 0x37;
  Rig r{cfg};
  r.dev->InitWrite(k165);
  check_bring_up(r, 0x37);
}

/* The idle noise measurement forces 0x1c on path A while it samples. */
void test_noise_measurement_restores() {
  devourer::DeviceConfig cfg;
  cfg.rx.igi = 0x37;
  cfg.rx.abs_noise_floor = true;
  Rig r{cfg};
  r.dev->Init([](const Packet &) {}, k165);
  bool forced = false;
  for (const auto &[reg, v] : r.chip->gain_writes)
    forced |= reg == 0x0C50 && v == 0x1C;
  CHECK(forced);
  CHECK(r.a() == 0x37 && r.b() == 0x37);
  CHECK(r.dev->GetInitialGain().path_a == 0x37);
}

/* The readback reports the chip, not the request. */
void test_readback_is_a_read() {
  devourer::DeviceConfig cfg;
  cfg.rx.igi = 0x2A;
  Rig r{cfg};
  r.chip->stuck_path_b = 0x20;
  r.dev->InitWrite(k165);
  const auto g = r.dev->GetInitialGain();
  CHECK(g.valid && g.path_a == 0x2A && g.path_b == 0x20);
}

/* Moved on the running chip: one write per path and nothing else, read back,
 * and a channel set leaves it. */
void test_live() {
  Rig r{devourer::DeviceConfig{}};
  r.dev->InitWrite(k165);
  r.chip->gain_writes.clear();
  auto g = r.dev->SetInitialGain(0x2A);
  CHECK(g.valid && g.path_a == 0x2A && g.path_b == 0x2A);
  const auto &w = r.chip->gain_writes;
  CHECK(w.size() == 2 && w[0] == std::make_pair(uint16_t{0x0C50}, uint8_t{0x2A}) &&
        w[1] == std::make_pair(uint16_t{0x0E50}, uint8_t{0x2A}));
  r.dev->SetMonitorChannel({157, 0, CHANNEL_WIDTH_20});
  (void)r.dev->GetRxEnergy(false);
  CHECK(r.a() == 0x2A && r.b() == 0x2A);
  for (int bad : {-1, 0x1B, 0x5B, 0x11C}) {
    g = r.dev->SetInitialGain(bad);
    CHECK(g.path_a == 0x2A && g.path_b == 0x2A);
  }
  r.chip->stuck_path_b = 0x2A;
  g = r.dev->SetInitialGain(0x1C);
  CHECK(g.path_a == 0x1C && g.path_b == 0x2A);
}

} /* namespace */

int main() {
  test_range();
  test_default();
  test_override_survives();
  test_out_of_range_is_refused();
  test_dynamic_gain_loop_yields();
  test_noise_measurement_restores();
  test_readback_is_a_read();
  test_live();
  if (failures == 0)
    std::printf("jaguar1_igi: all checks passed\n");
  return failures == 0 ? 0 : 1;
}
