/* Headless guard for the async RX loop itself (UsbTransport::rx_loop + devourer_rx_cb) in its three ring modes, run
 * against a fake libusb: this executable defines the libusb calls the loop makes, so its definitions win over the
 * shared library's. One fake libusb_handle_events call is one reap pass: the script decides which posted transfers
 * end in it and with what status. No hardware.
 *
 * Covers what the pure counter test (rx_ring_counters_selftest.cpp) cannot: that the callback feeds the counters so a
 * ring that ran dry reads differently from a healthy one, and that a buffer lost to a transfer or resubmit error is
 * reported once while a stop is not reported at all. */
#include "UsbTransport.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <string>
#include <thread>
#include <vector>

using namespace devourer;

namespace {

int g_fail = 0;
std::string g_case;

void check(const char *what, long long got, long long want) {
  if (got != want) {
    std::printf("FAIL [%s] %s: got %lld want %lld\n", g_case.c_str(), what, got, want);
    ++g_fail;
  }
}

struct FakeUsb {
  std::deque<libusb_transfer *> posted; /* oldest first: a bulk endpoint completes in submission order */
  std::vector<libusb_transfer *> cancelled;
  std::deque<int> submit_rc; /* results of the next submits; empty = success */
  std::vector<std::function<void()>> script;
  size_t step = 0;
  bool stop = false;
  int passes = 0;
  int submits = 0;
} fake;

/* The oldest posted transfer ends with `st`. */
void complete(libusb_transfer_status st = LIBUSB_TRANSFER_COMPLETED) {
  if (fake.posted.empty())
    return;
  libusb_transfer *t = fake.posted.front();
  fake.posted.pop_front();
  t->status = st;
  t->actual_length = st == LIBUSB_TRANSFER_COMPLETED ? 100 : 0;
  t->callback(t);
}

void complete_n(int n, libusb_transfer_status st = LIBUSB_TRANSFER_COMPLETED) {
  for (int i = 0; i < n; ++i)
    complete(st);
}

} // namespace

extern "C" {
libusb_device *LIBUSB_CALL libusb_get_device(libusb_device_handle *) { return nullptr; }
int LIBUSB_CALL libusb_get_device_speed(libusb_device *) { return LIBUSB_SPEED_HIGH; }
int LIBUSB_CALL libusb_get_device_descriptor(libusb_device *, libusb_device_descriptor *d) {
  std::memset(d, 0, sizeof *d); /* no configurations: endpoint discovery has nothing to walk */
  return 0;
}
libusb_transfer *LIBUSB_CALL libusb_alloc_transfer(int) {
  return static_cast<libusb_transfer *>(std::calloc(1, sizeof(libusb_transfer)));
}
void LIBUSB_CALL libusb_free_transfer(libusb_transfer *t) { std::free(t); }
int LIBUSB_CALL libusb_submit_transfer(libusb_transfer *t) {
  ++fake.submits;
  int rc = 0;
  if (!fake.submit_rc.empty()) {
    rc = fake.submit_rc.front();
    fake.submit_rc.pop_front();
  }
  if (rc == 0)
    fake.posted.push_back(t);
  return rc;
}
int LIBUSB_CALL libusb_cancel_transfer(libusb_transfer *t) {
  auto it = std::find(fake.posted.begin(), fake.posted.end(), t);
  if (it == fake.posted.end())
    return LIBUSB_ERROR_NOT_FOUND;
  fake.posted.erase(it);
  fake.cancelled.push_back(t);
  return 0;
}
int LIBUSB_CALL libusb_handle_events_timeout_completed(libusb_context *, timeval *, int *) {
  ++fake.passes;
  if (!fake.cancelled.empty()) {
    auto c = std::move(fake.cancelled);
    fake.cancelled.clear();
    for (auto *t : c) {
      t->status = LIBUSB_TRANSFER_CANCELLED;
      t->actual_length = 0;
      t->callback(t);
    }
    return 0;
  }
  if (fake.step < fake.script.size())
    fake.script[fake.step++]();
  else
    fake.stop = true;
  return 0;
}
}

namespace {

struct Result {
  std::vector<RxRingStats> snaps;
  std::vector<std::string> ring_lines; /* the log lines about the ring's buffers */
  int submits = 0;
  bool stopped = false; /* false = the loop ended by itself */
  int consumed = 0;

  RxRingStats last() const { return snaps.empty() ? RxRingStats{} : snaps.back(); }
  int burst_max() const {
    int m = 0;
    for (const auto &s : snaps)
      m = std::max(m, s.burst_max);
    return m;
  }
  int min_armed() const {
    int m = 99;
    for (const auto &s : snaps)
      m = std::min(m, s.min_armed);
    return m;
  }
  bool line_has(size_t i, const char *what) const {
    return i < ring_lines.size() && ring_lines[i].find(what) != std::string::npos;
  }
};

constexpr int kUrbs = 8;

/* Runs the loop over `script`, one entry per pass, then asks it to stop. */
Result run(RxMode mode, std::vector<std::function<void()>> script, int ring_ms = 1,
           std::deque<int> submit_rc = {}) {
  fake = FakeUsb{};
  fake.script = std::move(script);
  fake.submit_rc = std::move(submit_rc);
  Result r;
  std::FILE *diag = std::tmpfile();
  auto logger = std::make_shared<Logger>();
  logger->set_diag_stream(diag);
  logger->events().disable();
  {
    UsbTransport usb(nullptr, logger, nullptr, nullptr, false, mode, 8, ring_ms,
                     [&r](const RxRingStats &s) { r.snaps.push_back(s); });
    std::atomic<int> consumed{0};
    usb.rx_loop(4096, kUrbs, [&consumed](const uint8_t *, int) { ++consumed; },
                [] { return fake.stop; });
    r.consumed = consumed;
  }
  r.submits = fake.submits;
  r.stopped = fake.stop;
  std::rewind(diag);
  char buf[1024];
  while (std::fgets(buf, sizeof buf, diag))
    if (std::strstr(buf, "RX ring:"))
      r.ring_lines.emplace_back(buf);
  std::fclose(diag);
  for (const auto &l : r.ring_lines)
    if (std::getenv("SHOW_LINES"))
      std::printf("  [%s] %s", g_case.c_str(), l.c_str());
  return r;
}

/* A pass long enough after the previous one for its own telemetry window (ring_ms = 1). */
std::function<void()> pass(std::function<void()> f) {
  return [f] {
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
    f();
  };
}

void run_mode(RxMode mode, const std::string &name) {
  auto start = [&](const char *c) { g_case = name + ": " + c; };

  start("healthy ring");
  {
    std::vector<std::function<void()>> s(20, pass([] { complete(); }));
    const Result r = run(mode, s);
    check("burst_max", r.burst_max(), 1);
    check("full_bursts", (long long)r.last().full_bursts, 0);
    check("full_us", r.last().full_us, -1);
    check("min_armed", r.min_armed(), kUrbs - 1);
    check("empties", (long long)r.last().empties, 0);
    check("retired", (long long)r.last().retired, 0);
    check("consumed", r.consumed, 20);
    check("lines", (long long)r.ring_lines.size(), 0);
  }

  start("dry ring");
  {
    const Result r = run(mode, {pass([] { complete(); }), pass([] { complete_n(kUrbs); }), pass([] { complete(); })});
    check("burst_max", r.burst_max(), kUrbs);
    check("full_bursts", (long long)r.last().full_bursts, 1);
    /* The two older readings are the same as on the healthy ring: they cannot tell. */
    check("min_armed", r.min_armed(), kUrbs - 1);
    check("empties", (long long)r.last().empties, 0);
    check("lines", (long long)r.ring_lines.size(), 0);
  }

  start("one short of dry");
  {
    const Result r = run(mode, {pass([] { complete_n(kUrbs - 1); }), pass([] { complete_n(kUrbs - 1); })});
    check("burst_max", r.burst_max(), kUrbs - 1);
    check("full_bursts", (long long)r.last().full_bursts, 0);
  }

  start("dry ring reaped by the TX thread");
  {
    const Result r = run(mode, {pass([] { std::thread([] { complete_n(kUrbs); }).join(); }), pass([] { complete(); })});
    check("burst_max", r.burst_max(), kUrbs);
    check("full_bursts", (long long)r.last().full_bursts, 1);
  }

  const struct {
    libusb_transfer_status st;
    const char *want;
  } errors[] = {{LIBUSB_TRANSFER_ERROR, "transfer ERROR x1"},
                {LIBUSB_TRANSFER_OVERFLOW, "transfer OVERFLOW x1"},
                {LIBUSB_TRANSFER_STALL, "transfer STALL x1"},
                {LIBUSB_TRANSFER_CANCELLED, "transfer CANCELLED x1"}}; /* cancelled by someone else: a lost buffer */
  for (const auto &e : errors) {
    start(e.want);
    const Result r = run(mode, {pass([&e] { complete(e.st); }), pass([] { complete_n(kUrbs - 1); })});
    check("lines", (long long)r.ring_lines.size(), 1);
    check("names the status", r.line_has(0, e.want), 1);
    check("buffers left", r.line_has(0, "7 of 8"), 1);
    check("is a warning", r.line_has(0, "[W]"), 1);
    check("retired", (long long)r.last().retired, 1);
    check("not posted again", r.submits, kUrbs + kUrbs - 1);
    check("the smaller ring is judged by its own size", (long long)r.last().full_bursts, 1);
    check("the loop went on until the stop", r.stopped, 1);
  }

  start("error with the telemetry off");
  {
    const Result r = run(mode, {[] { complete(LIBUSB_TRANSFER_ERROR); }}, 0);
    check("lines", (long long)r.ring_lines.size(), 1);
    check("buffers left", r.line_has(0, "7 of 8"), 1);
    check("snapshots", (long long)r.snaps.size(), 0);
  }

  start("reported while the loop runs, not only at its end");
  {
    const Result r = run(mode, {[] { complete(LIBUSB_TRANSFER_ERROR); },
                                [] { std::this_thread::sleep_for(std::chrono::milliseconds(520)); },
                                [] { complete(LIBUSB_TRANSFER_OVERFLOW); }});
    check("two lines: the first was not held for the second", (long long)r.ring_lines.size(), 2);
    check("first", r.line_has(0, "7 of 8") && r.line_has(0, "ERROR"), 1);
    check("second", r.line_has(1, "6 of 8") && r.line_has(1, "OVERFLOW"), 1);
  }

  start("unplug, all at once");
  {
    const Result r = run(mode, {pass([] { complete(); }), pass([] { complete_n(kUrbs, LIBUSB_TRANSFER_NO_DEVICE); })});
    check("the loop ended by itself", r.stopped, 0);
    check("lines", (long long)r.ring_lines.size(), 1);
    check("says so", r.line_has(0, "adapter gone") && r.line_has(0, "0 of 8") && r.line_has(0, "NO_DEVICE x8"), 1);
    check("not a warning", r.line_has(0, "[I]"), 1);
  }

  start("unplug, errors first");
  {
    const Result r = run(mode, {pass([] { complete(LIBUSB_TRANSFER_ERROR); }), pass([] { complete(LIBUSB_TRANSFER_ERROR); }),
                                pass([] { complete_n(kUrbs - 2, LIBUSB_TRANSFER_NO_DEVICE); })});
    check("lines", (long long)r.ring_lines.size(), 1);
    check("says so", r.line_has(0, "adapter gone") && r.line_has(0, "ERROR x2") && r.line_has(0, "NO_DEVICE x6"), 1);
    check("not a warning", r.line_has(0, "[I]"), 1);
  }

  start("stop");
  {
    const Result r = run(mode, {pass([] { complete(); }), [] {
                                  fake.stop = true; /* data and an error that end after the stop request */
                                  complete();
                                  complete(LIBUSB_TRANSFER_ERROR);
                                }});
    check("stopped", r.stopped, 1);
    check("lines", (long long)r.ring_lines.size(), 0);
  }

  start("resubmit fails");
  {
    /* The pool modes try a fresh buffer first, then the received one: both must fail for the buffer to be lost. */
    std::deque<int> rc(kUrbs, 0);
    rc.push_back(LIBUSB_ERROR_NO_MEM);
    if (mode != RxMode::Async)
      rc.push_back(LIBUSB_ERROR_NO_MEM);
    const Result r = run(mode, {pass([] { complete(); }), pass([] { complete(); })}, 1, rc);
    check("lines", (long long)r.ring_lines.size(), 1);
    check("names the error once", r.line_has(0, "resubmit LIBUSB_ERROR_NO_MEM x1") && r.line_has(0, "7 of 8"), 1);
    check("retired", (long long)r.last().retired, 1);
  }

  if (mode != RxMode::Async) {
    start("resubmit fails, second try works");
    std::deque<int> rc(kUrbs, 0);
    rc.push_back(LIBUSB_ERROR_NO_MEM);
    const Result r = run(mode, {pass([] { complete(); }), pass([] { complete(); })}, 1, rc);
    check("lines", (long long)r.ring_lines.size(), 1);
    check("no buffer lost", r.line_has(0, "8 of 8") && r.line_has(0, "retried"), 1);
    check("retired", (long long)r.last().retired, 0);
  }

  start("ring starts short");
  {
    const Result r = run(mode, {pass([] { complete(); })}, 1, {0, 0, 0, 0, 0, LIBUSB_ERROR_NO_MEM, LIBUSB_ERROR_NO_MEM, LIBUSB_ERROR_NO_MEM});
    check("lines", (long long)r.ring_lines.size(), 1);
    check("says so", r.line_has(0, "5 of 8") && r.line_has(0, "LIBUSB_ERROR_NO_MEM"), 1);
  }
}

} // namespace

int main() {
  run_mode(RxMode::Async, "async");
  run_mode(RxMode::ReorderPool, "reorder-pool");
  run_mode(RxMode::SpscFat, "spsc-fat");
  if (g_fail == 0)
    std::printf("rx_ring_loop: all checks passed\n");
  return g_fail == 0 ? 0 : 1;
}
