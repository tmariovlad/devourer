/* Headless guard for the async RX ring telemetry counters (src/RxRingStats.h): how a URB completion, a re-arm, a
 * failed resubmit and an inline consume move the counters, and what a periodic snapshot reads and resets. The
 * rx.ring event and the RxRingCallback both carry this snapshot. Pure logic; no libusb, no hardware. */
#include "RxRetireLog.h"
#include "RxRingStats.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

using namespace devourer;

static int g_fail = 0;

static void check(const char *what, long long got, long long want) {
  if (got != want) {
    std::printf("FAIL %s: got %lld want %lld\n", what, got, want);
    ++g_fail;
  }
}

/* `n` completions in one pass of the RX thread, 10 us apart from `t0`, on a ring of `live` buffers. */
static void one_pass(RxRingCounters &c, int n, int live, long long t0 = 0) {
  c.begin_pass();
  for (int i = 0; i < n; ++i)
    c.on_reaped(live, t0 + 10 * i);
}

static void test_bursts() {
  RxRingCounters c;
  c.reset(8);
  for (int i = 0; i < 100; ++i)
    one_pass(c, 1, 8, 300 * i);
  RxRingStats s = c.snapshot("async", 8, -1, 0);
  check("healthy: one completion per pass", s.burst_max, 1);
  check("healthy: no full burst", (long long)s.full_bursts, 0);
  check("healthy: no full_us", s.full_us, -1);

  one_pass(c, 8, 8, 1000);
  s = c.snapshot("async", 8, -1, 0);
  check("dry: burst_max", s.burst_max, 8);
  check("dry: full_bursts", (long long)s.full_bursts, 1);
  check("dry: full_us = first to eighth completion", s.full_us, 70);
  s = c.snapshot("async", 8, -1, 0);
  check("burst_max restarts with the window", s.burst_max, 0);
  check("full_us restarts with the window", s.full_us, -1);
  check("full_bursts is cumulative", (long long)s.full_bursts, 1);

  /* A thread that never catches up keeps one pass going: one burst, counted once. */
  one_pass(c, 20, 8);
  s = c.snapshot("async", 8, -1, 0);
  check("long pass: burst_max", s.burst_max, 20);
  check("long pass: one full burst", (long long)s.full_bursts, 2);

  /* A shrunk ring runs dry at its own size. */
  one_pass(c, 3, 3);
  s = c.snapshot("async", 8, -1, 0);
  check("ring of 3: full", (long long)s.full_bursts, 3);

  /* The TX thread's event pump reaps a dry ring while the RX thread starts its next pass: still one burst. */
  c.begin_pass();
  std::thread([&c] {
    for (int i = 0; i < 4; ++i)
      c.on_reaped(8, i);
  }).join();
  c.begin_pass();
  s = c.snapshot("async", 8, -1, 0);
  check("half of a burst", s.burst_max, 4);
  one_pass(c, 1, 8);
  {
    std::thread tx([&c] {
      for (int i = 0; i < 8; ++i) {
        if (i == 4)
          std::thread([&c] { c.snapshot("async", 8, -1, 0); }).join();
        c.on_reaped(8, i);
      }
    });
    tx.join();
  }
  s = c.snapshot("async", 8, -1, 0);
  check("a burst that spans a snapshot is reported whole", s.burst_max, 8);

  /* libusb ends a pass after 26 completions even with more waiting: a deeper ring needs the next pass too. */
  RxRingCounters d;
  d.reset(32);
  one_pass(d, 26, 32);
  one_pass(d, 6, 32);
  s = d.snapshot("async", 32, -1, 0);
  check("32 deep: burst_max over the pass limit", s.burst_max, 32);
  check("32 deep: full", (long long)s.full_bursts, 1);
  one_pass(d, 25, 32);
  one_pass(d, 7, 32);
  s = d.snapshot("async", 32, -1, 0);
  check("a pass that ended below the limit had emptied the queue", s.burst_max, 25);

  d.on_retired();
  d.on_retired();
  s = d.snapshot("async", 32, -1, 0);
  check("retired", (long long)s.retired, 2);
  s = d.snapshot("async", 32, -1, 0);
  check("retired is cumulative", (long long)s.retired, 2);
}

static void check_text(const char *what, const std::string &got, const char *want) {
  if (got != want) {
    std::printf("FAIL %s: got \"%s\" want \"%s\"\n", what, got.c_str(), want);
    ++g_fail;
  }
}

static void test_retire_log() {
  constexpr long long kHold = RxRetireLog::kHoldUs;
  RxRetireLog log;
  RxRetireLog::Line line;
  check("nothing to say", log.take(0, true, 8, 8, line), 0);

  log.lost("transfer", "ERROR", false, 1000);
  check("held", log.take(1000 + kHold - 1, false, 7, 8, line), 0);
  check("due", log.take(1000 + kHold, false, 7, 8, line), 1);
  check("a lost buffer is a warning", line.warn, 1);
  check_text("text", line.text, "RX ring: 7 of 8 USB buffers left (transfer ERROR x1; first 500 ms ago)");
  check("said once", log.take(1000 + 9 * kHold, true, 7, 8, line), 0);

  /* Resubmits that fail but succeed at the second try can repeat for ever: one line per hold time, with the count. */
  int lines = 0;
  long long t = 0;
  for (int i = 0; i < 10000; ++i, t += 300) { /* 3 s */
    log.kept("LIBUSB_ERROR_NO_MEM", t);
    lines += log.take(t, false, 8, 8, line);
  }
  check("rate limit over 3 s", lines, 5);
  check("force at the end", log.take(t, true, 8, 8, line), 1);

  log.lost("transfer", "NO_DEVICE", true, 0);
  log.lost("resubmit", "LIBUSB_ERROR_NO_DEVICE", true, 100);
  log.lost("transfer", "NO_DEVICE", true, 200);
  check("unplug: one line", log.take(300, true, 0, 3, line), 1);
  check("unplug: not a warning", line.warn, 0);
  check_text("unplug text", line.text,
             "RX ring: adapter gone, 0 of 3 USB buffers left (transfer NO_DEVICE x2, resubmit LIBUSB_ERROR_NO_DEVICE "
             "x1; first 0 ms ago)");

  log.lost("transfer", "ERROR", false, 0);
  check("the next event starts clean", log.take(0, true, 1, 3, line), 1);
  check("the next event is a warning again", line.warn, 1);
}

int main() {
  test_bursts();
  test_retire_log();

  RxRingCounters c;
  c.reset(8); /* 8 URBs posted at start */

  /* Three completions with no re-arm in between: the ring drains 8 -> 5. */
  c.on_complete();
  c.on_complete();
  c.on_complete();
  c.on_consume_us(120);
  c.on_consume_us(4000); /* worst inline consume in the window */
  c.on_consume_us(300);
  RxRingStats s = c.snapshot("async", 8, -1, 0);
  check("armed after 3 completions", s.armed, 5);
  check("min_armed", s.min_armed, 5);
  check("completions", (long long)s.completions, 3);
  check("empties (never reached 0)", (long long)s.empties, 0);
  check("cb_max_us", s.cb_max_us, 4000);
  check("n_urbs", s.n_urbs, 8);
  check("pool_free", s.pool_free, -1);
  if (std::strcmp(s.mode, "async") != 0) {
    std::printf("FAIL mode: got %s\n", s.mode);
    ++g_fail;
  }

  /* The snapshot restarts the window: min_armed back to the current depth, cb_max to 0; totals stay cumulative. */
  s = c.snapshot("async", 8, -1, 0);
  check("min_armed reset to current depth", s.min_armed, 5);
  check("cb_max_us reset", s.cb_max_us, 0);
  check("completions cumulative", (long long)s.completions, 3);

  /* Re-arm all three, then drain the whole ring: the completion that leaves 0 armed is an empty. */
  c.on_armed();
  c.on_armed();
  c.on_armed();
  for (int i = 0; i < 8; ++i)
    c.on_complete();
  c.on_resubmit_fail();
  s = c.snapshot("spsc-fat", 8, 3, 2);
  check("armed after full drain", s.armed, 0);
  check("min_armed hit 0", s.min_armed, 0);
  check("empties = completions that left 0 armed", (long long)s.empties, 1);
  check("completions total", (long long)s.completions, 11);
  check("resubmit_fail", (long long)s.resubmit_fail, 1);
  check("pool_free passed through", s.pool_free, 3);
  check("qdepth passed through", s.qdepth, 2);

  /* Frames the host discarded (spsc pool exhausted): cumulative, the only host-side SW drop the ring can see. */
  c.on_dropped();
  c.on_dropped();
  s = c.snapshot("spsc-fat", 8, 0, 5);
  check("dropped", (long long)s.dropped, 2);
  s = c.snapshot("spsc-fat", 8, 0, 5);
  check("dropped cumulative", (long long)s.dropped, 2);

  /* A later window only sees its own worst consume. */
  c.on_consume_us(50);
  s = c.snapshot("spsc-fat", 8, 3, 0);
  check("cb_max_us of the new window", s.cb_max_us, 50);

  if (g_fail == 0)
    std::printf("rx_ring_counters: all checks passed\n");
  return g_fail == 0 ? 0 : 1;
}
