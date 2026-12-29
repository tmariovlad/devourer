#pragma once
/* Async RX ring telemetry: the counters the URB callback updates, and the periodic snapshot that both the rx.ring
 * event and an embedder's RxRingCallback receive (DeviceConfig::Rx::on_ring). Relaxed atomics, best-effort: a rare
 * lost update is acceptable for a diagnostic counter. Only touched when telemetry is on (ring_ms > 0), so the default
 * RX path pays nothing; the one exception is `retired`, which only moves when a buffer is lost. Selftest: tests/rx_ring_counters_selftest.cpp. */
#include <atomic>
#include <functional>
#include <thread>

namespace devourer {

/* One telemetry window. `armed` = URBs posted to the host controller now (the depth that collapses when a slow
 * inline consumer delays resubmit); `min_armed` = its low-water mark in the window; `cb_max_us` = the worst inline
 * consume in the window. `completions` / `empties` / `resubmit_fail` are cumulative: empties = completions that left
 * zero URBs posted, so empties/completions is the host-starvation rate (RF loss leaves the ring armed, host
 * starvation drains it). `dropped` (cumulative) = received buffers the host discarded because the spsc pool was
 * exhausted: the one host-side SW drop the ring can see (0 in async/reorder modes, which consume inline instead).
 * `pool_free` = spare buffers in the host pool (-1 = plain async, no pool); `qdepth` = spsc
 * consumer backlog.
 *
 * `armed` / `min_armed` / `empties` cannot see a ring that ran dry while the pump thread was away: the callbacks of a
 * full backlog run one after another and each re-arms its URB before the next, so min_armed reads n_urbs - 1 exactly as
 * on a healthy ring. The burst values can. A burst = the completions one pump thread reaps back to back, without
 * finding the kernel's queue empty in between. `burst_max` = the longest in the window: below the ring's size
 * (n_urbs - retired), the ring never ran dry in it. `full_bursts` (cumulative) = bursts that reached the ring's size:
 * either every buffer was already complete when the thread woke, or the consumer kept falling behind during the
 * burst. `full_us` = the shortest time (us) in the window from the first completion of a full burst to the one that
 * made it full (-1 = no full burst). Far below the time that many packets take to arrive = they were all waiting. A
 * long time decides nothing: inline consumes are part of it, and one slow consume (see cb_max_us) can itself let the
 * other buffers fill. The queue is known to be emptied per pass on Linux / Android usbfs only; elsewhere read these values
 * as a lower bound.
 *
 * `retired` (cumulative) = buffers the ring lost for good: the transfer ended in an error or could not be posted
 * again. */
struct RxRingStats {
  const char *mode = "async";
  int n_urbs = 0;
  int armed = 0;
  int min_armed = 0;
  long long cb_max_us = 0;
  unsigned long long resubmit_fail = 0;
  unsigned long long completions = 0;
  unsigned long long empties = 0;
  unsigned long long dropped = 0;
  long long pool_free = -1;
  long long qdepth = 0;
  int burst_max = 0;
  unsigned long long full_bursts = 0;
  long long full_us = -1;
  unsigned long long retired = 0;
};

/* Called on the RX pump thread once per telemetry window; keep it short (store, don't block). */
using RxRingCallback = std::function<void(const RxRingStats &)>;

class RxRingCounters {
public:
  /* Start of the ring: `armed0` URBs posted. */
  void reset(int armed0) {
    _armed.store(armed0, std::memory_order_relaxed);
    _min_armed.store(armed0, std::memory_order_relaxed);
  }

  /* A URB completed: it has left the wire until resubmitted. */
  void on_complete() {
    const int a = _armed.fetch_sub(1, std::memory_order_relaxed) - 1;
    lower(_min_armed, a);
    _completions.fetch_add(1, std::memory_order_relaxed);
    if (a <= 0)
      _empties.fetch_add(1, std::memory_order_relaxed);
  }

  /* The RX thread is about to pump events: what it reaps next was not back to back with the previous pass, unless
   * that one ended on libusb's limit instead of on an empty queue. */
  void begin_pass() {
    if (_pass_reaped < kReapLimit)
      _new_pass = true;
    _pass_reaped = 0;
  }

  /* A URB completed at `now_us`, with `live` URBs still in the ring (this one included). Callbacks never overlap
   * (libusb runs one event handler at a time), but a TX thread that pumps events can run them too. Its passes are not
   * marked, so its consecutive completions count as one burst: too long rather than too short. */
  void on_reaped(int live, long long now_us) {
    const std::thread::id me = std::this_thread::get_id();
    bool starts = me != _burst_thread;
    if (me == _rx_thread) {
      ++_pass_reaped;
      starts = starts || _new_pass;
      _new_pass = false;
    }
    if (starts) {
      _burst_thread = me;
      _burst = 0;
      _burst_live = live;
      _burst_t0 = now_us;
    }
    ++_burst;
    raise(_burst_max, _burst);
    if (_burst == _burst_live) {
      _full_bursts.fetch_add(1, std::memory_order_relaxed);
      const long long us = now_us - _burst_t0;
      long long cur = _full_us.load(std::memory_order_relaxed);
      while ((cur < 0 || us < cur) && !_full_us.compare_exchange_weak(cur, us, std::memory_order_relaxed))
        ;
    }
  }

  /* A URB left the ring for good. Counted with the telemetry off too. */
  void on_retired() { _retired.fetch_add(1, std::memory_order_relaxed); }

  /* A URB went back on the wire. */
  void on_armed() { _armed.fetch_add(1, std::memory_order_relaxed); }

  /* A resubmit that was wanted failed. */
  void on_resubmit_fail() { _resubmit_fail.fetch_add(1, std::memory_order_relaxed); }

  /* A received buffer was discarded host-side (spsc pool exhausted). */
  void on_dropped() { _dropped.fetch_add(1, std::memory_order_relaxed); }

  /* One inline consume took `us` microseconds. */
  void on_consume_us(long long us) {
    long long cur = _cb_max_us.load(std::memory_order_relaxed);
    while (us > cur && !_cb_max_us.compare_exchange_weak(cur, us, std::memory_order_relaxed))
      ;
  }

  /* Read the window and start the next one: min_armed restarts at the current depth, cb_max_us and burst_max at 0,
   * full_us at -1. */
  RxRingStats snapshot(const char *mode, int n_urbs, long long pool_free, long long qdepth) {
    RxRingStats s;
    s.mode = mode;
    s.n_urbs = n_urbs;
    s.armed = _armed.load(std::memory_order_relaxed);
    s.min_armed = _min_armed.exchange(s.armed, std::memory_order_relaxed);
    s.cb_max_us = _cb_max_us.exchange(0, std::memory_order_relaxed);
    s.resubmit_fail = _resubmit_fail.load(std::memory_order_relaxed);
    s.completions = _completions.load(std::memory_order_relaxed);
    s.empties = _empties.load(std::memory_order_relaxed);
    s.dropped = _dropped.load(std::memory_order_relaxed);
    s.pool_free = pool_free;
    s.qdepth = qdepth;
    s.burst_max = _burst_max.exchange(0, std::memory_order_relaxed);
    s.full_bursts = _full_bursts.load(std::memory_order_relaxed);
    s.full_us = _full_us.exchange(-1, std::memory_order_relaxed);
    s.retired = _retired.load(std::memory_order_relaxed);
    return s;
  }

private:
  /* linux_usbfs.c reaps at most this many URBs of a device per pass (libusb 1.0.24 to 1.0.29). */
  static constexpr int kReapLimit = 26;

  static void raise(std::atomic<int> &m, int v) {
    int cur = m.load(std::memory_order_relaxed);
    while (v > cur && !m.compare_exchange_weak(cur, v, std::memory_order_relaxed))
      ;
  }
  static void lower(std::atomic<int> &m, int v) {
    int cur = m.load(std::memory_order_relaxed);
    while (v < cur && !m.compare_exchange_weak(cur, v, std::memory_order_relaxed))
      ;
  }

  std::atomic<int> _armed{0};
  std::atomic<int> _min_armed{0};
  std::atomic<long long> _cb_max_us{0};
  std::atomic<unsigned long long> _resubmit_fail{0};
  std::atomic<unsigned long long> _completions{0};
  std::atomic<unsigned long long> _empties{0};
  std::atomic<unsigned long long> _dropped{0};
  std::atomic<int> _burst_max{0};
  std::atomic<unsigned long long> _full_bursts{0};
  std::atomic<long long> _full_us{-1};
  std::atomic<unsigned long long> _retired{0};
  /* The thread that builds the counters is the one that runs the RX loop. Known before the first URB is posted, since
   * another thread may run a callback from then on. */
  const std::thread::id _rx_thread = std::this_thread::get_id();
  /* RX thread only. */
  bool _new_pass = true;
  int _pass_reaped = 0;
  /* The burst in progress; only the callback touches it. */
  std::thread::id _burst_thread;
  int _burst = 0;
  int _burst_live = 0;
  long long _burst_t0 = 0;
};

} // namespace devourer
