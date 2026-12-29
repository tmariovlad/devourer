#pragma once
/* What to say when the async RX ring loses a buffer. A bulk-IN transfer that ends in an error, or cannot be posted
 * again, is not replaced: the ring goes on with one buffer fewer, down to none. The URB callback records the event
 * here and the RX loop writes the line, always on (it costs nothing until something fails).
 *
 * Events are held for kHoldUs from the first one and then told in one line, so an unplug, which ends every buffer
 * within a few passes, is one line, and a resubmit that keeps failing cannot flood the log. A line that includes a
 * vanished device is information, not a warning: that is what an unplug looks like. The caller leaves out what ends
 * because of a stop. Selftest: tests/rx_ring_counters_selftest.cpp. */
#include <atomic>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace devourer {

class RxRetireLog {
public:
  static constexpr long long kHoldUs = 500000;

  struct Line {
    bool warn = false;
    std::string text;
  };

  /* A buffer left the ring for good. `what` + `why` name the event ("transfer" + status, "resubmit" + libusb error);
   * `gone` = the device is no longer there. */
  void lost(const char *what, const char *why, bool gone, long long now_us) {
    add(std::string(what) + " " + why, gone, now_us);
  }

  /* A resubmit failed but the second try worked: the ring keeps the buffer. */
  void kept(const char *why, long long now_us) { add(std::string("resubmit ") + why + ", retried OK", false, now_us); }

  /* Cheap enough for every pass of the RX loop. */
  bool pending() const { return _pending.load(std::memory_order_acquire); }

  /* True when a line is due: the hold time is over, or `force` (the loop is ending). `left` of `total` buffers are
   * still in the ring. */
  bool take(long long now_us, bool force, int left, int total, Line &out) {
    if (!pending())
      return false;
    std::lock_guard<std::mutex> lk(_mu);
    if (!force && now_us - _first_us < kHoldUs)
      return false;
    out.warn = !_gone;
    out.text = "RX ring: ";
    if (_gone)
      out.text += "adapter gone, ";
    out.text += std::to_string(left) + " of " + std::to_string(total) + " USB buffers left (";
    for (const auto &[name, n] : _events)
      out.text += name + " x" + std::to_string(n) + (&name == &_events.back().first ? "; " : ", ");
    out.text += "first " + std::to_string((now_us - _first_us) / 1000) + " ms ago)";
    _events.clear();
    _gone = false;
    _pending.store(false, std::memory_order_release);
    return true;
  }

private:
  void add(std::string name, bool gone, long long now_us) {
    std::lock_guard<std::mutex> lk(_mu);
    if (_events.empty())
      _first_us = now_us;
    _gone = _gone || gone;
    for (auto &[n, count] : _events)
      if (n == name) {
        ++count;
        return;
      }
    _events.emplace_back(std::move(name), 1);
    _pending.store(true, std::memory_order_release);
  }

  /* The callback can run on the RX pump thread and on a TX thread that pumps events. */
  std::mutex _mu;
  std::atomic<bool> _pending{false};
  std::vector<std::pair<std::string, int>> _events;
  long long _first_us = 0;
  bool _gone = false;
};

} // namespace devourer
