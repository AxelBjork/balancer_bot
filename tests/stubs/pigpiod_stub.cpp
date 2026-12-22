#include <algorithm>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "pigpiod_if2.h"

namespace {

struct PoolSlot {
  bool in_use{false};
  unsigned cbs{0};
};

// Models pigpio's DMA CB count for gpioPulse_t entries:
// 1 initial DMA delay CB, plus 1 CB for delay-only pulses and 2 CBs
// (write + delay) when gpioOn/gpioOff is non-zero (4n+2 for equal L/R pulses).
unsigned estimateWaveCbs(const std::vector<gpioPulse_t>& pulses) {
  unsigned cbs = 1u;
  for (const auto& pulse : pulses) {
    if (pulse.gpioOn != 0u || pulse.gpioOff != 0u) {
      cbs += 2u;
    } else if (pulse.usDelay != 0u) {
      cbs += 1u;
    }
  }
  return cbs;
}

}  // namespace

// Minimal state for testing
struct StubState {
  std::vector<gpioPulse_t> current_wave_pulses;
  std::map<int, std::vector<gpioPulse_t>> waves;
  int next_wave_id = 0;
  int active_wave_id = -1;
  std::deque<int> queued_wave_ids;
  bool fail_next_wave_create = false;
  std::string fail_next_op;
  int fail_next_rc = -1;
  std::map<int, int> pin_states;

  // Optional finite DMA CB allocator modeling pigpio wave slots.
  bool finite_pool_enabled = false;
  unsigned max_cbs = 0;
  unsigned max_wave_ids = 0;
  std::vector<PoolSlot> slots;
  PigpioWaveStubStats stats;
};

static StubState g_state;
static std::mutex g_mutex;

static int allocateWaveLocked(int pad_percent) {
  if (g_state.current_wave_pulses.empty()) return -1;
  const unsigned used_cbs = estimateWaveCbs(g_state.current_wave_pulses);

  if (!g_state.finite_pool_enabled) {
    const int id = g_state.next_wave_id++;
    g_state.waves[id] = g_state.current_wave_pulses;
    g_state.current_wave_pulses.clear();
    return id;
  }

  unsigned req_cbs = used_cbs;
  if (pad_percent >= 0) {
    if (pad_percent > 100) {
      g_state.current_wave_pulses.clear();
      return -1;
    }
    const unsigned padded =
        (g_state.max_cbs * static_cast<unsigned>(pad_percent)) / 100u;
    // Match upstream pigpio.c gpioWaveCreatePad: reject waves exceeding the padded slot.
    if (used_cbs > padded) {
      g_state.current_wave_pulses.clear();
      return PI_TOO_MANY_CBS;
    }
    req_cbs = padded;
    g_state.stats.last_pad_percent = static_cast<unsigned>(pad_percent);
  }
  g_state.stats.max_slot_cbs = std::max(g_state.stats.max_slot_cbs, req_cbs);

  int id = -1;
  for (size_t i = 0; i < g_state.slots.size(); ++i) {
    if (!g_state.slots[i].in_use && g_state.slots[i].cbs == req_cbs) {
      g_state.slots[i].in_use = true;
      id = static_cast<int>(i);
      break;
    }
  }
  if (id < 0) {
    if (g_state.max_wave_ids > 0 && g_state.slots.size() >= g_state.max_wave_ids) {
      g_state.current_wave_pulses.clear();
      return -1;
    }
    if (g_state.stats.allocated_cbs + req_cbs > g_state.max_cbs) {
      g_state.current_wave_pulses.clear();
      return PI_TOO_MANY_CBS;
    }
    g_state.slots.push_back(PoolSlot{.in_use = true, .cbs = req_cbs});
    g_state.stats.allocated_cbs += req_cbs;
    g_state.stats.peak_cbs = std::max(g_state.stats.peak_cbs, g_state.stats.allocated_cbs);
    g_state.stats.peak_slots =
        std::max(g_state.stats.peak_slots, static_cast<unsigned>(g_state.slots.size()));
    id = static_cast<int>(g_state.slots.size() - 1u);
  }

  g_state.waves[id] = g_state.current_wave_pulses;
  g_state.current_wave_pulses.clear();
  return id;
}

static bool consumeFailureLocked(const char* op, int* out_rc) {
  if (!g_state.fail_next_op.empty() && g_state.fail_next_op == op) {
    *out_rc = g_state.fail_next_rc;
    g_state.fail_next_op.clear();
    return true;
  }
  return false;
}

void pigpio_stub_reset() {
  std::lock_guard<std::mutex> lk(g_mutex);
  g_state = StubState();
}

void pigpio_stub_fail_next_wave_create() {
  std::lock_guard<std::mutex> lk(g_mutex);
  g_state.fail_next_wave_create = true;
}

void pigpio_stub_fail_next_op(const char* op, int rc) {
  std::lock_guard<std::mutex> lk(g_mutex);
  g_state.fail_next_op = op ? op : "";
  g_state.fail_next_rc = rc;
}

void pigpio_stub_enable_finite_wave_pool(unsigned max_cbs, unsigned max_wave_ids) {
  std::lock_guard<std::mutex> lk(g_mutex);
  g_state.finite_pool_enabled = true;
  g_state.max_cbs = max_cbs;
  g_state.max_wave_ids = max_wave_ids;
  g_state.slots.clear();
  g_state.stats = PigpioWaveStubStats{};
}

PigpioWaveStubStats pigpio_stub_get_wave_stats() {
  std::lock_guard<std::mutex> lk(g_mutex);
  PigpioWaveStubStats out = g_state.stats;
  out.slot_count = static_cast<unsigned>(g_state.slots.size());
  out.live_count = static_cast<unsigned>(g_state.waves.size());
  return out;
}

int set_mode(int, unsigned, unsigned) {
  return 0;
}
int gpio_write(int, unsigned gpio, unsigned level) {
  std::lock_guard<std::mutex> lk(g_mutex);
  g_state.pin_states[static_cast<int>(gpio)] = static_cast<int>(level);
  return 0;
}
void time_sleep(double) {
}

int pigpio_start(const char*, const char*) {
  return 1;
}
void pigpio_stop(int) {
}

int wave_clear(int) {
  std::lock_guard<std::mutex> lk(g_mutex);
  g_state.current_wave_pulses.clear();
  g_state.waves.clear();
  g_state.slots.clear();
  g_state.stats.allocated_cbs = 0;
  g_state.active_wave_id = -1;
  g_state.queued_wave_ids.clear();
  return 0;
}

int wave_add_new(int) {
  std::lock_guard<std::mutex> lk(g_mutex);
  int rc = 0;
  if (consumeFailureLocked("wave_add_new", &rc)) return rc;
  g_state.current_wave_pulses.clear();
  return 0;
}

int wave_add_generic(int, unsigned numPulses, gpioPulse_t* pulses) {
  std::lock_guard<std::mutex> lk(g_mutex);
  int rc = 0;
  if (consumeFailureLocked("wave_add_generic", &rc)) return rc;
  for (unsigned i = 0; i < numPulses; ++i) {
    g_state.current_wave_pulses.push_back(pulses[i]);
  }
  return static_cast<int>(numPulses);
}

int wave_create(int) {
  std::lock_guard<std::mutex> lk(g_mutex);
  ++g_state.stats.wave_create_calls;
  int rc = 0;
  if (consumeFailureLocked("wave_create", &rc)) {
    g_state.current_wave_pulses.clear();
    return rc;
  }
  if (g_state.fail_next_wave_create) {
    g_state.fail_next_wave_create = false;
    g_state.current_wave_pulses.clear();
    return -1;
  }
  return allocateWaveLocked(-1);
}

int wave_create_and_pad(int, int percent) {
  std::lock_guard<std::mutex> lk(g_mutex);
  ++g_state.stats.wave_create_pad_calls;
  int rc = 0;
  if (consumeFailureLocked("wave_create_and_pad", &rc)) {
    g_state.current_wave_pulses.clear();
    return rc;
  }
  if (g_state.fail_next_wave_create) {
    g_state.fail_next_wave_create = false;
    g_state.current_wave_pulses.clear();
    return -1;
  }
  return allocateWaveLocked(percent);
}

int wave_delete(int, int wave_id) {
  std::lock_guard<std::mutex> lk(g_mutex);
  ++g_state.stats.wave_delete_calls;
  g_state.waves.erase(wave_id);
  if (g_state.finite_pool_enabled && wave_id >= 0 &&
      static_cast<size_t>(wave_id) < g_state.slots.size()) {
    g_state.slots[static_cast<size_t>(wave_id)].in_use = false;
    while (!g_state.slots.empty() && !g_state.slots.back().in_use) {
      g_state.stats.allocated_cbs -= g_state.slots.back().cbs;
      g_state.slots.pop_back();
    }
  }
  if (g_state.active_wave_id == wave_id) {
    g_state.active_wave_id = -1;
  }
  g_state.queued_wave_ids.erase(
      std::remove(g_state.queued_wave_ids.begin(), g_state.queued_wave_ids.end(), wave_id),
      g_state.queued_wave_ids.end());
  return 0;
}

int wave_send_using_mode(int, unsigned wave_id, unsigned mode) {
  std::lock_guard<std::mutex> lk(g_mutex);
  int rc = 0;
  if (consumeFailureLocked("wave_send_using_mode", &rc)) return rc;
  const int id = static_cast<int>(wave_id);
  if (g_state.waves.find(id) == g_state.waves.end()) return -1;
  ++g_state.stats.send_count;
  if (mode == PI_WAVE_MODE_ONE_SHOT_SYNC || mode == PI_WAVE_MODE_REPEAT_SYNC) {
    ++g_state.stats.sync_send_count;
    g_state.queued_wave_ids.push_back(id);
  } else {
    ++g_state.stats.one_shot_send_count;
    g_state.active_wave_id = id;
  }
  return 0;
}

int wave_send_once(int pi, unsigned wave_id) {
  return wave_send_using_mode(pi, wave_id, PI_WAVE_MODE_ONE_SHOT);
}

int wave_send_repeat(int, int wave_id) {
  std::lock_guard<std::mutex> lk(g_mutex);
  if (g_state.waves.find(wave_id) == g_state.waves.end()) return -1;
  g_state.active_wave_id = wave_id;
  return 0;
}

int wave_tx_stop(int) {
  std::lock_guard<std::mutex> lk(g_mutex);
  ++g_state.stats.stop_calls;
  g_state.active_wave_id = -1;
  g_state.queued_wave_ids.clear();
  return 0;
}

int wave_tx_busy(int) {
  std::lock_guard<std::mutex> lk(g_mutex);
  return g_state.active_wave_id >= 0 ? 1 : 0;
}

int wave_tx_at(int) {
  std::lock_guard<std::mutex> lk(g_mutex);
  return g_state.active_wave_id;
}

std::vector<gpioPulse_t> pigpio_stub_get_wave_pulses(int wave_id) {
  std::lock_guard<std::mutex> lk(g_mutex);
  if (g_state.waves.count(wave_id)) return g_state.waves[wave_id];
  return {};
}

int pigpio_stub_get_active_wave() {
  std::lock_guard<std::mutex> lk(g_mutex);
  return g_state.active_wave_id;
}

int pigpio_stub_get_gpio_level(int pin) {
  std::lock_guard<std::mutex> lk(g_mutex);
  if (g_state.pin_states.count(pin)) return g_state.pin_states[pin];
  return 0;
}
