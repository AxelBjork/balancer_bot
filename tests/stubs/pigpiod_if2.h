// tests/stubs/pigpiod_if2.h
#ifndef PIGPIOD_IF2_STUB_H
#define PIGPIOD_IF2_STUB_H

#include <cstdint>
#ifdef __cplusplus
extern "C" {
#endif

#define PI_INPUT 0
#define PI_OUTPUT 1
#define PI_WAVE_MODE_ONE_SHOT 0
#define PI_WAVE_MODE_REPEAT 1
#define PI_WAVE_MODE_ONE_SHOT_SYNC 2
#define PI_WAVE_MODE_REPEAT_SYNC 3
#define PI_TOO_MANY_CBS -67

typedef struct {
  uint32_t gpioOn;
  uint32_t gpioOff;
  uint32_t usDelay;
} gpioPulse_t;

#ifndef PIGPIOD_STUB_IMPL
// ---- Declarations only, real lib expected at link time ----
int set_mode(int pi, unsigned gpio, unsigned mode);
int gpio_write(int pi, unsigned gpio, unsigned level);
void time_sleep(double seconds);

int pigpio_start(const char* addr, const char* port);
void pigpio_stop(int pi);

int wave_clear(int pi);
int wave_add_new(int pi);
int wave_add_generic(int pi, unsigned numPulses, gpioPulse_t* pulses);
int wave_create(int pi);
int wave_create_and_pad(int pi, int percent);
int wave_delete(int pi, int wave_id);
int wave_send_once(int pi, unsigned wave_id);
int wave_send_repeat(int pi, int wave_id);
int wave_send_using_mode(int pi, unsigned wave_id, unsigned mode);
int wave_tx_busy(int pi);
int wave_tx_at(int pi);
int wave_tx_stop(int pi);

#else
// ---- Declarations for test stubs (implemented in pigpiod_stub.cpp) ----
int set_mode(int pi, unsigned gpio, unsigned mode);
int gpio_write(int pi, unsigned gpio, unsigned level);
void time_sleep(double seconds);

int pigpio_start(const char* addr, const char* port);
void pigpio_stop(int pi);

// Wave stubs
int wave_clear(int pi);
int wave_add_new(int pi);
int wave_add_generic(int pi, unsigned numPulses, gpioPulse_t* pulses);
int wave_create(int pi);
int wave_create_and_pad(int pi, int percent);
int wave_delete(int pi, int wave_id);
int wave_send_once(int pi, unsigned wave_id);
int wave_send_repeat(int pi, int wave_id);
int wave_send_using_mode(int pi, unsigned wave_id, unsigned mode);
int wave_tx_busy(int pi);
int wave_tx_at(int pi);
int wave_tx_stop(int pi);

// Helper to reset stub state (not part of pigpio API)
void pigpio_stub_reset();
#endif

#ifdef __cplusplus
}
#endif

#if defined(__cplusplus) && defined(PIGPIOD_STUB_IMPL)
#include <vector>

struct PigpioWaveStubStats {
  unsigned allocated_cbs = 0;
  unsigned peak_cbs = 0;
  unsigned slot_count = 0;
  unsigned peak_slots = 0;
  unsigned live_count = 0;
  unsigned last_pad_percent = 0;
  unsigned max_slot_cbs = 0;
  unsigned wave_create_calls = 0;
  unsigned wave_create_pad_calls = 0;
  unsigned wave_delete_calls = 0;
  unsigned send_count = 0;
  unsigned one_shot_send_count = 0;
  unsigned sync_send_count = 0;
  unsigned stop_calls = 0;
};

void pigpio_stub_enable_finite_wave_pool(unsigned max_cbs, unsigned max_wave_ids);
void pigpio_stub_fail_next_op(const char* op, int rc);
PigpioWaveStubStats pigpio_stub_get_wave_stats();
std::vector<gpioPulse_t> pigpio_stub_get_wave_pulses(int wave_id);
int pigpio_stub_get_gpio_level(int pin);
#endif
#endif
