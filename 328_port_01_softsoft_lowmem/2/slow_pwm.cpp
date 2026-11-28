#include "slow_pwm.h"

#include <stdint.h>

namespace {
  constexpr uint8_t MAX_PWM_CHANNELS = 8;
  constexpr int DEFAULT_PWM_FREQUENCY = 100;
  constexpr int MAX_PWM_FREQUENCY = 1000;

  struct PwmChannel {
    uint8_t pin;
    uint8_t value;
    bool active;
    bool isOn;
  };

  PwmChannel channels[MAX_PWM_CHANNELS] = {};
  uint32_t pwmPeriodUs = 10000UL;
  uint32_t cycleStartUs = 0;

  inline void setOutput(PwmChannel &channel, bool high) {
    if (channel.isOn == high) return;
    digitalWrite(channel.pin, high ? HIGH : LOW);
    channel.isOn = high;
  }

  inline uint32_t highTimeUs(uint8_t value) {
    // Rounded integer scaling. 255 is handled specially to avoid a boundary
    // transition caused by rounding at the end of the period.
    return (uint32_t)((pwmPeriodUs * (uint32_t)value + 127UL) / 255UL);
  }

  inline bool outputShouldBeHigh(uint8_t value, uint32_t phaseUs) {
    if (value == 0) return false;
    if (value == 255) return true;
    return phaseUs < highTimeUs(value);
  }

  uint32_t currentPhase(uint32_t nowUs) {
    if (pwmPeriodUs == 0) return 0;

    const uint32_t elapsed = nowUs - cycleStartUs;
    if (elapsed >= pwmPeriodUs) {
      // Retain the original phase instead of shifting the PWM frame to the
      // time of a late loop pass. Any missed edges are corrected immediately.
      const uint32_t wholePeriods = elapsed / pwmPeriodUs;
      cycleStartUs += wholePeriods * pwmPeriodUs;
      return elapsed - wholePeriods * pwmPeriodUs;
    }
    return elapsed;
  }

  void synchronizeChannel(PwmChannel &channel, uint32_t phaseUs) {
    if (!channel.active) return;
    setOutput(channel, outputShouldBeHigh(channel.value, phaseUs));
  }
}

void slow_pwm_init(int frequency) {
  if (frequency <= 0) frequency = DEFAULT_PWM_FREQUENCY;
  if (frequency > MAX_PWM_FREQUENCY) frequency = MAX_PWM_FREQUENCY;

  uint32_t newPeriod = 1000000UL / (uint32_t)frequency;
  if (newPeriod == 0) newPeriod = 1;
  pwmPeriodUs = newPeriod;

  // Reinitialization is deterministic: release every old output to LOW and
  // clear the registry instead of leaving stale isOn/pin state behind.
  for (uint8_t i = 0; i < MAX_PWM_CHANNELS; ++i) {
    if (channels[i].active) {
      digitalWrite(channels[i].pin, LOW);
    }
    channels[i].pin = 0;
    channels[i].value = 0;
    channels[i].active = false;
    channels[i].isOn = false;
  }

  cycleStartUs = micros();
}

void slow_pwm_write(uint8_t pin, uint8_t value) {
  int8_t slot = -1;

  // Search for an existing pin first; otherwise remember the first free slot.
  for (uint8_t i = 0; i < MAX_PWM_CHANNELS; ++i) {
    if (channels[i].active && channels[i].pin == pin) {
      slot = (int8_t)i;
      break;
    }
    if (!channels[i].active && slot < 0) slot = (int8_t)i;
  }

  if (slot < 0) return; // registry full; never write outside the fixed array

  PwmChannel &channel = channels[(uint8_t)slot];
  if (!channel.active) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    channel.pin = pin;
    channel.value = value;
    channel.active = true;
    channel.isOn = false;
  } else {
    channel.value = value;
  }

  // Apply 0% and 100% immediately. For intermediate levels, synchronize to
  // the current phase so a write cannot create an overlong pulse.
  const uint32_t phaseUs = currentPhase(micros());
  synchronizeChannel(channel, phaseUs);
}

void slow_pwm_update() {
  if (pwmPeriodUs == 0) return;
  const uint32_t phaseUs = currentPhase(micros());

  // One pass only: compute each channel's desired state and write only on an
  // edge. This keeps loop cost bounded by the fixed channel count.
  for (uint8_t i = 0; i < MAX_PWM_CHANNELS; ++i) {
    synchronizeChannel(channels[i], phaseUs);
  }
}
