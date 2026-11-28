// LEDController_Audited.ino
// Arduino Uno/Nano AVR target. Keeps the existing slow_pwm.h API and
// Arduino-IRremote Samsung receiver API used by the original sketch.

#include <Arduino.h>
#include <IRremote.h>
#include <EEPROM.h>
#include <stddef.h>
#include "slow_pwm.h"

namespace Config {
  constexpr uint8_t IR_PIN = 2;
  constexpr uint8_t PWM_PINS[6] = {3, 5, 6, 9, 10, 11};
  constexpr uint8_t CHANNEL_COUNT = 6;

  // Frequency is stored as centi-hertz: 100 == 1.00 Hz.
  constexpr uint16_t MIN_FREQ_100 = 10;    // 0.10 Hz
  constexpr uint16_t MAX_FREQ_100 = 5000;  // 50.00 Hz
  constexpr uint32_t FADE_UPDATE_MS = 20;
  constexpr uint32_t FLASH_INTERVAL_MS = 80;
  constexpr uint8_t FLASH_TOGGLES = 6;     // three complete off/on cycles
  constexpr uint8_t BRIGHTNESS_STEP = 16;
  constexpr uint8_t DUTY_STEP = 5;
  constexpr uint32_t SOURCE_WINDOW_MS = 600;
}

namespace RemoteKeys {
  enum : uint8_t {
    POWER = 0xE6,
    KEY_0 = 0x11, KEY_1 = 0x04, KEY_2 = 0x05,
    KEY_3 = 0x06, KEY_4 = 0x08, KEY_5 = 0x09,
    KEY_6 = 0x0A, KEY_7 = 0x0C,
    UP = 0x60, DOWN = 0x61, LEFT = 0x65, RIGHT = 0x62,
    OK = 0x68, MENU = 0x79, INFO = 0x1F,
    RED = 0x6C, GREEN = 0x14, YELLOW = 0x15, BLUE = 0x16,
    VOL_UP = 0x07, VOL_DOWN = 0x0B,
    CH_UP = 0x12, CH_DOWN = 0x10, CH_LIST = 0x6B,
    PLAY = 0x47, PAUSE = 0x4A, STOP = 0x46,
    REWIND = 0x45, FORWARD = 0x48,
    MUTE = 0x0F, SETTINGS = 0x1A, SUBTITLES = 0x25,
    SOURCE = 0x01, GUIDE = 0x4F,
    NETFLIX = 0xF3, PRIME_VIDEO = 0xF4
  };
}

enum class EffectType : uint8_t {
  NONE = 0, PULSE, FADE_IN_OUT, FADE_IN, FADE_OUT, BREATHING,
  STROBE, HEARTBEAT, RANDOM_FLASH, SAWTOOTH_UP, SAWTOOTH_DOWN,
  TRIANGLE, CANDLE_FLICKER, SMOOTH_RANDOM
};
enum class EffectMode : uint8_t { LOOPED = 0, ONE_SHOT = 1 };
enum class EffectState : uint8_t {
  STOPPED = 0, PAUSED, PULSE_ON, PULSE_OFF, FADE_UP, FADE_DOWN,
  STROBE_ON, STROBE_OFF, RUNNING
};

struct Effect {
  EffectType type;
  EffectMode mode;
  EffectState state;
  EffectState pausedState;

  uint16_t frequency100;
  uint8_t duty;
  uint8_t flicker;
  uint8_t linkedChannel;
  EffectType nextEffect;
  bool chainOneShot; // runtime-only; does not overwrite the user's saved mode

  uint16_t periodMs;
  uint16_t onMs;
  uint16_t offMs;
  uint16_t halfMs;
  uint32_t phaseAt;
  uint32_t nextAt;
  uint32_t pausedAt;
  uint16_t cycles;
  uint8_t stage;
  uint8_t randomStart;
  uint8_t randomTarget;
};

struct FlashState {
  bool active;
  bool pausedByFlash;
  bool bright;
  uint8_t channel;
  uint8_t savedOutput;
  uint8_t togglesRemaining;
  uint32_t nextToggle;
};

// -------------------- EEPROM format --------------------
// Five slots occupy 5 * 58 = 290 bytes on an Uno/Nano (1024-byte EEPROM).
constexpr uint8_t EEPROM_SLOTS = 5;
constexpr uint8_t SLOT_RED = 0;
constexpr uint8_t SLOT_GREEN = 1;
constexpr uint8_t SLOT_YELLOW = 2;
constexpr uint8_t SLOT_BLUE = 3;
constexpr uint8_t SLOT_DEFAULT = 4;
constexpr uint16_t SLOT_MAGIC = 0xA5A5; // retain the original magic for migration
constexpr uint16_t LEGACY_SLOT_MAGIC = 0xA5A5;
constexpr uint8_t LEGACY_SLOT_VERSION = 1;
constexpr uint8_t SLOT_VERSION = 2;
constexpr uint16_t EEPROM_BASE = 0;

struct __attribute__((packed)) PackedChannel {
  uint8_t brightness;
  uint8_t type;
  uint8_t mode;
  uint16_t frequency100;
  uint8_t duty;
  uint8_t flicker;
  uint8_t linked;
  uint8_t nextEffect;
};

struct __attribute__((packed)) SavedState {
  uint16_t magic;
  uint8_t version;
  PackedChannel channel[Config::CHANNEL_COUNT];
  uint8_t crc;
};

constexpr uint16_t SLOT_SIZE = sizeof(SavedState);
static_assert(sizeof(PackedChannel) == 9, "EEPROM channel layout changed");
static_assert(SLOT_SIZE == 58, "EEPROM record layout changed; bump SLOT_VERSION");

static uint8_t crc8(const SavedState &state) {
  const uint8_t *p = reinterpret_cast<const uint8_t *>(&state);
  uint8_t crc = 0;
  for (size_t i = 0; i < offsetof(SavedState, crc); ++i) {
    crc ^= p[i];
    for (uint8_t bit = 0; bit < 8; ++bit)
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

class LEDController {
public:
  LEDController()
    : selectedChannel(0), chaining(false), chainSource(-1),
      sourcePressValid(false), awaitingColor(false), sourcePressAt(0) {
    flash.active = false;
    flash.pausedByFlash = false;
    flash.channel = 0xFF;
    flash.savedOutput = 0;
    flash.togglesRemaining = 0;
    flash.nextToggle = 0;
    flash.bright = false;

    for (uint8_t i = 0; i < Config::CHANNEL_COUNT; ++i) {
      brightness[i] = 0;
      outputValue[i] = 0;
      effects[i].type = EffectType::NONE;
      effects[i].mode = EffectMode::LOOPED;
      effects[i].state = EffectState::STOPPED;
      effects[i].pausedState = EffectState::STOPPED;
      effects[i].frequency100 = 100;
      effects[i].duty = 50;
      effects[i].flicker = 50;
      effects[i].linkedChannel = 0xFF;
      effects[i].nextEffect = EffectType::PULSE;
      effects[i].chainOneShot = false;
      effects[i].periodMs = 1000;
      effects[i].onMs = 500;
      effects[i].offMs = 500;
      effects[i].halfMs = 500;
      effects[i].phaseAt = 0;
      effects[i].nextAt = 0;
      effects[i].pausedAt = 0;
      effects[i].cycles = 0;
      effects[i].stage = 0;
      effects[i].randomStart = 0;
      effects[i].randomTarget = 0;
    }
  }

  void begin() {
    Serial.begin(115200);
    printWelcomeMessage();

    slow_pwm_init(100);
    for (uint8_t i = 0; i < Config::CHANNEL_COUNT; ++i)
      writeOutput(i, 0, true);

    // Decorative effect randomness only; no analog input pin is commandeered.
    randomSeed(micros());

    IrReceiver.begin(Config::IR_PIN, DISABLE_LED_FEEDBACK);
    Serial.print(F("IR pin: "));
    Serial.println(Config::IR_PIN);

    if (slotExists(SLOT_DEFAULT)) {
      Serial.println(F("Restoring DEFAULT state"));
      restoreSlot(SLOT_DEFAULT, false);
    }

    startFlash(selectedChannel);
    Serial.println(F("Ready"));
  }

  void update() {
    // Service the software PWM at both ends of the loop. This reduces normal
    // polling latency, but cannot eliminate jitter during blocking operations.
    slow_pwm_update();
    updateEffects();
    updateFlash(millis());
    serviceIR();
    expireSourceWindow(millis());
    slow_pwm_update();
  }

private:
  Effect effects[Config::CHANNEL_COUNT];
  uint8_t brightness[Config::CHANNEL_COUNT];
  uint8_t outputValue[Config::CHANNEL_COUNT];
  uint8_t selectedChannel;
  bool chaining;
  int8_t chainSource;
  FlashState flash;

  bool sourcePressValid;
  bool awaitingColor;
  uint32_t sourcePressAt;

  // -------------------- Small helpers --------------------
  static bool due(uint32_t now, uint32_t deadline) {
    return (int32_t)(now - deadline) >= 0;
  }

  static uint8_t clamp8(int16_t value, uint8_t low, uint8_t high) {
    if (value < low) return low;
    if (value > high) return high;
    return (uint8_t)value;
  }

  static uint16_t clampFreq(uint32_t value) {
    if (value < Config::MIN_FREQ_100) return Config::MIN_FREQ_100;
    if (value > Config::MAX_FREQ_100) return Config::MAX_FREQ_100;
    return (uint16_t)value;
  }

  static bool validEffectType(uint8_t value) {
    return value <= (uint8_t)EffectType::SMOOTH_RANDOM;
  }

  static bool validNextEffect(uint8_t value) {
    return value >= (uint8_t)EffectType::PULSE &&
           value <= (uint8_t)EffectType::SMOOTH_RANDOM;
  }

  bool isRunning(const Effect &e) const {
    return e.type != EffectType::NONE &&
           e.state != EffectState::STOPPED &&
           e.state != EffectState::PAUSED;
  }

  bool isConfigured(const Effect &e) const {
    return e.type != EffectType::NONE;
  }

  // A configured outgoing link turns a cyclic effect into a chain segment:
  // finish one natural cycle, then hand control to the linked channel. Without
  // this rule the default LOOPED mode would repeat forever and never advance.
  // RANDOM_FLASH and CANDLE_FLICKER define one bounded chain segment as ten
  // random updates because they have no deterministic natural cycle.
  bool completesForChain(uint8_t channel, const Effect &e) const {
    const bool hasNext = e.linkedChannel < Config::CHANNEL_COUNT &&
                         e.linkedChannel != channel;
    return e.chainOneShot || e.mode == EffectMode::ONE_SHOT || hasNext;
  }

  void writeOutput(uint8_t channel, uint8_t value, bool force = false) {
    if (channel >= Config::CHANNEL_COUNT) return;
    if (!force && flash.active && flash.channel == channel) return;
    if (force || outputValue[channel] != value) {
      outputValue[channel] = value;
      slow_pwm_write(Config::PWM_PINS[channel], value);
    }
  }

  static const __FlashStringHelper *effectName(EffectType type) {
    switch (type) {
      case EffectType::NONE: return F("None");
      case EffectType::PULSE: return F("Pulse");
      case EffectType::FADE_IN_OUT: return F("Fade In/Out");
      case EffectType::FADE_IN: return F("Fade In");
      case EffectType::FADE_OUT: return F("Fade Out");
      case EffectType::BREATHING: return F("Breathing");
      case EffectType::STROBE: return F("Strobe");
      case EffectType::HEARTBEAT: return F("Heartbeat");
      case EffectType::RANDOM_FLASH: return F("Random Flash");
      case EffectType::SAWTOOTH_UP: return F("Sawtooth Up");
      case EffectType::SAWTOOTH_DOWN: return F("Sawtooth Down");
      case EffectType::TRIANGLE: return F("Triangle");
      case EffectType::CANDLE_FLICKER: return F("Candle Flicker");
      case EffectType::SMOOTH_RANDOM: return F("Smooth Random");
      default: return F("Invalid");
    }
  }

  static const __FlashStringHelper *modeName(EffectMode mode) {
    return mode == EffectMode::ONE_SHOT ? F("One-Shot") : F("Looped");
  }

  static const __FlashStringHelper *stateName(const Effect &e) {
    if (e.state == EffectState::PAUSED) return F("Paused");
    if (e.state == EffectState::STOPPED) return F("Stopped");
    return F("Running");
  }

  static void printFrequency(uint16_t frequency100) {
    Serial.print(frequency100 / 100);
    Serial.print('.');
    if ((frequency100 % 100) < 10) Serial.print('0');
    Serial.print(frequency100 % 100);
  }

  static void printPercent(uint8_t value) {
    const uint8_t percent = (uint8_t)((uint16_t)value * 100U / 255U);
    Serial.print(percent);
  }

  // -------------------- Effect timing and lifecycle --------------------
  void calculateTiming(Effect &e) {
    uint32_t period = 100000UL / e.frequency100;
    if (period < 20) period = 20;
    if (period > 10000) period = 10000;
    e.periodMs = (uint16_t)period;
    // Ramps need enough time to be visibly smooth even when the frequency
    // control is at its 50 Hz ceiling. Pulse/strobe timing still uses period.
    uint32_t half = period / 2U;
    if (half < 100U) half = 100U;
    e.halfMs = (uint16_t)half;

    uint32_t on = (period * e.duty + 50U) / 100U;
    if (on < 1) on = 1;
    if (on >= period) on = period - 1;
    e.onMs = (uint16_t)on;
    e.offMs = (uint16_t)(period - on);

    if (e.type == EffectType::STROBE) {
      e.onMs = 50;
      e.offMs = (period > 50U) ? (uint16_t)(period - 50U) : 50;
    }
  }

  void startEffect(uint8_t channel, EffectType type, EffectMode mode,
                   bool chainOneShot = false) {
    if (channel >= Config::CHANNEL_COUNT) return;
    if (flash.active && flash.channel == channel) finishFlash();

    Effect &e = effects[channel];
    if (type == EffectType::NONE) {
      stopEffect(channel);
      return;
    }

    e.type = type;
    e.mode = mode;
    e.chainOneShot = chainOneShot;
    e.state = EffectState::RUNNING;
    e.pausedState = EffectState::STOPPED;
    e.cycles = 0;
    e.stage = 0;
    calculateTiming(e);

    const uint32_t now = millis();
    e.phaseAt = now;
    e.nextAt = now;

    switch (type) {
      case EffectType::PULSE:
      case EffectType::HEARTBEAT:
        e.state = EffectState::PULSE_ON;
        writeOutput(channel, brightness[channel]);
        break;
      case EffectType::STROBE:
        e.state = EffectState::STROBE_ON;
        writeOutput(channel, brightness[channel]);
        break;
      case EffectType::FADE_IN:
      case EffectType::FADE_IN_OUT:
      case EffectType::TRIANGLE:
      case EffectType::SAWTOOTH_UP:
        e.state = EffectState::FADE_UP;
        writeOutput(channel, 0);
        break;
      case EffectType::FADE_OUT:
      case EffectType::SAWTOOTH_DOWN:
        e.state = EffectState::FADE_DOWN;
        writeOutput(channel, brightness[channel]);
        break;
      case EffectType::BREATHING:
        e.state = EffectState::RUNNING;
        writeOutput(channel, 0);
        break;
      case EffectType::RANDOM_FLASH:
        e.state = EffectState::RUNNING;
        e.nextAt = now + 50;
        e.randomTarget = (uint8_t)random(0L, (long)brightness[channel] + 1L);
        writeOutput(channel, e.randomTarget);
        break;
      case EffectType::CANDLE_FLICKER:
        e.state = EffectState::RUNNING;
        e.nextAt = now + 30;
        writeOutput(channel, brightness[channel]);
        break;
      case EffectType::SMOOTH_RANDOM:
        e.state = EffectState::RUNNING;
        e.randomStart = brightness[channel];
        e.randomTarget = (uint8_t)random(0L, (long)brightness[channel] + 1L);
        e.phaseAt = now;
        e.nextAt = now + Config::FADE_UPDATE_MS;
        writeOutput(channel, e.randomStart);
        break;
      default:
        e.type = EffectType::NONE;
        e.state = EffectState::STOPPED;
        writeOutput(channel, brightness[channel]);
        return;
    }

    Serial.print(F("Ch")); Serial.print(channel);
    Serial.print(F(" ")); Serial.print(effectName(type));
    Serial.print(F(" [")); Serial.print(modeName(mode));
    Serial.print(F("] ")); printFrequency(e.frequency100);
    Serial.println(F("Hz"));
  }

  void stopEffect(uint8_t channel) {
    if (channel >= Config::CHANNEL_COUNT) return;
    if (flash.active && flash.channel == channel) finishFlash();
    Effect &e = effects[channel];
    e.type = EffectType::NONE;
    e.state = EffectState::STOPPED;
    e.pausedState = EffectState::STOPPED;
    e.chainOneShot = false;
    e.cycles = 0;
    writeOutput(channel, brightness[channel]);
  }

  void pauseEffect(uint8_t channel, uint32_t now) {
    if (channel >= Config::CHANNEL_COUNT) return;
    Effect &e = effects[channel];
    if (!isRunning(e)) return;
    e.pausedState = e.state;
    e.state = EffectState::PAUSED;
    e.pausedAt = now;
  }

  void resumeEffect(uint8_t channel, uint32_t now) {
    if (channel >= Config::CHANNEL_COUNT) return;
    Effect &e = effects[channel];
    if (e.state != EffectState::PAUSED) return;
    const uint32_t pauseDuration = now - e.pausedAt;
    e.phaseAt += pauseDuration;
    e.nextAt += pauseDuration;
    e.state = e.pausedState;
    e.pausedState = EffectState::STOPPED;

    // Re-render the instantaneous state. This matters when brightness was
    // changed while paused, and also avoids a stale level after flash feedback.
    if (e.state == EffectState::PULSE_ON || e.state == EffectState::STROBE_ON)
      writeOutput(channel, brightness[channel]);
    else if (e.state == EffectState::PULSE_OFF || e.state == EffectState::STROBE_OFF)
      writeOutput(channel, 0);
    else {
      e.nextAt = now;
      if (outputValue[channel] > brightness[channel])
        writeOutput(channel, brightness[channel]);
    }
  }

  void completeEffect(uint8_t channel, uint8_t terminalOutput) {
    Effect &e = effects[channel];
    const uint8_t linked = e.linkedChannel;
    const EffectType next = e.nextEffect;

    Serial.print(F("Ch")); Serial.print(channel);
    Serial.print(F(" completed, cycles=")); Serial.println(e.cycles);

    // Manual brightness is the effect's base level, not its instantaneous
    // output. Keep it intact so a later effect/STOP/brightness adjustment can
    // reuse the user's setting; outputValue tracks the terminal PWM level.
    e.type = EffectType::NONE;
    e.state = EffectState::STOPPED;
    e.pausedState = EffectState::STOPPED;
    e.chainOneShot = false;
    writeOutput(channel, terminalOutput);

    if (linked < Config::CHANNEL_COUNT && linked != channel &&
        next != EffectType::NONE) {
      Serial.print(F(" -> Ch")); Serial.print(linked);
      Serial.print(F(" ")); Serial.println(effectName(next));
      // Preserve the destination's configured mode. The runtime flag makes
      // this chain invocation one-shot without changing its saved preference.
      const EffectMode destinationMode = effects[linked].mode;
      startEffect(linked, next, destinationMode, true);
    }
  }

  static uint8_t interpolate(uint8_t from, uint8_t to,
                             uint32_t elapsed, uint32_t duration) {
    if (duration == 0 || elapsed >= duration) return to;
    const int32_t difference = (int16_t)to - (int16_t)from;
    int32_t scaled = difference * (int32_t)elapsed;
    if (scaled >= 0) scaled += (int32_t)(duration / 2U);
    else scaled -= (int32_t)(duration / 2U);
    return (uint8_t)((int16_t)from + scaled / (int32_t)duration);
  }

  static uint8_t smoothstep255(uint32_t position, uint32_t duration) {
    if (duration == 0 || position >= duration) return 255;
    const uint32_t t = (position * 255U) / duration;
    const uint32_t t2 = (t * t) / 255U;
    const uint32_t eased = (t2 * (765U - 2U * t)) / 255U;
    return (uint8_t)(eased > 255U ? 255U : eased);
  }

  void updatePulse(uint8_t ch, Effect &e, uint32_t now) {
    const uint16_t interval = (e.state == EffectState::PULSE_ON) ? e.onMs : e.offMs;
    if ((uint32_t)(now - e.phaseAt) < interval) return;
    e.phaseAt = now;

    if (e.state == EffectState::PULSE_ON) {
      e.state = EffectState::PULSE_OFF;
      writeOutput(ch, 0);
    } else {
      ++e.cycles;
      if (completesForChain(ch, e)) {
        completeEffect(ch, 0);
      } else {
        e.state = EffectState::PULSE_ON;
        writeOutput(ch, brightness[ch]);
      }
    }
  }

  void updateStrobe(uint8_t ch, Effect &e, uint32_t now) {
    const uint16_t interval = (e.state == EffectState::STROBE_ON) ? e.onMs : e.offMs;
    if ((uint32_t)(now - e.phaseAt) < interval) return;
    e.phaseAt = now;

    if (e.state == EffectState::STROBE_ON) {
      e.state = EffectState::STROBE_OFF;
      writeOutput(ch, 0);
    } else {
      ++e.cycles;
      if (completesForChain(ch, e)) {
        completeEffect(ch, 0);
      } else {
        e.state = EffectState::STROBE_ON;
        writeOutput(ch, brightness[ch]);
      }
    }
  }

  void updateHeartbeat(uint8_t ch, Effect &e, uint32_t now) {
    uint16_t interval;
    switch (e.stage) {
      case 0: interval = e.onMs; break;       // first bright pulse
      case 1: interval = (e.onMs > 1) ? e.onMs / 2 : 1; break;
      case 2: interval = e.onMs; break;       // second bright pulse
      default: interval = e.offMs; break;     // long pause
    }
    if ((uint32_t)(now - e.phaseAt) < interval) return;
    e.phaseAt = now;

    if (e.stage == 0) {
      e.stage = 1;
      e.state = EffectState::PULSE_OFF;
      writeOutput(ch, 0);
    } else if (e.stage == 1) {
      e.stage = 2;
      e.state = EffectState::PULSE_ON;
      writeOutput(ch, brightness[ch]);
    } else if (e.stage == 2) {
      e.stage = 3;
      e.state = EffectState::PULSE_OFF;
      writeOutput(ch, 0);
    } else {
      ++e.cycles;
      if (completesForChain(ch, e)) {
        completeEffect(ch, 0);
      } else {
        e.stage = 0;
        e.state = EffectState::PULSE_ON;
        writeOutput(ch, brightness[ch]);
      }
    }
  }

  void updateRamp(uint8_t ch, Effect &e, uint32_t now) {
    if (!due(now, e.nextAt)) return;
    e.nextAt = now + Config::FADE_UPDATE_MS;

    const uint32_t elapsed = now - e.phaseAt;
    const uint32_t duration = e.halfMs;
    const uint8_t base = brightness[ch];

    if (e.type == EffectType::FADE_IN) {
      writeOutput(ch, interpolate(0, base, elapsed, duration));
      if (elapsed >= duration) completeEffect(ch, base);
      return;
    }
    if (e.type == EffectType::FADE_OUT) {
      writeOutput(ch, interpolate(base, 0, elapsed, duration));
      if (elapsed >= duration) completeEffect(ch, 0);
      return;
    }

    if (e.state == EffectState::FADE_UP) {
      writeOutput(ch, interpolate(0, base, elapsed, duration));
      if (elapsed >= duration) {
        e.phaseAt = now;
        if (e.type == EffectType::SAWTOOTH_UP) {
          ++e.cycles;
          if (completesForChain(ch, e)) {
            completeEffect(ch, base);
          } else {
            e.phaseAt = now;
            writeOutput(ch, 0);
          }
        } else {
          e.state = EffectState::FADE_DOWN;
          writeOutput(ch, base);
        }
      }
    } else { // FADE_DOWN
      writeOutput(ch, interpolate(base, 0, elapsed, duration));
      if (elapsed >= duration) {
        ++e.cycles;
        if (e.type == EffectType::SAWTOOTH_DOWN) {
          if (completesForChain(ch, e)) {
            completeEffect(ch, 0);
          } else {
            e.phaseAt = now;
            e.state = EffectState::FADE_DOWN;
            writeOutput(ch, base);
          }
        } else if (completesForChain(ch, e)) {
          completeEffect(ch, 0);
        } else {
          e.phaseAt = now;
          e.state = EffectState::FADE_UP;
          writeOutput(ch, 0);
        }
      }
    }
  }

  void updateBreathing(uint8_t ch, Effect &e, uint32_t now) {
    if (!due(now, e.nextAt)) return;
    e.nextAt = now + Config::FADE_UPDATE_MS;

    uint32_t elapsed = now - e.phaseAt;
    uint32_t period = e.periodMs;
    if (period < 200U) period = 200U;
    if (elapsed >= period) {
      ++e.cycles;
      if (completesForChain(ch, e)) {
        completeEffect(ch, 0);
        return;
      }
      // Preserve phase without running a catch-up loop.
      e.phaseAt = now;
      elapsed = 0;
    }

    const uint32_t half = (period > 1) ? period / 2U : 1U;
    const uint8_t amount = (elapsed < half)
      ? smoothstep255(elapsed, half)
      : smoothstep255(period - elapsed, period - half);
    const uint8_t value = (uint8_t)((uint16_t)brightness[ch] * amount / 255U);
    writeOutput(ch, value);
  }

  void updateRandomFlash(uint8_t ch, Effect &e, uint32_t now) {
    if (!due(now, e.nextAt)) return;
    uint16_t maxInterval = e.periodMs;
    if (maxInterval < 51) maxInterval = 51;
    e.nextAt = now + (uint32_t)random(50L, (long)maxInterval + 1L);
    e.randomTarget = (uint8_t)random(0L, (long)brightness[ch] + 1L);
    writeOutput(ch, e.randomTarget);
    ++e.cycles;
    if (completesForChain(ch, e) && e.cycles >= 10)
      completeEffect(ch, brightness[ch]);
  }

  void updateCandle(uint8_t ch, Effect &e, uint32_t now) {
    if (!due(now, e.nextAt)) return;
    e.nextAt = now + (uint32_t)random(30L, 101L);

    const uint8_t base = brightness[ch];
    const uint16_t range = (uint16_t)((uint16_t)base * e.flicker / 100U);
    const int16_t centre = (int16_t)base - (int16_t)(range / 2U);
    int16_t value;
    if (random(0L, 100L) < 5) {
      value = centre - (int16_t)random(0L, (long)range + 1L);
    } else {
      value = centre + (int16_t)random(0L, (long)(range / 2U) + 1L);
    }
    writeOutput(ch, clamp8(value, 0, base));

    ++e.cycles;
    if (completesForChain(ch, e) && e.cycles >= 10)
      completeEffect(ch, brightness[ch]);
  }

  void updateSmoothRandom(uint8_t ch, Effect &e, uint32_t now) {
    if (!due(now, e.nextAt)) return;
    e.nextAt = now + Config::FADE_UPDATE_MS;
    uint32_t duration = e.periodMs;
    if (duration < 100) duration = 100;
    const uint32_t elapsed = now - e.phaseAt;
    writeOutput(ch, interpolate(e.randomStart, e.randomTarget, elapsed, duration));
    if (elapsed >= duration) {
      ++e.cycles;
      if (completesForChain(ch, e)) {
        completeEffect(ch, e.randomTarget);
      } else {
        e.randomStart = e.randomTarget;
        e.randomTarget = (uint8_t)random(0L, (long)brightness[ch] + 1L);
        e.phaseAt = now;
      }
    }
  }

  void updateEffects() {
    for (uint8_t ch = 0; ch < Config::CHANNEL_COUNT; ++ch) {
      // A completion can start a linked effect on a later channel. Fetch time
      // per channel so that new phase timestamps are never in the future
      // relative to a stale loop-wide snapshot.
      const uint32_t now = millis();
      Effect &e = effects[ch];
      if (!isRunning(e)) continue;

      switch (e.type) {
        case EffectType::PULSE: updatePulse(ch, e, now); break;
        case EffectType::STROBE: updateStrobe(ch, e, now); break;
        case EffectType::HEARTBEAT: updateHeartbeat(ch, e, now); break;
        case EffectType::FADE_IN:
        case EffectType::FADE_OUT:
        case EffectType::FADE_IN_OUT:
        case EffectType::SAWTOOTH_UP:
        case EffectType::SAWTOOTH_DOWN:
        case EffectType::TRIANGLE:
          updateRamp(ch, e, now);
          break;
        case EffectType::BREATHING: updateBreathing(ch, e, now); break;
        case EffectType::RANDOM_FLASH: updateRandomFlash(ch, e, now); break;
        case EffectType::CANDLE_FLICKER: updateCandle(ch, e, now); break;
        case EffectType::SMOOTH_RANDOM: updateSmoothRandom(ch, e, now); break;
        default: break;
      }
    }
  }

  // -------------------- Flash feedback --------------------
  void finishFlash() {
    if (!flash.active) return;
    const uint8_t ch = flash.channel;
    const uint8_t restoreValue = flash.savedOutput;
    const bool resume = flash.pausedByFlash;
    flash.active = false;
    flash.pausedByFlash = false;
    flash.channel = 0xFF;

    if (ch < Config::CHANNEL_COUNT) {
      writeOutput(ch, restoreValue, true);
      if (resume) resumeEffect(ch, millis());
    }
  }

  void startFlash(uint8_t channel) {
    if (channel >= Config::CHANNEL_COUNT) return;
    if (flash.active) finishFlash();

    const uint32_t now = millis();
    const bool wasRunning = isRunning(effects[channel]);
    const uint8_t previousOutput = outputValue[channel];
    if (wasRunning) pauseEffect(channel, now);

    flash.active = true;
    flash.pausedByFlash = wasRunning;
    flash.channel = channel;
    flash.savedOutput = previousOutput;
    flash.togglesRemaining = Config::FLASH_TOGGLES;
    flash.bright = true;
    flash.nextToggle = now + Config::FLASH_INTERVAL_MS;
    writeOutput(channel, 255, true);
  }

  void updateFlash(uint32_t now) {
    if (!flash.active || !due(now, flash.nextToggle)) return;
    if (flash.togglesRemaining) {
      flash.bright = !flash.bright;
      --flash.togglesRemaining;
      writeOutput(flash.channel, flash.bright ? 255 : 0, true);
      flash.nextToggle = now + Config::FLASH_INTERVAL_MS;
    } else {
      finishFlash();
    }
  }

  // -------------------- Brightness and parameters --------------------
  void setBrightness(uint8_t channel, uint8_t value) {
    if (channel >= Config::CHANNEL_COUNT) return;
    if (flash.active && flash.channel == channel) finishFlash();
    brightness[channel] = value;

    Effect &e = effects[channel];
    if (e.state == EffectState::PAUSED && e.type == EffectType::SMOOTH_RANDOM) {
      if (e.randomStart > value) e.randomStart = value;
      if (e.randomTarget > value) e.randomTarget = value;
    }
    if (isRunning(e)) {
      const EffectType type = e.type;
      const EffectMode mode = e.mode;
      const bool chainOneShot = e.chainOneShot;
      startEffect(channel, type, mode, chainOneShot);
    } else if (e.state != EffectState::PAUSED) {
      writeOutput(channel, value);
    }
  }

  void adjustBrightness(int32_t steps) {
    const int32_t value = (int32_t)brightness[selectedChannel] +
                          steps * (int32_t)Config::BRIGHTNESS_STEP;
    const uint8_t next = (value < 0) ? 0 : (value > 255 ? 255 : (uint8_t)value);
    if (next == brightness[selectedChannel]) {
      startFlash(selectedChannel);
      return;
    }
    setBrightness(selectedChannel, next);
    Serial.print(F("Ch")); Serial.print(selectedChannel);
    Serial.print(F(" brightness ")); Serial.print(next);
    Serial.print('/'); Serial.print(255); Serial.print(F(" ("));
    printPercent(next); Serial.println(F("%)"));
  }

  void adjustDuty(int8_t direction) {
    Effect &e = effects[selectedChannel];
    e.duty = clamp8((int16_t)((int16_t)e.duty + (int16_t)direction * Config::DUTY_STEP), 1, 99);
    if ((isRunning(e) || e.state == EffectState::PAUSED) &&
        (e.type == EffectType::PULSE || e.type == EffectType::HEARTBEAT)) {
      calculateTiming(e);
      e.phaseAt = (e.state == EffectState::PAUSED) ? e.pausedAt : millis();
    }
    Serial.print(F("Ch")); Serial.print(selectedChannel);
    Serial.print(F(" duty ")); Serial.print(e.duty); Serial.println('%');
  }

  void adjustFlicker(int8_t direction) {
    Effect &e = effects[selectedChannel];
    e.flicker = clamp8((int16_t)((int16_t)e.flicker + (int16_t)direction * 10), 0, 100);
    Serial.print(F("Ch")); Serial.print(selectedChannel);
    Serial.print(F(" flicker ")); Serial.print(e.flicker); Serial.println('%');
  }

  static uint32_t scalePhase(uint32_t elapsed, uint32_t oldDuration,
                            uint32_t newDuration) {
    if (oldDuration == 0) return 0;
    if (elapsed >= oldDuration) return newDuration;
    return (elapsed * newDuration + oldDuration / 2U) / oldDuration;
  }

  void adjustFrequency(uint8_t channel, int8_t direction) {
    if (channel >= Config::CHANNEL_COUNT) return;
    if (flash.active && flash.channel == channel) finishFlash();
    Effect &e = effects[channel];
    const uint32_t now = millis();
    const bool paused = e.state == EffectState::PAUSED;
    const uint32_t referenceNow = paused ? e.pausedAt : now;
    const uint32_t elapsed = referenceNow - e.phaseAt;
    const uint16_t oldPeriod = e.periodMs;
    const uint16_t oldHalf = e.halfMs;

    uint32_t value = e.frequency100;
    if (direction > 0) value = (value * 11U + 5U) / 10U;
    else value = (value * 10U + 5U) / 11U;
    e.frequency100 = clampFreq(value);
    calculateTiming(e);

    if (isRunning(e) || paused) {
      switch (e.type) {
        case EffectType::FADE_IN:
        case EffectType::FADE_OUT:
        case EffectType::FADE_IN_OUT:
        case EffectType::SAWTOOTH_UP:
        case EffectType::SAWTOOTH_DOWN:
        case EffectType::TRIANGLE:
          e.phaseAt = referenceNow - scalePhase(elapsed, oldHalf, e.halfMs);
          e.nextAt = referenceNow;
          break;
        case EffectType::BREATHING: {
          const uint32_t oldCycle = oldPeriod < 200U ? 200U : oldPeriod;
          const uint32_t newCycle = e.periodMs < 200U ? 200U : e.periodMs;
          e.phaseAt = referenceNow - scalePhase(elapsed, oldCycle, newCycle);
          e.nextAt = referenceNow;
          break;
        }
        case EffectType::SMOOTH_RANDOM: {
          const uint32_t oldRamp = oldPeriod < 100U ? 100U : oldPeriod;
          const uint32_t newRamp = e.periodMs < 100U ? 100U : e.periodMs;
          e.phaseAt = referenceNow - scalePhase(elapsed, oldRamp, newRamp);
          e.nextAt = referenceNow;
          break;
        }
        case EffectType::RANDOM_FLASH:
        case EffectType::CANDLE_FLICKER:
          e.nextAt = referenceNow;
          break;
        default:
          // Pulse, heartbeat and strobe retain their current on/off stage;
          // restarting that stage's timer avoids a sudden immediate edge.
          e.phaseAt = referenceNow;
          break;
      }
    }
    Serial.print(F("Ch")); Serial.print(channel);
    Serial.print(F(" frequency ")); printFrequency(e.frequency100);
    Serial.println(F("Hz"));
  }

  void toggleEffectMode(uint8_t channel) {
    if (channel >= Config::CHANNEL_COUNT) return;
    Effect &e = effects[channel];
    e.mode = (e.mode == EffectMode::LOOPED)
      ? EffectMode::ONE_SHOT : EffectMode::LOOPED;
    Serial.print(F("Ch")); Serial.print(channel);
    Serial.print(F(" mode ")); Serial.println(modeName(e.mode));
  }

  void cycleEffect(uint8_t channel, int8_t direction) {
    if (channel >= Config::CHANNEL_COUNT) return;
    if (flash.active && flash.channel == channel) finishFlash();
    int16_t index = (int16_t)effects[channel].type + direction;
    const int16_t maxIndex = (int16_t)EffectType::SMOOTH_RANDOM;
    if (index > maxIndex) index = 0;
    if (index < 0) index = maxIndex;
    startEffect(channel, (EffectType)index, effects[channel].mode);
  }

  // -------------------- EEPROM helpers --------------------
  uint16_t slotAddress(uint8_t slot) const {
    return EEPROM_BASE + (uint16_t)slot * SLOT_SIZE;
  }

  bool slotInRange(uint8_t slot) const {
    if (slot >= EEPROM_SLOTS) return false;
    return (uint32_t)slotAddress(slot) + SLOT_SIZE <= (uint32_t)EEPROM.length();
  }

  bool writeSlot(uint8_t slot, const SavedState &state) {
    if (!slotInRange(slot)) return false;
    const uint16_t address = slotAddress(slot);
    const uint8_t *p = reinterpret_cast<const uint8_t *>(&state);

    // Invalidate the record first. Write payload + CRC, then commit the magic
    // bytes last so an interrupted update cannot appear to be a valid record.
    EEPROM.update((int)address, 0);
    EEPROM.update((int)(address + 1U), 0);
    for (uint16_t i = 2; i < SLOT_SIZE; ++i)
      EEPROM.update((int)(address + i), p[i]);
    EEPROM.update((int)address, p[0]);
    EEPROM.update((int)(address + 1U), p[1]);
    return true;
  }

  bool readSlot(uint8_t slot, SavedState &state) const {
    if (!slotInRange(slot)) return false;
    uint8_t *p = reinterpret_cast<uint8_t *>(&state);
    const uint16_t address = slotAddress(slot);
    for (uint16_t i = 0; i < SLOT_SIZE; ++i)
      p[i] = EEPROM.read((int)(address + i));

    if (state.magic == LEGACY_SLOT_MAGIC &&
        state.version == LEGACY_SLOT_VERSION) {
      // Version 1 used an additive checksum. Accept it so presets saved by
      // the previous sketch survive this upgrade; the next save migrates it.
      const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&state);
      uint16_t sum = 0;
      for (size_t i = 0; i < offsetof(SavedState, crc); ++i) sum += bytes[i];
      if ((uint8_t)sum != state.crc) return false;
    } else if (state.magic == SLOT_MAGIC && state.version == SLOT_VERSION) {
      if (crc8(state) != state.crc) return false;
    } else {
      return false;
    }

    for (uint8_t ch = 0; ch < Config::CHANNEL_COUNT; ++ch) {
      const PackedChannel &pc = state.channel[ch];
      if (!validEffectType(pc.type) || pc.mode > (uint8_t)EffectMode::ONE_SHOT)
        return false;
      if (pc.frequency100 < Config::MIN_FREQ_100 ||
          pc.frequency100 > Config::MAX_FREQ_100 ||
          pc.duty < 1 || pc.duty > 99 || pc.flicker > 100)
        return false;
      if (pc.linked != 0xFF && pc.linked >= Config::CHANNEL_COUNT)
        return false;
      if (!validNextEffect(pc.nextEffect)) return false;
    }
    return true;
  }

  bool slotExists(uint8_t slot) const {
    SavedState state;
    return readSlot(slot, state);
  }

  void buildSavedState(SavedState &state) const {
    state.magic = SLOT_MAGIC;
    state.version = SLOT_VERSION;
    for (uint8_t ch = 0; ch < Config::CHANNEL_COUNT; ++ch) {
      const Effect &e = effects[ch];
      PackedChannel &pc = state.channel[ch];
      pc.brightness = brightness[ch];
      pc.type = (uint8_t)e.type;
      pc.mode = (uint8_t)e.mode;
      pc.frequency100 = e.frequency100;
      pc.duty = e.duty;
      pc.flicker = e.flicker;
      pc.linked = e.linkedChannel;
      pc.nextEffect = (uint8_t)e.nextEffect;
    }
    state.crc = crc8(state);
  }

  void saveCurrentToSlot(uint8_t slot) {
    SavedState state;
    buildSavedState(state);
    if (!writeSlot(slot, state)) {
      Serial.println(F("EEPROM slot out of range"));
      startFlash(selectedChannel);
      return;
    }
    SavedState verify;
    if (!readSlot(slot, verify)) {
      Serial.println(F("EEPROM verify failed"));
      startFlash(selectedChannel);
      return;
    }
    Serial.print(F("Saved slot ")); Serial.println(slot);
    startFlash(selectedChannel);
  }

  void restoreSlot(uint8_t slot, bool feedback = true) {
    SavedState state;
    if (!readSlot(slot, state)) {
      Serial.print(F("No valid state in slot ")); Serial.println(slot);
      if (feedback) startFlash(selectedChannel);
      return;
    }

    if (flash.active) finishFlash();
    for (uint8_t ch = 0; ch < Config::CHANNEL_COUNT; ++ch) {
      const PackedChannel &pc = state.channel[ch];
      Effect &e = effects[ch];

      brightness[ch] = pc.brightness;
      e.type = (EffectType)pc.type;
      e.mode = (EffectMode)pc.mode;
      e.chainOneShot = false;
      e.frequency100 = pc.frequency100;
      e.duty = pc.duty;
      e.flicker = pc.flicker;
      e.linkedChannel = pc.linked;
      e.nextEffect = (EffectType)pc.nextEffect;
      e.state = EffectState::STOPPED;
      e.pausedState = EffectState::STOPPED;
      e.cycles = 0;
      e.stage = 0;
      calculateTiming(e);

      if (e.type == EffectType::NONE) {
        // Do not call stopEffect() here: there is no saved runtime brightness
        // to restore, and doing so used to overwrite the EEPROM brightness.
        writeOutput(ch, brightness[ch]);
      } else {
        startEffect(ch, e.type, e.mode);
      }
    }

    Serial.print(F("Restored slot ")); Serial.println(slot);
    if (feedback) startFlash(selectedChannel);
  }

  // -------------------- Remote control --------------------
  bool decodeDigit(uint8_t cmd, uint8_t &digit) const {
    switch (cmd) {
      case RemoteKeys::KEY_0: digit = 0; return true;
      case RemoteKeys::KEY_1: digit = 1; return true;
      case RemoteKeys::KEY_2: digit = 2; return true;
      case RemoteKeys::KEY_3: digit = 3; return true;
      case RemoteKeys::KEY_4: digit = 4; return true;
      case RemoteKeys::KEY_5: digit = 5; return true;
      default: return false;
    }
  }

  void handleDigit(uint8_t digit) {
    if (digit >= Config::CHANNEL_COUNT) return;
    if (chaining) {
      if (chainSource >= 0 && chainSource < Config::CHANNEL_COUNT) {
        Effect &source = effects[(uint8_t)chainSource];
        if ((uint8_t)chainSource == digit) {
          source.linkedChannel = 0xFF;
          Serial.print(F("Chain cleared for Ch")); Serial.println(chainSource);
        } else {
          source.linkedChannel = digit;
          Serial.print(F("Chain Ch")); Serial.print(chainSource);
          Serial.print(F(" -> Ch")); Serial.print(digit);
          Serial.print(F(" using ")); Serial.println(effectName(source.nextEffect));
        }
      }
      chaining = false;
      chainSource = -1;
      return;
    }

    selectedChannel = digit;
    Serial.print(F("Selected Ch")); Serial.print(selectedChannel);
    Serial.print(F(" pin ")); Serial.println(Config::PWM_PINS[selectedChannel]);
    startFlash(selectedChannel);
  }

  void handleColor(uint8_t cmd, bool save) {
    uint8_t slot = 0xFF;
    if (cmd == RemoteKeys::RED) slot = SLOT_RED;
    else if (cmd == RemoteKeys::GREEN) slot = SLOT_GREEN;
    else if (cmd == RemoteKeys::YELLOW) slot = SLOT_YELLOW;
    else if (cmd == RemoteKeys::BLUE) slot = SLOT_BLUE;
    if (slot == 0xFF) return;
    if (save) saveCurrentToSlot(slot);
    else restoreSlot(slot);
  }

  void processSamsungCommand(uint8_t cmd) {
    uint8_t digit;
    if (decodeDigit(cmd, digit)) {
      sourcePressValid = false;
      awaitingColor = false;
      handleDigit(digit);
      return;
    }

    // A non-SOURCE/non-colour key breaks the double-SOURCE sequence.
    if (cmd != RemoteKeys::SOURCE && cmd != RemoteKeys::RED &&
        cmd != RemoteKeys::GREEN && cmd != RemoteKeys::YELLOW &&
        cmd != RemoteKeys::BLUE) {
      sourcePressValid = false;
      awaitingColor = false;
    }

    switch (cmd) {
      case RemoteKeys::VOL_UP: adjustBrightness(+1); break;
      case RemoteKeys::VOL_DOWN: adjustBrightness(-1); break;
      case RemoteKeys::MUTE:
        setBrightness(selectedChannel,
          brightness[selectedChannel] == 0 ? 127 : 0);
        Serial.print(F("Mute Ch")); Serial.println(selectedChannel);
        break;

      case RemoteKeys::UP:
      case RemoteKeys::DOWN:
        if (chaining && chainSource >= 0 && chainSource < Config::CHANNEL_COUNT) {
          Effect &e = effects[(uint8_t)chainSource];
          int16_t next = (int16_t)((int16_t)e.nextEffect +
                         (cmd == RemoteKeys::UP ? 1 : -1));
          if (next > (int16_t)EffectType::SMOOTH_RANDOM)
            next = (int16_t)EffectType::PULSE;
          if (next < (int16_t)EffectType::PULSE)
            next = (int16_t)EffectType::SMOOTH_RANDOM;
          e.nextEffect = (EffectType)next;
          Serial.print(F("Next effect Ch")); Serial.print(chainSource);
          Serial.print(F(" ")); Serial.println(effectName(e.nextEffect));
        }
        break;

      case RemoteKeys::LEFT:
      case RemoteKeys::RIGHT: {
        const uint8_t target = (chaining && chainSource >= 0)
          ? (uint8_t)chainSource : selectedChannel;
        adjustFrequency(target, cmd == RemoteKeys::RIGHT ? 1 : -1);
        break;
      }

      case RemoteKeys::OK:
        toggleEffectMode(selectedChannel);
        break;

      case RemoteKeys::CH_UP:
      case RemoteKeys::CH_DOWN:
        if (effects[selectedChannel].type == EffectType::CANDLE_FLICKER)
          adjustFlicker(cmd == RemoteKeys::CH_UP ? 1 : -1);
        else
          adjustDuty(cmd == RemoteKeys::CH_UP ? 1 : -1);
        break;

      case RemoteKeys::REWIND:
      case RemoteKeys::FORWARD:
        cycleEffect(selectedChannel, cmd == RemoteKeys::FORWARD ? 1 : -1);
        break;

      case RemoteKeys::PLAY:
        startEffect(selectedChannel, EffectType::FADE_OUT, EffectMode::ONE_SHOT);
        break;

      case RemoteKeys::STOP:
        if (isConfigured(effects[selectedChannel])) stopEffect(selectedChannel);
        break;

      case RemoteKeys::PAUSE: {
        if (flash.active && flash.channel == selectedChannel) finishFlash();
        Effect &e = effects[selectedChannel];
        if (e.state == EffectState::PAUSED) {
          resumeEffect(selectedChannel, millis());
          Serial.print(F("Resumed Ch")); Serial.println(selectedChannel);
        } else if (isRunning(e)) {
          pauseEffect(selectedChannel, millis());
          Serial.print(F("Paused Ch")); Serial.println(selectedChannel);
        }
        break;
      }

      case RemoteKeys::CH_LIST:
        chaining = true;
        chainSource = (int8_t)selectedChannel;
        Serial.print(F("Select chain target for Ch"));
        Serial.println(selectedChannel);
        startFlash(selectedChannel);
        break;

      case RemoteKeys::INFO: printChannelStatus(selectedChannel); break;
      case RemoteKeys::MENU: printAllChannelsStatus(); break;
      case RemoteKeys::GUIDE: printEffectsList(); break;

      case RemoteKeys::SOURCE: {
        const uint32_t now = millis();
        if (sourcePressValid && (uint32_t)(now - sourcePressAt) <= Config::SOURCE_WINDOW_MS) {
          saveCurrentToSlot(SLOT_DEFAULT);
          sourcePressValid = false;
          awaitingColor = false;
        } else {
          sourcePressValid = true;
          awaitingColor = true;
          sourcePressAt = now;
          Serial.println(F("Press a colour key to save"));
          startFlash(selectedChannel);
        }
        break;
      }

      case RemoteKeys::RED:
      case RemoteKeys::GREEN:
      case RemoteKeys::YELLOW:
      case RemoteKeys::BLUE: {
        const uint32_t now = millis();
        const bool save = awaitingColor && sourcePressValid &&
          (uint32_t)(now - sourcePressAt) <= Config::SOURCE_WINDOW_MS;
        handleColor(cmd, save);
        sourcePressValid = false;
        awaitingColor = false;
        break;
      }

      default:
        break;
    }
  }

  void serviceIR() {
    if (!IrReceiver.decode()) return;
    if (IrReceiver.decodedIRData.protocol == SAMSUNG &&
        IrReceiver.decodedIRData.address == 0x7) {
      const uint8_t cmd = (uint8_t)IrReceiver.decodedIRData.command;
      Serial.print(F("IR 0x")); Serial.println(cmd, HEX);
      processSamsungCommand(cmd);
    }
    IrReceiver.resume();
  }

  void expireSourceWindow(uint32_t now) {
    if (sourcePressValid &&
        (uint32_t)(now - sourcePressAt) > Config::SOURCE_WINDOW_MS) {
      sourcePressValid = false;
      awaitingColor = false;
    }
  }

  // -------------------- Status output --------------------
  void printChannelStatus(uint8_t ch) {
    if (ch >= Config::CHANNEL_COUNT) return;
    const Effect &e = effects[ch];
    Serial.print(F("Ch")); Serial.print(ch);
    Serial.print(F(" pin ")); Serial.println(Config::PWM_PINS[ch]);
    Serial.print(F("Brightness ")); Serial.print(brightness[ch]);
    Serial.print(F("/255 (")); printPercent(brightness[ch]); Serial.println(F("%)"));
    Serial.print(F("Effect ")); Serial.print(effectName(e.type));
    Serial.print(F(" [")); Serial.print(modeName(e.mode)); Serial.println(']');
    if (e.type != EffectType::NONE) {
      Serial.print(F("Frequency ")); printFrequency(e.frequency100); Serial.println(F("Hz"));
      Serial.print(F("State ")); Serial.println(stateName(e));
      Serial.print(F("Cycles ")); Serial.println(e.cycles);
      if (e.type == EffectType::PULSE || e.type == EffectType::HEARTBEAT) {
        Serial.print(F("Duty ")); Serial.print(e.duty);
        Serial.print(F("% on=")); Serial.print(e.onMs);
        Serial.print(F("ms off=")); Serial.print(e.offMs); Serial.println(F("ms"));
      } else if (e.type == EffectType::CANDLE_FLICKER) {
        Serial.print(F("Flicker ")); Serial.print(e.flicker); Serial.println('%');
      }
    }
    if (e.linkedChannel < Config::CHANNEL_COUNT && e.linkedChannel != ch) {
      Serial.print(F("Chain: after one cycle -> Ch"));
      Serial.print(e.linkedChannel); Serial.print(F(" "));
      Serial.println(effectName(e.nextEffect));
    }
  }

  void printAllChannelsStatus() {
    Serial.print(F("Selected Ch")); Serial.println(selectedChannel);
    for (uint8_t ch = 0; ch < Config::CHANNEL_COUNT; ++ch) {
      const Effect &e = effects[ch];
      Serial.print(F("Ch")); Serial.print(ch);
      Serial.print(F(" ")); Serial.print(brightness[ch]);
      Serial.print(F("/255 ")); Serial.print(effectName(e.type));
      if (e.type != EffectType::NONE) {
        Serial.print(F(" ")); Serial.print(modeName(e.mode));
        Serial.print(F(" ")); printFrequency(e.frequency100);
        Serial.print(F("Hz ")); Serial.print(stateName(e));
      }
      Serial.println();
    }
  }

  void printEffectsList() {
    Serial.println(F("Effects: 0 None, 1 Pulse, 2 Fade In/Out, 3 Fade In,"));
    Serial.println(F("4 Fade Out, 5 Breathing, 6 Strobe, 7 Heartbeat,"));
    Serial.println(F("8 Random Flash, 9 Sawtooth Up, 10 Sawtooth Down,"));
    Serial.println(F("11 Triangle, 12 Candle Flicker, 13 Smooth Random"));
    Serial.println(F("REWIND/FORWARD cycles effects."));
  }

  void printWelcomeMessage() {
    Serial.println(F("\nArduino LED Controller - audited build"));
    Serial.println(F("0-5 select channel | VOL +/- brightness | MUTE toggle"));
    Serial.println(F("LEFT/RIGHT frequency | CH +/- duty or flicker"));
    Serial.println(F("REWIND/FWD effect | OK loop/one-shot | PLAY fade-out | PAUSE | STOP"));
    Serial.println(F("CH LIST, UP/DOWN selects next effect, digit sets target"));
    Serial.println(F("CH LIST + source digit clears that channel's link"));
    Serial.println(F("Linked effects advance after one natural cycle"));
    Serial.println(F("INFO/MENU/GUIDE status"));
    Serial.println(F("SOURCE + colour saves | colour restores"));
    Serial.println(F("Double SOURCE saves DEFAULT power-on state"));
  }
};

LEDController controller;

void setup() {
  controller.begin();
}

void loop() {
  controller.update();
}
