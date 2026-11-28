Worked for 5m 5s

The actual `slow_pwm` source revealed an important weakness in the previous controller: its effect engine was non-blocking, but its PWM engine could still lose timing accuracy whenever the main loop became busy.

I've integrated a repaired PWM implementation and re-audited the chain engine.

Complete revised project

Sketch + PWM implementation + header + installation notes

Ready for board testing

Download complete project — ZIP

Individual files:

Arduino sketch

slow_pwm.cpp

slow_pwm.h

### 1\. PWM audit

The original implementation had several weaknesses.

| Problem                           | Consequence                         | Correction                  |
| --------------------------------- | ----------------------------------- | --------------------------- |
| PWM timebase not reset in init    | Unpredictable initial phase         | Explicit initialization     |
| Missed periods reset phase to now | Accumulating timing drift           | Preserve original phase     |
| Two scans of all eight channels   | Unnecessary execution cost          | Single-pass update          |
| Asymmetric 0/255 handling         | Delayed full-brightness transitions | Immediate endpoint handling |
| No deterministic reinitialization | Stale pin states                    | Reset registered outputs    |
| Repeated digital writes           | Unnecessary GPIO overhead           | Write only on transitions   |

The revised implementation retains the original interface.

Importantly, it handles `micros()` rollover using unsigned arithmetic.

### 2\. A fundamental PWM limitation remains

At 100 Hz:

T=\\frac{1}{100}=10\\text{ ms}

At brightness value 1:

t_{ON}=\\frac{10\\text{ ms}}{255}\\approx39.2\\,\\mu s

A polling-based software PWM cannot reliably generate such short pulses if the main loop gets delayed by serial output, IR processing or other blocking operations.

I therefore made the controller service PWM at both the beginning and end of each update cycle.

This improves ordinary operating conditions but does not provide interrupt-level timing guarantees.

For production use, I would seriously consider hardware PWM. All six assigned pins on the Uno/Nano are hardware-PWM capable, although the carrier frequencies and possible IRremote timer conflicts need consideration.

### 3\. Chain operation audit

I also corrected an additional subtle issue.

The chain destination now has a separate runtime `chainOneShot` flag.

Previously, starting a destination effect as `ONE_SHOT` overwrote its stored mode. Consequently, a channel configured for Loop could unexpectedly remain in One-Shot mode after participating in a chain.

That is now separated:

* The destination runs once during the chain.

* Its original Loop/One-Shot preference remains unchanged.

* Its outgoing link remains intact.

* Its own next-effect selection controls the following transition.

Chain termination also now uses appropriate terminal output levels. Pulse, strobe, heartbeat and breathing finish dark instead of jumping back to full brightness during handoff.

Random Flash and Candle Flicker use ten random updates as one finite chain segment.

### 4\. Actual chain simulation

Passed host simulation

Two-hop execution

Channel 0 — Pulse

One complete ON/OFF cycle

Channel 1 — Heartbeat

Automatically started as a chain segment

Channel 2 — Pulse

Automatically started by Channel 1's outgoing link

I also verified that the EEPROM save operation preserves Channel 1's original Loop preference while it is temporarily running as a one-shot chain segment.

### 5\. Validation results

Host C++ compilation with `-Wall -Wextra -Wconversion -Wshadow -Wundef`.

PWM tests: intermediate brightness, 0%, 100%, delayed updates, rollover and reinitialization.

Two-hop chain execution.

EEPROM persistence of chain configuration and mode preservation.

Still outstanding: genuine AVR compilation and physical testing. I don't have an AVR toolchain or an Uno/Nano attached here, so the host simulations cannot establish actual GPIO timing or electrical performance.

My main remaining concern is PWM resolution at very low brightness, not the chain state machine. That is fundamentally constrained by the polling architecture.
