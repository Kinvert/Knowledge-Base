# Why a Microcontroller Resets When a Motor Starts

A motor start and a reboot at the same time do not prove a brownout. The supply can sag, the external reset pin can glitch, or firmware can miss a watchdog deadline. The useful result is a timeline that distinguishes these mechanisms. Work on a secured, current-limited **low-voltage** bench setup; don't stall a motor deliberately or defeat protection to reproduce the fault.

---

## Start with a power and reset timeline

Sketch the source, motor driver, logic regulator, and their return paths. Mark the regulator input and the MCU VDD pin. With the rotor initially stationary, back EMF is small; current rises according to winding resistance/inductance, PWM duty, and the driver's limits. A distant supply display will miss short local voltage dips.

1. **Preserve reset evidence.** Read the chip's reset-cause flags at the start of boot, before the framework clears them. Note that flags may be sticky, multiple causes may be set, and some resets do not drive the external reset pin. Check the exact chip manual.
2. **Trigger on motor enable.** Capture MCU VDD relative to local MCU ground and an enable marker with the pre-trigger interval intact. For repeated trials, capture reset pin or regulator input in another channel against the same marker. Keep all earth-referenced probe grounds at the same verified reference; use an appropriate differential instrument for voltage between distinct grounds.
3. **Compare times.** Did VDD cross the configured detector's threshold for long enough? Did external reset assert first? Did firmware stop servicing the watchdog long before the restart? Record differences between consecutive trials instead of assuming identical transients.
4. **Change one thing.** For example, reroute the common high-current return, then repeat with comparable load, supply, wiring length, and start command. Keep the original trace. A reboot disappearing once is weaker evidence than the suspected voltage dip changing with the intervention.

## Estimate before replacing parts

Suppose the additional current is 1.5 A and shared source/wiring resistance is 0.20 Ω. The resistive drop is about **0.30 V** at the shared node. The logic regulator may reject this or fall out of regulation; check its input headroom and load. For a *separate* hypothetical 100 µs current deficit of 0.30 A on a 100 µF capacitor, the ideal capacitive drop is $I\Delta t/C=0.30$ V, before ESR and inductance. These examples describe different mechanisms; don't blindly add them or assume a larger capacitor addresses a sustained overload.

---

## Match the symptom to the next measurement

| Observation | Candidate cause | Discriminating check |
|---|---|---|
| Regulator input collapses first | Supply current limit, cable resistance, shared path | Compare supply-terminal and board-input traces; inspect current-limit indication |
| Input stays in range, output dips | Regulator transient response, dropout under load, local decoupling | Measure input/output together and consult the device's load-step and capacitor requirements |
| VDD stable, external reset pulses | Coupling or a reset supervisor event | Inspect reset referenced at the chip, pulse width, and supervisor input |
| Clean rail/reset captures, watchdog flag set | Missed software deadline or blocked task | Correlate heartbeat and watchdog timeout; don't disable the watchdog as the fix |
| Apparent spikes change when probe lead moves | Measurement pickup | Repeat with short ground spring and probe tip shorted to its local reference |
| Unexpected restarts only during braking | Bus overvoltage from regeneration, not startup sag | Observe the bus during deceleration and check the driver's fault report |

**Acceptance:** record the fault evidence, the suspected mechanism, the modification, and repeated comparable starts with the corrected trace. State limits: a few successful starts at room temperature do not qualify the design across cable lengths, temperature, load, and battery state.

---

## Related notes and sources

- [[Oscilloscope Basics]], [[Current Sensor]], [[LDO]], [[Drive-Train Modeling for Balancing Robots]].
- [Espressif: fatal errors and brownout detector](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/fatal-errors.html) — example of a chip-specific brownout report; thresholds and reset semantics are not portable.
- [Tektronix: oscilloscope setup and grounding](https://www.tek.com/en/documents/primer/setting-and-using-oscilloscope).
