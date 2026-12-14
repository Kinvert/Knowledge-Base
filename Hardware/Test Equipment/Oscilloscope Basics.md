# Oscilloscope Basics

An oscilloscope records **voltage between two points versus time**. A meter can show a healthy 3.3 V average while a controller resets during a brief dip. A [[Logic Analyzers|logic analyzer]] can decode a bus during the event, but it cannot tell whether a marginal analog level crossed a particular chip's threshold. Choose an instrument for the question, not just for the connector.

---

## Capture one low-voltage event

**Question:** does the logic supply dip *before* the processor restarts? Use a current-limited, low-voltage bench setup with the mechanism secured. On an ordinary earth-referenced bench scope the channel ground clips are connected to each other and protective earth. Connect them only to the same verified circuit reference. Never attach one to a motor phase or switching node, lift protective earth, or assume a USB-connected instrument floats. This exercise is not for mains or inverter measurements.

1. Set a compensated 10× passive probe to 10× in the channel menu too. Check the probe on the instrument's square-wave calibrator; a rounded or peaked plateau suggests under- or over-compensation.
2. Probe VDD at the MCU decoupling capacitor relative to its nearby ground, using a short ground spring. Use DC coupling to retain the absolute rail voltage. AC coupling can make ripple easier to see but hides the DC level needed for a brownout diagnosis.
3. Put channel 2 on a low-voltage enable or firmware timing marker. Arm a **single acquisition** with a rising-edge trigger on enable and enough pre-trigger history to capture idle voltage. If enable timing is unpredictable, trigger directly on a falling VDD level; this only captures events that actually cross that threshold.
4. Start with a wide time window, then narrow it around the dip. At 10 MS/s, 100,000 samples cover 10 ms. A deep record lets you retain the lead-up without sacrificing time resolution. Check the *actual* acquisition rate after changing channels or timebase.
5. Save the waveform, scales, sample rate, probe factor, bandwidth limit, and probe locations. Measure minimum voltage **and duration**. Compare against the datasheet's voltage/time limits and the actual configured brownout level, not the height of a screen pixel.

---

## Which setting changes the answer?

| Control or tool | What it changes | Common false conclusion |
|---|---|---|
| Volts/div and offset | Visible range around the rail | A clipped dip is the true minimum |
| Time/div and memory | Duration and attainable sample rate | An event outside the record never occurred |
| Trigger level, slope, mode | Which event defines time zero | An auto-triggered sweep shows the intended event |
| Bandwidth limit | Analog frequencies reaching the ADC | A narrow spike is absent because it disappears with the limit on |
| Averaging | Reduces uncorrelated noise on repeated, aligned acquisitions | A rare transient cannot occur because it averaged away |
| Probe and return lead | Loading, pickup, and loop inductance | All observed ringing originates on the board |

**Sanity check for ringing:** repeat using a short reference connection; touch probe tip and ground to the *same* local ground while the load switches. A large signal even then points to pickup or reference problems. This is a diagnostic, not a calibration that can be subtracted blindly. If the objective is a fast edge, analog bandwidth matters as well as samples/s: a single-pole 20 MHz front end alone has roughly 17.5 ns rise time ($0.35/BW$).

---

## Related notes and sources

- [[Current Sensor]] — convert current to a voltage safely and understand what the waveform represents.
- [[Why a Microcontroller Resets When a Motor Starts]] — distinguish rail sag, reset-line glitches, and watchdogs.
- [Tektronix: setting up and using an oscilloscope](https://www.tek.com/en/documents/primer/setting-and-using-oscilloscope) — grounding, compensation, triggering, and measurement technique.
