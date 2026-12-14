# Current Sensor

A current sensor converts charge flow in a **specific conductor** into a measurable signal. Before selecting one, specify *which* current: battery current, DC bus current, individual motor-phase current, or the peak through a switch. Two sensors can both be accurate and disagree because PWM recirculation bypasses one of them.

---

## Select the sensing point

| Method | Can measure DC? | Strength | Constraint to check |
|---|---|---|---|
| Low-side shunt + amplifier | Yes | Simple common-mode range | Lifts the load return; another ground path can bypass it |
| High-side shunt + amplifier | Yes | Preserves load ground and measures supply current | Amplifier must tolerate bus common mode, including transients |
| In-line phase shunt | Yes | Direct phase feedback for [[FOC]] | High common-mode steps; settling and ADC timing matter |
| Hall-effect sensor | Yes | Can provide galvanic isolation and bidirectional sensing | Offset, drift, bandwidth, and the device's actual isolation rating |
| Current transformer | No steady DC | Isolated AC measurement | Saturation, frequency response, and specified burden; don't open an energized CT secondary |

A shunt dissipates power; it is not an ideal wire. Kelvin sense traces go directly to the resistor's sense points so load-current voltage drop in copper is not counted. A differential amplifier is not necessarily an **isolated** amplifier. For [[Oscilloscope Basics|bench measurements]], observe the amplifier's ground-referenced output rather than putting two grounded clips across a high-side shunt.

---

## Worked ADC budget: a bidirectional motor supply

Assume an illustrative ±5 A range, a 10 mΩ shunt, gain 20 V/V, a 1.65 V reference offset, and a 0–3.3 V, 12-bit ADC. The transfer function is $V_o=1.65+I R_s G$. Positive current is defined from supply to load.

- At +5 A the shunt drops 50 mV, the amplifier outputs 2.65 V, and the resistor dissipates $I^2R=0.25$ W. Check thermal derating and peak overload, not only nominal wattage.
- At −5 A the output is 0.65 V. Check output swing and input common-mode limits; the arithmetic alone does not establish that the amplifier works there.
- An ideal ADC step is $3.3/4096=0.806$ mV, or **4.03 mA/count** at this gain. That is resolution, not accuracy. A 1 mV **input-referred** offset alone looks like 100 mA through this shunt.
- Calibrate zero with verified zero current; check sign and gain with a known load in range. Repeat at operating temperature. A saturated output cannot be repaired by subtracting the zero-current offset.

---

## PWM is also a sampling problem

For average battery load, average bus-current samples over complete PWM periods. For torque control, sample the *phase* current at a valid point in the switch cycle. Switching spikes, amplifier recovery, dead time, and too-short conduction windows can corrupt a perfectly quiet-looking ADC stream. A DC bus reading need not equal instantaneous winding current, especially during freewheeling or regeneration.

**Diagnostic:** if the logged current is almost constant but the motor controller trips, capture the sensor output against a PWM timing marker. Compare raw waveform, ADC sample instant, and software average. If peaks exist only between samples, widening the plotted y-axis is not the fix. Conversely, one narrow amplifier transient is not proof that winding current reached the equivalent DC value.

---

## Related notes and sources

- [[FOC]], [[H-Bridge]], [[Motor Controllers]] — distinguish phase currents used for control from bus current used for power accounting.
- [[Why a Microcontroller Resets When a Motor Starts]] — correlate load demand with logic-rail voltage.
- [TI INA240 datasheet](https://www.ti.com/lit/ds/symlink/ina240.pdf) — worked example of common-mode limits, reference bias, PWM rejection, and layout constraints. Not a universal part recommendation.
