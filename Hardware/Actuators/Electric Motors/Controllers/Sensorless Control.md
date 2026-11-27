# Sensorless Control

A sensorless motor drive estimates **rotor electrical position or speed without a shaft-position sensor**. It can still use current shunts, terminal-voltage measurements, and a DC-bus sensor. The central design question is not whether a motor can run at cruising speed; it is whether the available measurements distinguish rotor positions at startup, under load, and through a reversal.

---

## ⚙️ Two different uses of back-EMF

- **Six-step [[BLDC]] commutation:** in a conventional two-phase-on sector, one phase is not actively driven. The controller observes that phase's terminal voltage relative to a neutral reference. An appropriately qualified back-EMF zero crossing gives a timing landmark, **not** a continuous shaft-angle measurement. PWM switching and residual current immediately after commutation can obscure it.
- **Observer-based [[FOC]]:** measured phase currents, estimated applied voltages, and a motor model are used to infer quantities such as back-EMF or flux; a tracker can turn those estimates into an electrical angle. FOC needs an angle for its rotating reference frame. It does not require a floating phase or six zero-crossing events as its angle source.
- **At standstill:** rotational back-EMF vanishes with speed. A quieter ADC cannot recover a signal that the rotor is not generating. Saliency-sensitive methods can extract position information by a different mechanism; whether they work depends on the motor and estimator.

---

## 🕒 Worked trace: why the next commutation is not at the crossing

Take an idealized seven-pole-pair permanent-magnet motor already rotating at a steady **600 mechanical rpm**. Assume symmetric six-step operation, negligible phase advance and a clean zero crossing. This is a timing calculation, not a drive setup procedure.

| Quantity | Calculation | Result |
|---|---|---:|
| Mechanical frequency | $600/60$ | 10 rev/s |
| Electrical frequency | $7\times10$ | 70 cycles/s |
| Electrical period | $1/70$ | 14.29 ms |
| One 60° electrical sector | $1/(6\times70)$ | 2.38 ms |
| Ideal crossing-to-next-commutation interval | Half a sector, $1/(12\times70)$ | 1.19 ms |

In this ideal model the free phase crosses neutral halfway through the 60° sector. If a crossing occurs at **10.00 ms**, the nominal next sector change is at **11.19 ms**, not at 10.00 ms. A real estimator must account for filtering delay, blanking, changing speed, and any deliberate phase advance. Electrical speed is **seven times** shaft speed here; using seven poles rather than seven *pole pairs* gives the wrong conversion.

---

## 🔄 Why startup is a separate operating mode

1. **Acquire a starting condition.** Depending on the design, a drive can align the rotor, estimate initial position by an injection method, or detect that the rotor is already spinning. Alignment can move a loaded mechanism; it is not a position reading.
2. **Accelerate before trusting the estimate.** Some drives use a forced commutation sequence or open-loop rotating field until measured signals become usable. Commanded electrical frequency is not proof the rotor followed it.
3. **Hand over only when the estimates agree.** Check speed, angle/sector consistency, and confidence over multiple observations. A hard transition to an estimator with a phase offset can make torque fall or reverse even when speed appears correct.
4. **Handle lost observability.** During deceleration or reversal, a back-EMF estimator can lose lock again. A system requiring reliable zero-speed holding torque or absolute load position may need a physical sensor. Reacquiring electrical angle does not recover the number of mechanical revolutions.

---

## ⚖️ Choosing a position source

| Position source | Useful information | Principal limitation |
|---|---|---|
| Floating-phase zero crossing | Sector timing once the motor is moving | Low-speed signal and commutation transients; not a continuous angle |
| Model-based back-EMF observer | Angle/speed for sinusoidal control at sufficient speed | Voltage errors and parameter mismatch matter; poor back-EMF signal at low speed |
| High-frequency injection | Position-dependent inductance response even at low or zero speed on suitable motors | Saliency and signal processing required; axis estimation may leave a polarity ambiguity |
| Three digital Hall sensors | Discrete rotor sectors even while stopped | Coarse angle; mounting order and offsets must be known |
| Incremental [[Encoder]] | Fine relative mechanical displacement | Angle reference after power-up may need alignment, index, or homing |
| Absolute shaft encoder | Mechanical angle without counting from a startup edge | Extra hardware; mechanical-to-electrical offset still needs calibration |

---

## 🔎 Reading a logged failure

- **Smooth at speed, stalls only on a loaded start:** compare commanded startup speed with independent shaft motion and the instant of estimator lock. A speed plot derived from the open-loop command cannot establish actual acceleration.
- **Torque collapses at handoff:** plot commanded and estimated **electrical** angles on the same wrapped scale. Check reference direction and offset before changing current-loop gains.
- **False crossings cluster after switching:** compare event timestamps to the commutation/PWM log. Switching transients produce repeatable timing relative to switching, not necessarily to rotor angle.
- **Stable speed estimate, wrong mechanical rpm:** verify pole-pair conversion against independent speed measurement. Electrical angle modulo one cycle cannot identify which identical pole pair is passing the stator.

---

## 📚 References and connections

- [Microchip AN1160: Sensorless BLDC Control with Back-EMF Filtering Using a Majority Function](https://www.microchip.com/en-us/application-notes/an1160) — six-step sensing, filtering, startup, and timing.
- [Microchip AN1078: Sensorless Field Oriented Control of a PMSM](https://www.microchip.com/en-us/application-notes/an1078) — a different estimation and control architecture.
- [[PMSM]], [[ESC]], and [[Motor Controllers]] — distinguish the motor, the drive hardware, and the position-estimation algorithm.
