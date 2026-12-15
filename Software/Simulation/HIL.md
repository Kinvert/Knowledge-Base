# HIL (Hardware-in-the-Loop)

**HIL**, also called **HITL**, tests a physical controller against a simulated system that reacts to its outputs. A real control board can read a simulated temperature, command a virtual heater and receive a new temperature computed from that command. The heater is simulated; the board’s processor, scheduler and communication delays are real.

Parent: [[Simulation Environments]] · Software counterpart: [[SITL]]

---

## 🔄 What closes the loop?

A plant is the system being controlled: an aircraft, a motor, a thermal chamber or a production line. The test bench must return the consequences of the controller’s decisions.

```mermaid
flowchart LR
    Model[Simulated plant] -->|Physical state| Sensor[Sensor model]
    Sensor -->|Samples or electrical signals| Board[Controller hardware]
    Board -->|Commands| Output[Output capture and mapping]
    Output -->|Applied input| Model
```

Replace the simulated plant with a recorded sensor log and the controller can still run on its board. But if changing the controller output cannot change a later input, the test is **replay**, not closed-loop HIL.

A joystick, monitor or USB cable does not by itself make an experiment HIL. Identify the physical device whose behavior is under test and the feedback path that passes through it.

---

## 🧭 Which test answers which question?

| Test | Controller | Environment | Strongest evidence |
|---|---|---|---|
| Model-in-the-loop | Mathematical control model | Simulated | Control law behaves as intended under model assumptions |
| [[SITL]] | Host executable | Simulated | Compiled software behaves correctly across scenarios |
| Processor-in-the-loop | Selected code on target processor | Host test harness | Target arithmetic and execution time for the selected code |
| External HIL | Target controller | External real-time simulator | Board timing, integration and the exercised I/O paths |
| Simulation on hardware | Target controller | Model also executes on the target | Self-contained testing within the target’s resource budget |
| Replay | Host or board | Recorded inputs | Response to exactly the same input sequence |
| Physical bench | Target controller | Physical plant or subsystem | Effects of the physical components actually present |

Terminology varies by vendor. State the execution target, where the plant runs and where data enters the software. Those facts are more informative than the acronym alone.

---

## 🔌 Where do simulated measurements enter?

Moving the injection point changes what the experiment covers.

| Injection point | Exercises | Typically bypasses |
|---|---|---|
| Estimated state supplied to the controller | Control decisions and output scheduling | Estimator and sensor processing |
| Synthetic sensor messages | Estimation, filtering and downstream logic | Physical sensor and some driver paths |
| Emulated digital device on a bus | Bus transactions and device driver | Physical sensing element |
| Electrical signal at a controller input | Input conditioning, conversion and firmware | Physical phenomenon being measured |

For example, sending precomputed orientation to a board does not test whether its estimator could recover orientation from [[IMU]] samples. Sending synthetic IMU samples still does not reproduce real vibration, temperature drift or mounting errors unless those effects are modeled.

The output path deserves the same treatment. Reading a requested output from software does not test pin timing. Capturing the actual electrical output does, but requires compatible levels, isolation and a bench designed for that interface. Keep physical loads disconnected or safely isolated during simulation.

---

## ⏱️ Worked example: a delayed temperature loop

Suppose a board runs a [[PID Controller]] every 10 ms. A host models a small heater and returns one sensor reading per period. The board cannot pause its hardware clock while the host catches up.

| Event | Time from start of period |
|---|---:|
| Host samples the simulated temperature | 0.0 ms |
| Board receives the sample | 1.2 ms |
| Board finishes calculating the output | 3.0 ms |
| Host receives the command | 4.5 ms |
| Plant update finishes | 6.5 ms |
| Next sample is due | 10.0 ms |

The nominal margin is **3.5 ms**. A 5 ms scheduling stall on this path pushes completion to 11.5 ms, missing the deadline by **1.5 ms**. Even if most periods are fast, the next sample may now describe an older state than the controller assumes.

A simple temperature model illustrates why this matters:

$$
T_{k+1}=T_k+\Delta t\,[a u_k-b(T_k-T_{room})].
$$

Let $T_k=30$ °C, $T_{room}=20$ °C, $a=5$ °C/s at full input, $b=0.1$ per second and $\Delta t=0.01$ s. If the new heater command is 1, the next temperature is 30.04 °C. If the old command of 0 is held for the whole interval, it is 29.99 °C instead.

That 0.05 °C difference comes from **which command was applied**, not a different controller calculation. A bench should record both the requested output and the one used by the model. Define whether a late command is held, dropped or causes the run to stop.

---

## ✈️ Where RealFlight fits

[[RealFlight FlightAxis Link]] exchanges simulated control channels and aircraft state over [[SOAP]]. The interface can be part of a HIL bench, but the common ArduPilot `flightaxis` backend runs the controller on a host and is **SITL**.

A board-based setup needs a compatible bridge. It must turn simulator state into the input format the target firmware actually consumes, preserve units and timestamps, and feed board outputs back to the virtual model. A SOAP response is not a [[MAVLink]] sensor packet.

For comparison, the [[PX4]] HITL guide describes a simulator connected to a real flight controller through USB/UART. It also notes that HITL mode bypasses some normal startup and sensor functionality. Running on hardware can exercise more realistic timing while covering **less** of a particular software path than SITL.

A related industrial example is a [[PLC]] reading simulated limit switches and driving a virtual conveyor. The same distinction applies: a recorded switch sequence cannot reveal that a changed command would have stopped the conveyor earlier.

---

## 🧪 What to record before trusting a test

- **Version and boundary:** firmware, board revision, plant model, sensor injection point and output capture point.
- **Time:** simulator timestamp, board sample counter, actual command application time, dropped frames and deadline misses. Do not subtract timestamps from different clocks without estimating their offset and drift.
- **Initial conditions:** reset the plant and controller separately. A host reset does not necessarily clear a board’s integrator, filters or retained configuration.
- **Normal and delayed runs:** replay the same starting conditions with and without a controlled communication delay. Record whether behavior changes when the delay crosses a sample boundary.
- **Pass criteria:** choose measurable limits before the run, such as maximum sample age, tolerated deadline misses and settling time. A responsive GUI is not a deadline measurement.

The strongest conclusion is narrow: the identified hardware and firmware met those criteria with that model, interface and timing distribution. Physical validation still matters for effects the bench did not reproduce.

---

## 🔗 Related notes and sources

- [[CANoe]] — bus and controller simulation in automotive test benches.
- [[Oscilloscope Basics]] and [[Logic Analyzers]] — measuring actual electrical timing rather than inferring it from software logs.
- [PX4 — Hardware-in-the-loop simulation](https://docs.px4.io/main/en/simulation/hitl) · [Hardware simulation comparison](https://docs.px4.io/main/en/simulation/hardware)
- [ArduPilot — Simulation on Hardware](https://ardupilot.org/dev/docs/sim-on-hardware.html)
- [RealFlight developer Q&A — external controller feedback loop](https://forums.realflight.com/index.php?threads/flightaxis-link-q-a.32854/)
