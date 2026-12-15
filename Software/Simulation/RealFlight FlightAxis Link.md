# RealFlight FlightAxis Link

**RealFlight Link**, formerly **FlightAxis Link**, lets an external program control a simulated aircraft and read back its state. RealFlight still computes the physics and draws the scene. The external program sends a vector of channel values and receives a snapshot of the simulated world in the reply to `ExchangeData`.

That makes RealFlight useful for testing an autopilot against an RC aircraft model. It also creates a timing trap: **one successful exchange does not mean the simulator advanced by exactly one physics step.**

Parent: [[Simulation Environments]] · Integration: [[SITL]] and [[HIL]]

---

## 🧭 Which component does what?

Three similar names refer to different things. **RealFlight** is the desktop simulator. **InterLink** is a family of physical USB simulator controllers. **FlightAxis Link** is the software interface; `flightaxis` is still the backend name in [[ArduPilot]].

```mermaid
sequenceDiagram
    participant Pilot as Joystick / InterLink
    participant RF as RealFlight
    participant AP as ArduPilot SITL
    participant GCS as Mission Planner
    Pilot->>RF: Stick and switch positions
    GCS->>AP: MAVLink command or parameter change
    AP->>RF: SOAP ExchangeData with channel outputs
    RF-->>AP: Radio inputs, aircraft state, simulator flags
    AP->>AP: Update simulated sensors and control logic
    AP->>RF: Next ExchangeData with updated outputs
    RF-->>AP: Next state snapshot
    AP-->>GCS: MAVLink telemetry
```

RealFlight acts as the server even though most of the data travels back to the client. The client initiates the exchange. There is no need for Mission Planner to decode the XML.

| Boundary | What crosses it | What it does not establish |
|---|---|---|
| Joystick → RealFlight | Stick positions and switches | Which simulator actuator moves |
| RealFlight software radio → SITL | Mapped receiver inputs | What the autopilot commanded |
| SITL → RealFlight | Simulated servo or motor channel outputs | The actual position reached by an actuator |
| RealFlight → SITL | Physics state and notifications | A calibrated physical sensor measurement |
| SITL ↔ [[ArduPilot Mission Planner]] | [[MAVLink]] telemetry, parameters and commands | Whether the RealFlight clock is advancing |

A second computer running SITL is still software-in-the-loop. It becomes hardware-in-the-loop when a physical controller under test participates in the feedback loop. A USB joystick alone does not make that change.

---

## 🛠️ Bring up a known configuration

The [ArduPilot setup guide](https://ardupilot.org/dev/docs/sitl-with-realflight.html) covers RealFlight 8/9 and Evolution on Windows. Its instructions exclude RealFlight-X. Check the installed edition instead of assuming every RealFlight product exports the interface.

### 1. Prepare RealFlight

1. Connect a supported controller or joystick and verify its calibration in RealFlight. The guide notes that a joystick device is required at startup even when an external controller will take over.
2. In **Evolution**, press `Esc` and open **Settings → Physics → Quality**. In **8/9**, start at **Settings → Physics**. Enable **RealFlight Link**.
3. Turn off pausing in the background and in menus. Otherwise switching to a terminal can stop physics midway through a test. The guide recommends a 2 s automatic reset delay; record this setting if collecting episodes.
4. Restart RealFlight. Select a known aircraft, airport and weather configuration. Keep graphics settings fixed for timing comparisons.

### 2. Match the model to the controller

Import a released model from [ArduPilot’s RealFlight models](https://github.com/ArduPilot/SITL_Models/tree/master/RealFlight/Released_Models) using **Import → RealFlight Archive**. In Evolution, look under **My RealFlight** for import and **Fly** for aircraft selection. Select the imported variant, not the similarly named stock aircraft.

The `.RFX` archive supplies the RealFlight model. Its companion `.param` or `.parm` file configures SITL. The files are not interchangeable. A stock model can contain a mixer or stabilizer that the autopilot already implements; applying both can produce incorrect motion despite perfectly valid XML.

### 3. Start one client

- **Mission Planner:** choose the Advanced layout, open Simulation, select `flightaxis` and the matching vehicle type. Start SITL and reset the simulated aircraft with the controller reset button or spacebar. Look for the FlightAxis controller activation message.
- **ArduPilot development environment:** for an ArduCopter example on a host that can reach RealFlight on loopback, run `sim_vehicle.py -v ArduCopter -f flightaxis:127.0.0.1 --map --console`. Substitute the Windows host address if the simulator runs elsewhere. Do not run a second controller against the same simulator session.
- **Parameters:** load the model’s matching file through Mission Planner or MAVProxy’s `param load`. If loading enables more parameter groups, fetch and load again. Changes to output functions can require restarting SITL. The launcher’s `-w` option wipes saved SITL parameters; it is not a routine reconnect flag.

| Where the client runs | Address of RealFlight | Common mistake |
|---|---|---|
| Same Windows host | `127.0.0.1` | Using a MAVLink port instead of the Link port |
| WSL2, default NAT networking | Windows-side gateway from `ip route show default` in Linux | Using the Linux VM’s own address |
| WSL2, mirrored networking | IPv4 loopback can reach Windows | Applying NAT instructions unconditionally |
| Separate host | Windows host’s reachable LAN IPv4 address | Connecting to the computer running SITL instead |

The reference adapter defaults to **TCP port 18083**. Keep the service on loopback or a trusted, restricted network. The example exchange uses plain HTTP and supplies no authentication. Allow only the intended peer rather than disabling a firewall.

---

## 🔌 Four operations and a controller lifecycle

The [ArduPilot adapter at `ebb3c6b`](https://github.com/ArduPilot/ardupilot/blob/ebb3c6b5a2ee5b00b904dfecb0e6b3860e93a9d4/libraries/SITL/SIM_FlightAxis.cpp) is a working client, not a complete vendor specification. Its `start_controller()` first restores the original device, optionally resets the aircraft, then injects the external controller. Restoring first accommodates a model change.

| Operation | Purpose | What to verify next |
|---|---|---|
| `RestoreOriginalControllerDevice` | Return control to the simulator’s normal input device | Local controls respond again |
| `ResetAircraft` | Request a simulated aircraft reset | Position, rates and contact state have settled |
| `InjectUAVControllerInterface` | Request external controller ownership | `m-flightAxisControllerIsActive` becomes true |
| `ExchangeData` | Submit channel values and obtain a state snapshot | Valid fields, active controller and advancing physics time |

For a custom client, separate **connected**, **controller active** and **receiving fresh state**. A TCP connection proves only the first. On a model change, reset notification or loss of ownership, stop accepting transitions until the current model and controller are established again. Restore the original device on normal exit.

A timeout after sending a command is ambiguous: the server may have processed it before the reply was lost. Repeating `ResetAircraft` can start a second reset. Recover the session and inspect state before issuing another state-changing command.

---

## 📦 Anatomy of an ExchangeData request

The layers are [[TCP]] for ordered bytes, [[HTTP]] for request and response framing, [[SOAP]] 1.1 for the envelope, and [[XML]] for the element names and values. RealFlight defines what the application elements mean.

The reference client sends `POST / HTTP/1.1`, a `soapaction` header naming `ExchangeData`, `text/xml` with UTF-8, and a content length in **bytes**. It uses single quotes around the action on the wire. That detail describes this client, not the general SOAP 1.1 quoting convention.

This formatted body illustrates the twelve-slot layout. It is **not a neutral preset**; each model assigns different meanings to its slots.

```xml
<?xml version="1.0" encoding="UTF-8"?>
<soap:Envelope xmlns:soap="http://schemas.xmlsoap.org/soap/envelope/">
  <soap:Body>
    <ExchangeData>
      <pControlInputs>
        <m-selectedChannels>4095</m-selectedChannels>
        <m-channelValues-0to1>
          <item>0.5000</item><item>0.5000</item><item>0.0000</item>
          <item>0.5000</item><item>0.0000</item><item>0.0000</item>
          <item>0.0000</item><item>0.0000</item><item>0.0000</item>
          <item>0.0000</item><item>0.0000</item><item>0.0000</item>
        </m-channelValues-0to1>
      </pControlInputs>
    </ExchangeData>
  </soap:Body>
</soap:Envelope>
```

### Eight channels or twelve? Signed or unsigned?

The [2017 developer Q&A](https://forums.realflight.com/index.php?threads/flightaxis-link-q-a.32854/) describes eight channels scaled from −1 to +1. The [ArduPilot integration guide](https://ardupilot.org/dev/docs/flightaxis.html) describes twelve channels in each direction. The pinned client serializes twelve `item` elements under `m-channelValues-0to1`. Do not mix the historical description with this request format.

- **Mask:** bit zero corresponds to the first channel. The low twelve bits set give $2^{12}-1=4095$, not 4096. The first and third bits alone give `5`. Verify partial-mask behavior on the installed build before relying on it.
- **Client behavior:** the pinned client sends `0` before system initialization and `4095` afterward. It constructs a validity mask internally, but that is not the value serialized by this revision.
- **Scaling:** for a nonzero simulated servo output $p$, the basic conversion is $(p-1000)/1000$. Nominal values 1000, 1500 and 2000 become 0, 0.5 and 1. An unused zero output is skipped, leaving its slot at zero. This formula is not a general clamp.
- **Policy actions:** a centered action $u\in[-1,1]$ maps to $(u+1)/2$ only for a matching centered channel. An already normalized throttle in $[0,1]$ should not be shifted again. Applying the centered transform to zero throttle produces 0.5.

Make a channel map for the selected aircraft. With the simulator stationary, vary one input at a time and inspect the mapped radio input, the SITL output and the virtual actuator separately. A stick value returned by RealFlight is not an acknowledgement that the last commanded surface reached that position.

---

## 📡 Reading the reply without guessing units

A [published packet example](https://github.com/xuhao1/RealFlightBridge/blob/main/docs/realflight_protocol.md) uses `ReturnData` under the SOAP body, with `m-previousInputsState`, `m-aircraftState` and `m-notifications`. That example has an older array length. The following **reduced, illustrative reply** shows the branches needed for a timing check, not a complete capture.

```xml
<env:Envelope xmlns:env="http://schemas.xmlsoap.org/soap/envelope/">
  <env:Body>
    <ReturnData>
      <m-aircraftState>
        <m-currentPhysicsTime-SEC>12.005</m-currentPhysicsTime-SEC>
        <m-altitudeASL-MTR>132.4</m-altitudeASL-MTR>
        <m-altitudeAGL-MTR>2.4</m-altitudeAGL-MTR>
        <m-rollRate-DEGpSEC>90</m-rollRate-DEGpSEC>
      </m-aircraftState>
      <m-notifications>
        <m-flightAxisControllerIsActive>true</m-flightAxisControllerIsActive>
        <m-resetButtonHasBeenPressed>false</m-resetButtonHasBeenPressed>
      </m-notifications>
    </ReturnData>
  </env:Body>
</env:Envelope>
```

| Field or family | Interpretation | Mistake that changes the result |
|---|---|---|
| `m-currentPhysicsTime-SEC` | Simulator time in seconds | Using packet arrival time for physics derivatives |
| `m-currentPhysicsSpeedMultiplier` | Reported speed setting | Treating it as measured real-time factor |
| `m-altitudeASL-MTR`, `m-altitudeAGL-MTR` | Sea-level datum vs. clearance above terrain | Inferring a climb from changing terrain clearance |
| `m-airspeed-MPS`, `m-groundspeed-MPS` | Speed relative to air vs. ground | Treating either scalar as forward body velocity |
| `m-velocityWorldU-MPS`, `m-velocityBodyU-MPS` and V/W | Vector components in different frames | Combining components without a frame transform |
| `m-rollRate-DEGpSEC`, pitch and yaw counterparts | Degrees per second | Integrating them as radians per second |
| `m-orientationQuaternion-X`, Y, Z, W | Four orientation components | Assuming component order alone defines the rotation convention |
| `m-isTouchingGround`, `m-hasLostComponents` | Contact and damage indicators | Labeling every normal landing a crash |
| `m-batteryVoltage-VOLTS`, `m-batteryCurrentDraw-AMPS` | Model-dependent electrical state | Assuming every aircraft has a meaningful battery model |

### Coordinates are part of the interface

The pinned adapter forms its quaternion as `(W, Y, X, −Z)`, negates the yaw-rate sign, uses `(Y, X)` for horizontal position and subtracts an initial position offset. It derives the down coordinate from altitude, not from AGL. These are **conversions into ArduPilot’s conventions**, not a universal transformation to apply to every client or every vector. In particular, the adapter reads world velocity in U/V/W order.

For the example packet, 90°/s is $\pi/2$ rad/s. Over 5 ms at constant rate that is a 0.45° rotation about the axis. A terrain rise of 1 m at constant ASL would lower AGL from 2.4 m to 1.4 m without any change in vertical position.

Do not assume an acceleration field is an [[IMU]] sample. Check gravity, frame, offsets and contact behavior. On ground contact the reference adapter derives acceleration from a velocity difference, adjusts for gravity and rotates into the body frame instead of blindly forwarding the body acceleration fields.

---

## 🧪 Decode a saved response offline

Save the reduced XML reply above as `reply.xml`, without HTTP headers. This [[Python]] example reads a trusted local sample, checks the SOAP body and distinguishes explicit `false` from a missing flag. It neither connects to RealFlight nor takes control.

```python
from math import isfinite, radians
from pathlib import Path
from xml.etree import ElementTree as ET

SOAP11 = "{http://schemas.xmlsoap.org/soap/envelope/}"

def read_sample(payload):
    root = ET.fromstring(payload)
    body = root.find(SOAP11 + "Body")
    if root.tag != SOAP11 + "Envelope" or body is None:
        raise ValueError("expected a SOAP 1.1 envelope and body")
    fault = body.find(SOAP11 + "Fault")
    if fault is not None:
        raise ValueError(fault.findtext("faultstring", "SOAP fault"))

    def field(path):
        text = body.findtext("ReturnData/" + path)
        if text is None or not text.strip():
            raise ValueError(f"missing {path}")
        return text.strip()

    def number(name):
        value = float(field("m-aircraftState/" + name))
        if not isfinite(value):
            raise ValueError(f"non-finite {name}")
        return value

    def flag(name):
        text = field("m-notifications/" + name)
        if text not in ("true", "false", "1", "0"):
            raise ValueError(f"invalid {name}")
        return text in ("true", "1")

    return (number("m-currentPhysicsTime-SEC"),
            radians(number("m-rollRate-DEGpSEC")),
            flag("m-flightAxisControllerIsActive"),
            flag("m-resetButtonHasBeenPressed"))

print(read_sample(Path("reply.xml").read_bytes()))
```

Expected tuple: `(12.005, 1.5707963267948966, True, False)`. The request uses `soap:` and the reply uses `env:`. Both resolve to the same namespace URI. The unprefixed `ReturnData` in this sample has **no namespace**.

For a live client, let an HTTP library assemble the full body. A single socket read may contain part of the headers, part of the XML or more than one message. Bound the response size and request time; retain the status and any SOAP fault before interpreting application fields.

---

## ⏱️ Measure four clocks separately

1. **Graphics FPS:** the renderer’s frame counter. ArduPilot recommends checking NavGuides for over 200 graphics frames/s in this setup. That is performance guidance, not a guaranteed exchange rate.
2. **Exchange rate and round-trip time:** count completed calls per wall second and measure each send-to-reply interval on a monotonic clock.
3. **Physics time:** subtract consecutive `m-currentPhysicsTime-SEC` values. Compute achieved real-time factor as elapsed simulator time divided by elapsed wall time over an uninterrupted interval.
4. **Controller sample rate:** the pinned ArduPilot client interpolates between returned states for synthetic IMU samples. Its `SAMPLEHZ` setting defaults to 2,000 Hz in that revision. Interpolation is not 2,000 independent RealFlight measurements per second.

### Example trace, not a benchmark

| Reply | Wall arrival (ms) | Physics time (s) | Physics increment | Decision |
|---|---:|---:|---:|---|
| A | 0 | 12.000 | — | Establish baseline |
| B | 5 | 12.005 | 5 ms | Accept fresh state |
| C | 10 | 12.005 | 0 ms | Duplicate time; no derivative or extra reward |
| D | 20 | 12.015 | 10 ms | Record the gap rather than inventing two observations |
| E | 25 | 0.002 | Negative | Start a new time segment; clear history |

From A to D there are three completed intervals in 20 ms, or **150 replies/s**, but only two positive advances, or **100 fresh updates/s**. Physics advanced 15 ms in 20 ms, so the achieved real-time factor is **0.75**. None of these measurements reveals the integrator’s internal step size.

At 200 exchanges/s a serial client has 5 ms per cycle for communication, parsing and its own work. Log the 95th and 99th percentile round-trip times as well as the mean. A short stall can matter even when average throughput is adequate.

---

## 🔄 Resets, RL and simulator choice

For the [[Flight-Sim RL Contract]], label this a **non-deterministic bridge** unless a specific setup proves fixed stepping and seeded reset. A request to reset the aircraft does not establish that weather, random state, controller memory and simulator time returned to their original values.

A practical episode boundary is to stop collecting transitions, request the reset, discard the previous observation and derivative history, and wait for fresh timestamps, expected position and stable rates. Check ownership again. A position reset need not rewind time; a time rewind can also mean the simulator restarted. If recovery exceeds a wall-clock deadline, mark the episode truncated rather than calling it a crash.

| Interface | What the program controls | Best fit |
|---|---|---|
| RealFlight Link | RC model channels with returned physics state | Interactive model and controller checks |
| [[JSBSim]] | In-process dynamics stepping and properties | Repeatable, headless batch experiments |
| [[FlightGear]] | Configurable property and protocol streams | External simulator integration and visualization |
| [[X-Plane]] | Plugin callbacks, commands and datarefs | Tests tied to X-Plane aircraft and systems |
| [[Microsoft Flight Simulator]] | SimConnect events and data subscriptions | Desktop cockpit and integration workflows |

For [[PufferLib]], measure **fresh transitions per wall second**, not raw SOAP replies. A useful split is high-volume training in a controllable dynamics engine followed by a small set of interactive transfer tests in RealFlight. Match units, initial conditions and channel semantics before attributing a performance gap to the policy.

---

## 🔧 Diagnosing a run

| Symptom | First check |
|---|---|
| No connection | Link enabled, simulator restarted, correct Windows address and TCP port |
| Mission Planner connects but aircraft state is stale | Check the separate FlightAxis path and physics timestamp |
| Simulator stops when the terminal gains focus | Background and menu pause settings |
| Controller activates but motion is wrong | Selected variant, matching parameter file, channel order and duplicate mixing |
| State parses but attitude is mirrored | Compare a known single-axis motion with raw and converted rate signs |
| Ringing or jumps after a reset | Old samples, integrator history, position origin and time discontinuities |
| Fast replies but few usable samples | Count distinct advancing physics timestamps and inspect graphics load |

---

## 📚 Sources and related notes

- [RealFlight developer Q&A](https://forums.realflight.com/index.php?threads/flightaxis-link-q-a.32854/) — intended feedback loop and historical interface limits.
- [Using SITL with RealFlight](https://ardupilot.org/dev/docs/sitl-with-realflight.html) · [Understanding the software radio and channel paths](https://ardupilot.org/dev/docs/flightaxis.html).
- [Pinned client implementation](https://github.com/ArduPilot/ardupilot/blob/ebb3c6b5a2ee5b00b904dfecb0e6b3860e93a9d4/libraries/SITL/SIM_FlightAxis.cpp) · [Response keys and port](https://github.com/ArduPilot/ardupilot/blob/ebb3c6b5a2ee5b00b904dfecb0e6b3860e93a9d4/libraries/SITL/SIM_FlightAxis.h) — compare these with the revision in use.
- [Microsoft — WSL networking](https://learn.microsoft.com/en-us/windows/wsl/networking) — NAT versus mirrored host access.
- [[PufferLib Flight Throughput Benchmark]] and [[Flight-Sim Migration Funnel]] — how to compare cost and transfer across simulators.
