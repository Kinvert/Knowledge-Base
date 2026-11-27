# LoRaWAN

[[LoRa]] describes a radio modulation; **LoRaWAN** defines how devices join a network, address frames, protect payloads, and schedule transmissions and receive windows. A sensor that sends arbitrary bytes over a LoRa radio is not necessarily a LoRaWAN device. The distinction matters most on the way **back**: hearing an uplink does not mean the sensor is listening for a reply.

---

## 📡 One temperature reading, two gateways

Consider an activated **LoRaWAN 1.0.4 Class A** sensor transmitting a temperature value on an application port. It has one logical network session, not a separate association with each nearby gateway.

1. **The device transmits once.** It sends a data frame with its device address, frame-control information, counter field, application port, protected payload, and message integrity code (MIC). The application, not LoRaWAN, defines whether the temperature bytes mean Celsius, Fahrenheit, or a scaled integer.
2. **Two gateways hear the same transmission.** Both forward the received frame over their backhaul, with metadata such as receive timestamp, frequency, signal strength, and SNR. Two gateway reports are evidence of reception diversity, **not** two measurements or two device transmissions.
3. **The network server reconciles the copies.** It can deduplicate receptions, validate the session/counter and integrity information, and use reception metadata for downlink scheduling. The application service consumes the application payload; in 1.0.x the application session key protects application-port payloads, while the network session key serves network protection. Actual service deployments can combine roles.
4. **A reply has a deadline.** The network must select a suitable gateway, radio parameters and an allowed receive opportunity. A reachable application server cannot open a sleeping sensor's receiver on demand. Backhaul latency, gateway transmission constraints, regional rules, or a missed window can prevent a downlink after a successful uplink.

Frame counters support freshness checks; they are not application event IDs. Two copies of the *same* radio transmission are different from a device making a confirmed-frame retry. Neither should silently be counted as two independent temperature samples. Design application storage around explicit measurement semantics if deduplication matters beyond the network layer.

---

## 🕒 Class A timeline

Illustrative **ordinary data uplink** using default receive delays, not a join request. Take the **end of uplink airtime** as $t=0$; these times mark nominal window starts, not one-second listening durations.

| Relative time | Device action | Network implication |
|---|---|---|
| 0 | Finishes its uplink and stops transmitting | Gateways may report different timestamps and reception quality for the same frame |
| +1 s | Opens RX1 using parameters derived from the uplink and regional rules | A downlink must arrive with the right timing, frequency, and data rate |
| +2 s | Opens RX2 if no valid downlink was received in RX1 | RX2 uses configured parameters, not necessarily the uplink channel/rate |
| After both windows | Can sleep until its next uplink | An ordinary Class A downlink queued now must wait for another receive opportunity |

The network can configure the first receive delay; the second window follows one second later for this version. Join-accept windows have separate timing. A confirmed uplink requests a **link-layer acknowledgment** in a downlink. Receiving that ACK is not evidence that a backend database committed the temperature, and missing it does not prove the uplink was lost.

---

## 🔋 Device class changes downlink opportunity

| Class | When the device listens | Tradeoff |
|---|---|---|
| A | Two receive opportunities following its own uplinks | Lowest receive duty; long or variable downlink wait for infrequent senders |
| B | Class A windows plus scheduled ping slots synchronized using beacons | More predictable downlink opportunities at synchronization and energy cost |
| C | Class A behavior plus nearly continuous receive availability when not transmitting | Less waiting for the next opening, but much greater receive power; no guarantee of immediate delivery |

Classes describe **device behavior**, not three different radio modulations. Choose one from a downlink-latency and power budget; do not select a class solely for uplink range.

---

## 🧰 Activation and field diagnosis

- **OTAA versus ABP:** over-the-air activation establishes a session through a join exchange. Activation by personalization provisions session material ahead of time. A reboot is not permission to reset counters while reusing an unchanged session; preserve state or establish a new session as applicable.
- **Version matters:** 1.0.x and 1.1 have different key roles and counter details. Do not apply a 1.0.x two-session-key diagram verbatim to a 1.1 deployment. Record the end device's MAC version *and* regional-parameters version.
- **Region is configuration, not a label:** channel plans, allowed data rates, payload limits, and transmit constraints vary. EU863–870 timings/frequencies and US902–928 channel mappings are not interchangeable. Use the applicable regional specification and local radio rules rather than a universal range or messages-per-hour claim.
- **Uplink is visible at a gateway but missing in the application:** first correlate gateway receptions with network-server acceptance and session/counter checks; then inspect application routing and payload decoding. A gateway log alone confirms neither acceptance nor application delivery.
- **Device never receives commands:** inspect queue time versus RX1/RX2, selected gateway, regional RX parameters, and whether transmission was scheduled. If an uplink takes appreciable airtime, measuring receive delay from its *start* rather than its end gives a consistent timing error.

---

## ⚖️ Compare like with like

| Technology | What it supplies | Decision it changes |
|---|---|---|
| LoRaWAN | Low-power wide-area device/network protocol with gateways and scheduled downlinks | Suitable for small, infrequent reports; not continuous interactive traffic |
| Raw [[LoRa]] | A radio link using LoRa modulation | Addressing, retries, session security, and interoperability are your protocol's responsibility |
| [[Meshtastic]] | A messaging system that can relay messages using LoRa radios | A relay hop is a different architecture from several LoRaWAN gateways hearing one uplink |
| [[LTE-M]] | Operator cellular access with managed infrastructure | Different coverage, subscription, mobility, and power tradeoffs |
| [[BLE Mesh]] | Multi-hop local networking using Bluetooth LE | Local node density and relays matter more than a distant gateway's coverage |

---

## 📚 Primary references

- [LoRa Alliance TS001-1.0.4: LoRaWAN L2 specification](https://resources.lora-alliance.org/technical-specifications/ts001-1-0-4-lorawan-l2-1-0-4-specification) — frame formats, activation, Class A timing, counters, and confirmed messages.
- [LoRa Alliance RP002-1.0.4: Regional Parameters](https://resources.lora-alliance.org/technical-specifications/rp002-1-0-4-regional-parameters) — channel plans, RX1 mappings, RX2 defaults, and payload limits; match the revision and errata to the deployment.
