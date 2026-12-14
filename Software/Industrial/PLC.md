# PLC

A **programmable logic controller** runs control tasks against I/O and retained internal state. To predict what happens when a sensor changes, follow the signal through the input module, task schedule, program, output update, and actuator. A tag changing in a supervisory program is not evidence that the physical output has changed.

---

## How a scan turns a sensor edge into an output

Consider a **simulated** conveyor photoeye signaling a passing box. In a simple cyclic model the controller samples an input image, executes logic in order, then publishes outputs. Real controllers may have continuous, periodic, and event tasks, prioritized preemption, and I/O that updates asynchronously with the task. Distinguish a teaching model from the actual controller's scheduling contract.

1. **Input:** the photoeye changes. The input module may debounce/filter it and produce new process data on its own schedule. If the module filters out a short pulse, no downstream task can recover it.
2. **Task:** take a consistent local copy of the input at task entry if the application needs one scan-wide view. Compare it with the previous scan to detect a rising edge. Update the previous-state memory **after** evaluating the edge.
3. **Logic:** increment the count once per detected box. A level-sensitive increment instead adds one on every scan the box occupies the beam. Initialize the previous state deliberately: a high input at startup could be a box already present, not a new arrival.
4. **Output:** an ordinary pilot lamp can reflect “box seen.” A program bit, an output image, a module terminal, and feedback from the lamp are four different observations. A timer done bit means the programmed interval condition was met, not that a mechanism physically moved.

```text
Teaching model: scans at 0, 10, 20, 30 ms; input events are already at the module.
A: photoeye high from 12 through 16 ms → sampled low at 10 and 20 → no edge seen.
B: photoeye high from 12 through 26 ms → high at 20, low at 30 → one rising edge.
```

A software one-shot prevents repeated counts of **observed** levels; it cannot detect A. Options include a correctly specified hardware latch/counter, event input, or a faster periodic task *and* sufficiently fast module updates. Pick from minimum pulse width and worst-case timing, not typical scan time. A high-speed counter can accumulate many edges between software reads.

---

## Keep scan time, I/O latency, and supervision separate

| Mechanism | Suitable job | What not to assume |
|---|---|---|
| Cyclic task | Ordinary sequencing and visible status | Program runs continuously between scans |
| Periodic task | Known nominal control interval | Priority inversion, preemption, or overload is impossible |
| Event task / latched input | Capture supported events between periodic scans | Unlimited event capacity or zero-latency dispatch |
| Hardware counter | Fast encoder/pulse counting | Slow polling of an ordinary Boolean input is equivalent |
| Supervisory tag access | Recipe/status exchange via [[pycomm3]] | A successful network write is physical completion or a safety function |

For example, use `requested_recipe`, a monotonically changing request number, and `accepted_request`/status tags for a simulated recipe change. The PLC validates the request in its permitted state and acknowledges the number it actually accepted. The supervisor waits for that acknowledgment rather than repeatedly writing a momentary bit. Separate “accepted,” “executing,” and “complete.” Check task watchdog, input health, and communications status when a request stalls.

**Safety boundary:** ordinary application logic, HMI buttons, and network clients are not substitutes for a risk-assessed, validated safety system. Keep this example in simulation; do not force live output tags, bypass interlocks, or treat a successful write as permission to start machinery.

---

## Related notes and sources

- [[pycomm3]], [[EtherCAT]], [[Encoder]], [[Logic Analyzers]] — supervisory access, cyclic field I/O, pulse acquisition, and independent timing evidence.
- [Rockwell: Logix 5000 Tasks, Programs, and Routines](https://literature.rockwellautomation.com/idc/groups/literature/documents/pm/1756-pm005_-en-p.pdf) and [Logix 5000 Design Considerations](https://literature.rockwellautomation.com/idc/groups/literature/documents/rm/1756-rm094_-en-p.pdf) — vendor-specific scheduling and I/O considerations, not universal PLC timing promises.
