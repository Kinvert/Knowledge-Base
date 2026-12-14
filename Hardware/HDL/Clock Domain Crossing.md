# Clock Domain Crossing

A clock domain crossing (CDC) occurs when data launched under one clock is consumed under another without a guaranteed timing relationship. The first design question is **what must survive the crossing**: the latest level, every event, a coherent word, or a stream. The answer determines the circuit. A pair of flip-flops is not a universal adapter.

---

## Why simulation can pass while hardware fails

A receiving flip-flop needs its input stable around the sampling edge. An asynchronous transition may violate setup or hold time and leave its output temporarily metastable. A second stage gives the first additional time to settle before downstream logic observes it. This lowers the probability of failure; it does not make the transfer instantaneous or risk-free. MTBF depends on the device, event and clock rates, and actual settling time after routing. Ordinary digital simulation does not model analog resolution.

For a **persistent single-bit status** such as `ready`, a destination-domain synchronizer may be enough. Illustration in [[Verilog]]: both registers use the *destination* clock; the first stage has no other consumers. Treat the output as unknown until the pipeline has filled or until your reset contract initializes it. Use vendor-supported synchronizer primitives or placement attributes as appropriate for the target.

```verilog
module sync_level(input wire dst_clk, input wire async_level,
                  output wire dst_level);
  reg meta, stable;
  always @(posedge dst_clk) begin
    meta   <= async_level;
    stable <= meta;
  end
  assign dst_level = stable;
endmodule
```

A status briefly going high and then low may never be seen. For a 50 MHz destination, rising edges are 20 ns apart. A 5 ns pulse from 3 ns to 8 ns falls entirely between edges at 0 and 20 ns. Adding a third sampling register improves settling time, not pulse capture.

---

## Match the circuit to the information

| Requirement | Typical mechanism | Contract that makes it valid |
|---|---|---|
| Slowly changing single-bit level | Two or more destination flops | Only eventual level matters; source remains stable long enough |
| Sporadic event, known spacing | Toggle once per event, synchronize toggle, edge-detect in destination | Two toggles must not occur before destination observes the first; initialize both sides consistently |
| Event that must not be dropped | Request/acknowledge handshake | Source must wait for acknowledgment or buffer the next event |
| One coherent word | Hold source data stable, synchronize request, capture word, return acknowledgment | Constrain the bundled data path; hold through capture, do not independently synchronize bits |
| Bursty stream | Dual-clock asynchronous FIFO | Respect full/empty, backpressure, reset protocol, and properly constrained pointer crossings |

**Counterexample:** a source binary counter goes from `0111` to `1000`. Bits need not arrive together; four independent synchronizers can deliver a word that was never emitted. A Gray-coded pointer changes only one bit per adjacent increment, which helps an async FIFO transfer *pointers*. It does not turn arbitrary payloads into coherent words. The payload stays in dual-port storage, pointer synchronization delays visibility of available data/space, and physical timing/skew constraints still matter.

---

## Review and verify the boundary

1. Inventory every crossing by source clock, destination clock, signal semantics, maximum rate, and reset behavior. Include reset release: asynchronous assertion with synchronized deassertion per domain is a common design, not a reason to share a raw deassertion edge.
2. Register the source where appropriate to avoid glitches. Isolate the first synchronizer stage, and keep the stages physically close. Don't distribute unsynchronized and synchronized versions of the same control to reconverging logic.
3. Use structural CDC analysis and timing constraints appropriate to the selected primitive. Declaring clocks asynchronous or marking a path false removes a timing obligation from static timing analysis; it does **not** implement a synchronizer.
4. In a simulation or formal model, vary relative clock periods/phases, use independent resets, send back-to-back words, and exercise FIFO full/empty. Check an end-to-end scoreboard for loss, duplication, reordering, and phantom events after reset. Functional passing tests are not a measured metastability MTBF.

**In [[Amaranth]]:** `FFSynchronizer` matches the level case, not an arbitrary multibit bus. Select `PulseSynchronizer` only after checking its rate/clock assumptions, or use `AsyncFIFO` when the producer can outrun the consumer briefly. Decide what happens if it keeps outrunning it: no finite FIFO solves sustained overload.

---

## Related notes and sources

- [[FPGA]], [[Amaranth]], [[Verilog]], [[Logic Analyzers]].
- [Amaranth CDC library](https://amaranth-lang.org/docs/amaranth/latest/stdlib/cdc.html) and [FIFO library](https://amaranth-lang.org/docs/amaranth/latest/stdlib/fifo.html) — primitives, interfaces, and assumptions.
- [AMD UltraFast Design Methodology Guide](https://docs.amd.com/r/en-US/ug949-vivado-design-methodology) — clock grouping, synchronizer placement, and CDC reporting.
