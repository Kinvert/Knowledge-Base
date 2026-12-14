# Distributed Job Tracing

“Generate this report” might cross an HTTP handler, durable queue, worker, database, and Microsoft 365 service. An HTTP `202 Accepted` says the job was accepted, not that the report was delivered. Tracing explains **where elapsed time went**; a job record and downstream receipts establish **what was actually committed**. Use both.

---

## Where did the 40 seconds go?

Illustrative [[Windows Automation]] job, not a production measurement. All times below are seconds from receipt on one common timeline; the spans are not all additive.

| Interval | Event or span | Interpretation |
|---|---|---|
| 0.0–0.2 | API validates request and commits enqueue | Client sees an accepted job ID around 0.2 s |
| 0.2–38.0 | Ready job waits for a worker | 37.8 s of queue delay; no Excel call is running |
| 38.0–40.0 | Worker processes job | Parent span: 2.0 s of service time |
| 38.1–38.4 | Database reads report configuration | 0.3 s **inside** worker span |
| 38.4–39.7 | Generate workbook | 1.3 s inside worker span |
| 39.7–40.0 | Save artifact and mark complete | Check returned artifact ID and durable job result |

End-to-end time is **40.0 s**, not the sum of every row. Cutting workbook time in half saves 0.65 s on this path. Check queue depth, oldest ready-job age, worker saturation, and queue-specific concurrency before optimizing spreadsheet code. Distinguish time *scheduled for the future*, time ready but unclaimed, and execution time; a deliberate backoff is not worker starvation.

---

## Carry context across the queue

1. At ingress, create or continue a trace using a supported OpenTelemetry propagator. Generate a separate durable `job_id` for the business operation. A **trace ID** groups diagnostic spans, a **span ID** identifies one operation, a **job ID** survives retries and sampling; they are not interchangeable.
2. When enqueueing, inject trace context into message metadata (for example W3C `traceparent`), not customer-visible content. Store ready time and enqueue receipt. At dequeue the worker **extracts** the context before starting its processing span. Use the runtime's messaging instrumentation/semantic conventions; span links are useful for batching, fan-in, and long-lived asynchronous work that has more than one causal predecessor.
3. Record queue name, operation, attempt number, outcome, and safe error class. Put individual job IDs in traces or structured logs, **not** in metric label sets. Don't put mail bodies, credentials, filenames containing personal details, or raw SQL parameters in spans or propagated baggage.
4. Represent a retry as another attempt, not an overwritten duration. If a worker times out after posting a message, record `outcome_unknown`; reconcile using the application receipt or idempotency record before replay. A span marked error proves a local failure observation, not that the remote service did nothing.

---

## Instrument the boundaries that answer questions

| Signal | Question answered | Blind spot |
|---|---|---|
| Request duration histogram | Is the API slow to accept work? | Omits work after enqueue |
| Queue age and depth | Is work piling up? | Depth alone cannot distinguish many short jobs from one blocked queue |
| Worker spans and attempt logs | Which call, retry, or lock wait dominated this job? | Missing spans may reflect sampling or broken propagation |
| End-to-end completion histogram | What does the user experience? | Does not explain the cause; include failed/timed-out jobs separately |
| Ledger and delivery receipt | Was this workbook saved or message delivered twice? | Not a profiler; keep even when the trace is not sampled |

Clock discipline matters. Measure durations within a process using monotonic elapsed time. Across hosts, subtracting arbitrary wall-clock timestamps can produce negative queue delay; prefer broker-observed timing where available, or bounded clock skew plus explicit timestamps. Parallel child spans also overlap: use the critical path, not the sum.

**Small acceptance drill:** enqueue one report with workers paused, resume a worker, and verify a long queue wait with a short execution span. Repeat with workers available but an intentionally delayed *test* workbook operation. Both jobs may finish in the same wall time; the traces should tell opposite stories. Verify that the client can still query job status when the trace was not retained.

---

## Related notes and sources

- [[Microservices Architecture]], [[Oban]], [[Windows Automation]], [[PostgreSQL]].
- [OpenTelemetry context propagation](https://opentelemetry.io/docs/concepts/context-propagation/), [messaging spans and links](https://opentelemetry.io/docs/specs/semconv/messaging/messaging-spans/), and [W3C Trace Context](https://www.w3.org/TR/trace-context/).
