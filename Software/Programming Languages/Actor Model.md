# Actor Model

An actor owns state and responds to messages addressed to it. On receiving a message it can update its behavior/state, send messages, or create other actors. The useful invariant is **one owner decides each transition**. It is not “concurrent programs no longer have races.” Whether a debit succeeds can still depend on which request the owner handles first.

---

## ✉️ Two clients, one seat

Suppose a seat is available. Two clients both want to reserve it. `get_available` followed by a separate `set_reserved` is unsafe even if the server handles each message serially: both reads can occur before either write. Put the condition and the transition in **one** `reserve` handler instead.

| Step | Message handled by seat actor | State before | Reply | State after |
|---|---|---|---|---|
| 1 | `reserve(A)` | Available | Confirmed | Held by A |
| 2 | `reserve(B)` | Held by A | Taken | Held by A |

If B's request is handled first, B wins instead. The invariant is *at most one confirmation*, not *A always wins*. Replies can arrive later than other events in the clients' lives. This actor does not make a separately owned payment transaction atomic.

---

## 🧪 Run the race in Elixir

Save as `seat.exs` and run `elixir seat.exs`. Two independent tasks call the same [[Elixir GenServer]]. The check makes no assumption about which task was scheduled first.

```elixir
defmodule Seat do
  use GenServer
  def init(:available), do: {:ok, :available}

  def handle_call({:reserve, client}, _from, :available),
    do: {:reply, :confirmed, {:held, client}}

  def handle_call({:reserve, _client}, _from, {:held, _} = state),
    do: {:reply, :taken, state}
end

{:ok, seat} = GenServer.start_link(Seat, :available)
tasks = for name <- [:a, :b] do
  Task.async(fn -> {name, GenServer.call(seat, {:reserve, name})} end)
end
replies = Enum.map(tasks, &Task.await/1)
[:confirmed, :taken] = replies |> Enum.map(&elem(&1, 1)) |> Enum.sort()
IO.inspect(replies)
```

Both tasks may be outstanding, but only the seat server executes its callbacks. One call returns `:taken` even if all processes run on a single core. The safety property is a consequence of how the transition is modeled, not simultaneous execution on different CPUs.

---

## 📨 What the mailbox does *not* guarantee

- **Order:** on [[BEAM]], signals from the same sender to the same destination preserve send order when delivered. There is no global send order across clients. Selective `receive` can handle a later matching message before an earlier unmatched one; OTP 28+ also supports opt-in priority messages. These are runtime rules, not universal properties of every actor system.
- **Backpressure:** asynchronous sends can accumulate faster than one busy actor can consume them. A synchronous call limits one waiting caller, not the total number of callers. Bound admission or in-flight requests and observe mailbox growth **and** response latency.
- **Timeout:** a caller that stopped waiting cannot infer the seat is still available. The request might already have committed, or it might be handled later. For retryable operations, use a stable request ID and a way to retrieve the previous result; a new reservation message alone cannot distinguish a retry from a new attempt.
- **Recovery:** an [[OTP]] supervisor can start a new process after a crash. Its new PID, initial state, and mailbox do not reproduce the old accepted reservations. If a confirmation must survive a crash, persist it before replying and reconcile requests against durable state after restart.
- **Parallelism:** a slow callback serializes unrelated requests to the same actor. One actor per independent resource can increase concurrency, but a booking spanning two resources now needs coordination rather than one local transition.

---

## ⚖️ Related concurrency patterns

| Pattern | Where the invariant lives | Useful distinction |
|---|---|---|
| Actor | In a state owner's message handler | Ownership and protocol replace direct shared mutation |
| Mutex-protected state | In a critical section followed by every accessor | Direct reads and writes; forgetting the lock can bypass the invariant |
| Channel plus worker | Often in the worker consuming the channel | A channel is a communication primitive; buffering, ownership, and worker count are separate choices |
| Publish/subscribe | In individual subscribers or a separate authority | Fan-out announces an event; it does not select a unique resource owner |
| Database transaction | In constraints and isolation enforced by the database | Can arbitrate across multiple processes and persist the result |
| Supervision tree | In lifecycle policy | Restarts failed work; not itself a mailbox, transaction, or persistence scheme |

---

## 📚 Sources and connections

- [Hewitt, Bishop & Steiger, *A Universal Modular ACTOR Formalism for Artificial Intelligence*](https://www.ijcai.org/Proceedings/73/Papers/027B.pdf) — origins of the abstract model.
- [Erlang process and signal semantics](https://www.erlang.org/doc/system/ref_man_processes.html#signal-delivery) — delivery, ordering, exits, and monitors.
- [Elixir GenServer](https://hexdocs.pm/elixir/GenServer.html) — calls, replies, timeouts, and process lifecycle. [[Erlang]] and [[BEAM]] provide a concrete runtime, not the definition of actors.
