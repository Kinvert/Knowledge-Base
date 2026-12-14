# From SQL Query to Durable Commit

A [[PostgreSQL]] request has three different success conditions: the planner found an efficient way to locate rows, the transaction saw the intended versions of those rows, and the server acknowledged a commit with the required durability. A fast index scan proves only the first. Use two connections to see the distinction.

---

## Follow one inventory update

The server parses and analyzes a statement, resolves names/types, applies rewrite rules, and plans a path using statistics and cost estimates. The executor requests pages through PostgreSQL's buffer manager; a buffer miss may still hit the OS cache. An index can find candidate row locations, but visibility depends on MVCC, not simply on the index containing the requested key. An update normally creates a new tuple version rather than replacing the version every reader sees.

In a **new disposable database**, run the following once, in autocommit mode. The filler rows make an indexed lookup plausible; a sequential scan on a tiny table is often the right choice.

```sql
CREATE TABLE inventory_lab (sku integer PRIMARY KEY, qty integer NOT NULL CHECK (qty >= 0));
INSERT INTO inventory_lab SELECT n, 10 FROM generate_series(1, 10000) AS g(n);
ANALYZE inventory_lab;
EXPLAIN (ANALYZE, BUFFERS) SELECT qty FROM inventory_lab WHERE sku = 42;
```

On a disposable PostgreSQL 16.2 instance, this lookup produced `Index Scan using inventory_lab_pkey`, with `Index Cond: (sku = 42)`, one estimated row, one actual row, and three shared buffer hits at the scan node. Those are observations for this fixture, not promised cache counts for another server.

Read the plan from the actual scan node: compare estimated vs actual rows; note the index condition or filter and the shared buffer hits/reads. A “shared read” is not proof of a physical disk read. `EXPLAIN` alone estimates; **`EXPLAIN ANALYZE` actually executes the query**, including writes. Use a disposable database for write-plan experiments.

---

## Two sessions: visibility is not durability

Open two SQL clients to the **same database**, not two cursors sharing one transaction. Run each numbered step in order. `BEGIN ... REPEATABLE READ` pins A's snapshot at its first data query. Assume default local durability settings, ordinary logged tables, and no other writers.

| Step | Session | SQL | Observation |
|---|---|---|---|
| 1 | A | `BEGIN ISOLATION LEVEL REPEATABLE READ;` then `SELECT qty FROM inventory_lab WHERE sku=42;` | 10 |
| 2 | B | `BEGIN;` then `UPDATE inventory_lab SET qty=qty-3 WHERE sku=42 AND qty>=3 RETURNING qty;` | B sees 7; it has not committed |
| 3 | A | `SELECT qty FROM inventory_lab WHERE sku=42;` | 10; a normal read does not wait for B to commit |
| 4 | B | `COMMIT;` | B's new version is committed |
| 5 | A | `SELECT qty FROM inventory_lab WHERE sku=42;` | Still 10; A sees its earlier snapshot |
| 6 | A | `COMMIT;` then `SELECT qty FROM inventory_lab WHERE sku=42;` | 7 in the new statement |

For contrast, repeat with **SKU 43** and `READ COMMITTED` in step 1. A still cannot see B's uncommitted update in step 3, but step 5 now returns **7**: a new snapshot is taken per statement. A second *writer* of the same row may wait for B, unlike the ordinary reader above. Keeping the availability test inside the `UPDATE` avoids trusting a stale client-side “quantity available” read. No returned row means no reservation was made.

---

## What survives a crash?

PostgreSQL generates write-ahead log (WAL) records describing changes. For a logged table, WAL covering an affected page must reach durable storage before the changed data page is flushed. With `fsync=on` and ordinary synchronous local commit, the commit acknowledgment waits for the necessary local WAL flush; **it does not require every changed table or index page to have reached its data file**. Checkpoints bound the redo work needed after a crash. Recovery replays needed WAL; an uncommitted tuple version does not become a committed inventory reservation merely because bytes reached disk.

| Observation or setting | What it tells you | What it does not establish |
|---|---|---|
| `UPDATE … RETURNING` | This transaction produced a new value | Commit succeeded |
| `COMMIT` acknowledged with normal local durability | Required WAL is locally durable, assuming storage honors flushes | A remote replica has applied the change or a backup exists |
| `synchronous_commit=off` | Commit can be acknowledged before local WAL flush | Recently acknowledged changes necessarily survive a crash |
| Client loses connection during commit | The client lacks a definitive outcome | That the transaction rolled back; reconcile by a unique operation ID before retrying |
| Old reader still sees 10 | Snapshot rules retain visibility of an older version | B's commit failed |

A checkpoint is not a backup; replaying a committed accidental deletion faithfully reproduces the deletion. For recovery beyond the current cluster, see [[How Snapshots and Backups Preserve Data]]. Long-running snapshots can delay cleanup of obsolete row versions, so keep the teaching sessions short.

---

## Related notes and references

- [[PostgreSQL]], [[Distributed Job Tracing]], [[Oban]] — durable transitions and why a worker receipt is separate from a database commit.
- PostgreSQL manual: [query processing](https://www.postgresql.org/docs/current/query-path.html), [using EXPLAIN](https://www.postgresql.org/docs/current/using-explain.html), [transaction isolation](https://www.postgresql.org/docs/current/transaction-iso.html), [WAL](https://www.postgresql.org/docs/current/wal-intro.html), and [asynchronous commit](https://www.postgresql.org/docs/current/wal-async-commit.html).
