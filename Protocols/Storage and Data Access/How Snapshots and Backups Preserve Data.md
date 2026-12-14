# How Snapshots and Backups Preserve Data

A snapshot preserves a view at a point in time; a backup is a recoverable copy with a defined failure boundary. A same-volume snapshot can be excellent for undoing a mistaken edit and useless after that volume dies. The evidence for recovery is a **restore into an empty destination** plus an application-level check, not a green upload indicator.

---

## Follow one changed block

In a copy-on-write filesystem, a snapshot initially references an existing tree of blocks. Later writes allocate new blocks for changed data/metadata; the older tree still references the prior versions. Creating the snapshot need not duplicate every byte, but keeping it pins space as the live dataset changes. Deleting a snapshot only frees blocks no longer referenced elsewhere. The snapshot and live tree may still depend on the same device, controller, keys, and administrator.

An incremental transfer uses a known baseline and a change record or comparison to send only differences. The receiving side must have the required parent/baseline for a differential stream or backup chain; prune dependencies according to the tool's rules. Deduplicating repositories may present each restore point as a complete tree while sharing chunks internally. **Transfer size, restore shape, and independence from the source are different properties.**

| Mechanism | Useful against | Main dependency or blind spot |
|---|---|---|
| Same-disk snapshot | Recent accidental edits | Disk/pool failure or privileged deletion of snapshots |
| Mirror/replica | Loss of a device or service instance | Deletions and logical corruption can propagate immediately |
| Versioned off-host backup | Source loss and a bad recent version | Retention, credentials, keys, integrity, restore bandwidth |
| Offline or independently protected copy | Loss of production and its administrative access | Media/key availability and actual restore procedure |
| Database base backup + continuous WAL | Reconstructing a cluster to a chosen time | Compatible base, continuous retained logs, tested recovery target |

---

## Worked restore: recover the right state, not just some bytes

This standard-library Python drill creates a temporary SQLite database, takes a **database-aware** backup, changes the source afterwards, and restores from a separate archive into an initially empty directory. The two directories are on the same host for the exercise; they are **not** independent failure domains. It demonstrates application-consistent snapshot/restore semantics, not a filesystem COW implementation.

```python
from contextlib import closing
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
import shutil
import sqlite3

with TemporaryDirectory() as temp:
    root = Path(temp)
    archive, restore = root / 'archive', root / 'restore'
    archive.mkdir(); restore.mkdir()
    copy = archive / 'stock.db'
    with closing(sqlite3.connect(root / 'live.db')) as live:
        live.execute('PRAGMA journal_mode=WAL')
        live.execute('CREATE TABLE stock (sku TEXT PRIMARY KEY, qty INTEGER NOT NULL)')
        live.execute('INSERT INTO stock VALUES (?, ?)', ('0017', 8))
        live.commit()
        with closing(sqlite3.connect(copy)) as dest:
            live.backup(dest)               # consistent image, including committed WAL data
        live.execute('UPDATE stock SET qty=99')
        live.commit()
        assert live.execute('SELECT qty FROM stock').fetchone() == (99,)
    expected = sha256(copy.read_bytes()).digest()  # keep a protected manifest in production
    assert not any(restore.iterdir())
    recovered = restore / 'stock.db'
    shutil.copyfile(copy, recovered)
    assert sha256(recovered.read_bytes()).digest() == expected
    with closing(sqlite3.connect(recovered)) as db:
        assert db.execute('PRAGMA integrity_check').fetchone() == ('ok',)
        assert db.execute('SELECT sku, qty FROM stock').fetchall() == [('0017', 8)]
    print('Restored stock 0017 = 8, not the later value 99')
```

A transfer hash detects a changed artifact, not a wrong recovery point. An integrity check can pass on a perfectly healthy *empty* database. The final query checks that the earlier **business state** returned, including the leading zero in the SKU. The source is neither overwritten nor used to reconstruct the expected row.

---

## Turn a demo into a recovery drill

1. Define **RPO** (maximum tolerable data loss in time) and **RTO** (maximum tolerable recovery time). A daily copy alone cannot promise a five-minute RPO. Budget RTO for provisioning, transfer, replay, verification, credential recovery, and application startup.
2. Capture a consistent set. A live database's main file alone may omit committed WAL changes. Use a database backup API/export or a supported atomic snapshot covering all required files and logs. A crash-consistent volume image is not automatically consistent across a database and a separate object store.
3. Record backup ID, time/recovery point, dependencies, application version, and protected checksums. Store an independent copy and test access with **recovery** credentials, not just the production host's cached session. Keep decryption keys recoverable separately from the encrypted media.
4. Restore to an isolated destination with outgoing mail, webhooks, and job consumers disabled. Time the run. Open the application, query known records and attachments, check counts/constraints, and verify restored permissions. Avoid treating an old job queue as permission to repeat real external actions.
5. Test more than “latest”: restore a point *before* a deliberate change and verify the change is absent. Exercise retention boundaries and a missing/corrupt incremental dependency. Record the last proven restore point, actual time, and unresolved dependencies.

---

## Related notes and sources

- [[Storage and Data Access]], [[S3]], [[PostgreSQL]], [[From SQL Query to Durable Commit]].
- [OpenZFS: snapshots](https://openzfs.github.io/openzfs-docs/man/master/8/zfs-snapshot.8.html) and [send streams](https://openzfs.github.io/openzfs-docs/man/master/8/zfs-send.8.html).
- [SQLite Online Backup API](https://www.sqlite.org/backup.html) and [PostgreSQL continuous archiving and point-in-time recovery](https://www.postgresql.org/docs/current/continuous-archiving.html).
