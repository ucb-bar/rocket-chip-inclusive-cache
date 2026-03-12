# Rocket Chip Inclusive Cache

Coherent last-level (L2) inclusive cache implementing TileLink 1.8.1. This is the default L2 cache backing BOOM's L1D and L1I.

## Source Location

All sources in `design/craft/inclusivecache/src/`:

### Key Files
- `InclusiveCache.scala` — Top-level cache module. Diplomacy node, instantiates scheduler and banked store
- `Scheduler.scala` — Request scheduling and arbitration across channels (A, B, C, D, E)
- `MSHR.scala` — Miss Status Holding Registers. Tracks outstanding misses and coherence transactions
- `Directory.scala` — Tag directory. Tracks cache line state (MOESI-like), client tracking for coherence
- `BankedStore.scala` — Data storage organized into banks for bandwidth
- `Parameters.scala` — `InclusiveCacheParameters`: nWays, nSets, capacityKB, etc.
- `Configs.scala` — Config fragments (`WithInclusiveCache`)
- `Control.scala` — Cache control (flush, invalidate)
- `ListBuffer.scala` — Linked-list buffer for MSHR data storage

### TileLink Channel Modules
- `SinkA.scala` — Handles incoming Acquire/Get/Put requests from L1
- `SinkC.scala` — Handles incoming Release/ProbeAck from L1
- `SinkD.scala` — Handles incoming Grant from memory
- `SinkE.scala` — Handles incoming GrantAck from L1
- `SinkX.scala` — Handles flush/invalidate requests
- `SourceA.scala` — Sends Acquire to memory
- `SourceB.scala` — Sends Probe to L1
- `SourceC.scala` — Sends Release to memory
- `SourceD.scala` — Sends Grant/AccessAck to L1
- `SourceE.scala` — Sends GrantAck to memory
- `SourceX.scala` — Internal control source
- `QueuedRequest.scala` — Queued request buffer

## Configuration

Default MegaBoom L2 config (set in chipyard's `AbstractConfig`):
```scala
new freechips.rocketchip.subsystem.WithInclusiveCache(
  nWays = 8,
  capacityKB = 512,
  outerLatencyCycles = 40,
  subBankingFactor = 4
)
```

## BOOM Relevance

- L2 MSHR capacity directly affects memory-bound workload performance
- `outerLatencyCycles` models DRAM latency in simulation
- L2 is inclusive: every L1 line is also in L2, so L2 capacity must be >= L1D + L1I
- Coherence probes (Sink B → Source B) handle multi-core cache coherence
- For single-core BOOM optimization, coherence overhead is minimal
