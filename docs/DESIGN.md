# Design

```
 +---------------------------------------------------------------+
 |  4 x BriansRISCV        graph builder        graph engine     |
 |  (L1I + L1D each)       (4 lanes)            (BFS)            |
 |        |                 |  |  |  |  \-- shared port --/      |
 |        +-----------------+--+--+--+-----------+               |
 |               chip_fabric (interleaved by 64-byte line)       |
 |     +-------+-------+-------+-- ... --+-------+               |
 |     |  L3   |  L3   |  L3   |         |  L3   |  x128 slices  |
 |     +---+---+---+---+---+---+-- ... --+---+---+  20 MiB each  |
 |         |       |       |                 |                   |
 |         128 HBM pseudo-channels (64 GB)                       |
 +---------------------------------------------------------------+
```

| File | |
|---|---|
| `rtl/agi/agi_die.sv` | top level |
| `rtl/agi/agi_ctrl.sv` | registers; lets one engine run at a time |
| `rtl/agi/graph_builder.sv` | graph builder |
| `rtl/agi/graph_engine.sv` | breadth-first search |
| `rtl/agi/l3_slice.sv` | one L3 slice per HBM pseudo-channel |
| `rtl/common/`, `rtl/cpu/` | fabric, devices, BriansRISCV cores |
| `sw/agi.h`, `sw/graph.h` | registers and driver |

## The graph in memory

- **buckets**: `PRIME` 32-bit words. A state's bucket is `state mod PRIME`, made non-negative. The word is the index of the first entry, 0 for none.
- **entries**: 16 bytes each, `init_state, action, vect_state, next`. Entry 0 is unused.
- Each chain is sorted by (`init_state`, `action`), signed, with one entry per pair.

Alignment: buckets 4 bytes, entries and records 16 bytes, path 4 bytes.

### Difference from RZNAI_AGI.cpp

The builder does what `create_dict_entry` and `remove_dict_entry` are meant to
do, not exactly what they do today. Running the C++ on small cases shows:

1. `create_dict_entry` stops at the first entry that is not smaller and
   inserts *after* it. When two states share a bucket, their entries end up
   mixed: learning (7,1), (14,1), (7,2) with a prime of 7 gives the chain
   7, 14, 7. `executeBFS` stops at the end of the first run of a state, so it
   never sees (7,2).
2. For the same reason, learning a pair again can add a second entry and leave
   the old one behind.
3. (state 0, action 0) matches the bucket's sentinel, whose fields are 0. The
   value is stored there and no search reads it.
4. `remove_dict_entry` walks on while the state *or* the action matches, so it
   can pass the entry it should remove.

On a chain without these faults the engine and `executeBFS` agree on every
path.

## Graph builder

A batch of records is read four at a time. The bucket is computed in a
32-stage pipeline, one record per cycle. A bucket always goes to the same lane
(`bucket mod LANES`), so records for one bucket are applied in order and two
lanes never touch the same chain. Each lane walks its chain, then updates,
inserts or unlinks.

- Lanes share one counter of used entries. The index a new entry gets depends on timing; the graph does not.
- When entries run out, new pairs are dropped and counted. Updates still work.
- The slot of a forgotten entry is not reused. To compact, clear and learn again.

## Graph engine

Expands states in the order they were found, and actions in increasing order,
so the path is a shortest one and always the same one. States seen are kept in
an on-chip table of `G_VCAP` entries (65,536 at full size). A search that
fills half of it stops with the overflow bit set, and `kb_search` finishes it
in software if it was given scratch memory.

## Registers (base 0x2000_0000)

| Offset | Name | |
|---|---|---|
| 0x000 | INFO | [7:0] build lanes, [63:32] entries in the table of seen states |
| 0x010 | IRQ_EN | bit 0 build done, bit 1 search done |
| 0x018 | IRQ_PEND | write 1 to clear |
| 0x020 | HART_IRQ | harts that take the interrupt |
| 0x100 | BUCKETS | |
| 0x108 | PRIME | 0 is taken as 1 |
| 0x110 | ENTRIES | |
| 0x118 | CAPACITY | highest entry index that may be used |
| 0x120 | USED | entries used; writable while no build runs, to reopen a saved graph |
| 0x200 / 0x208 | RECORDS / COUNT | the batch |
| 0x210 | B_CMD | write 1 build, 2 clear; read bit 0 busy, bit 1 done |
| 0x218-0x230 | NEW, UPDATED, REMOVED, DROPPED | results of the last batch |
| 0x300 / 0x308 / 0x310 | START / GOAL / PATH | |
| 0x318 | G_CMD | write 1 search; read busy, done, found, overflow |
| 0x320 / 0x328 | LEN / VISITED | |

A record is 16 bytes: `init_state, action, vect_state, op` (0 learn, 1
forget). A search given during a build waits for it and sees all of it.

This map differs from the AGI die in BriansBonerCores, so software for one
does not run on the other.

## Size (estimates)

From the estimate for the BriansBonerCores AGI die on an N2-class process:
700-750 mm² of a reticle-limited 858 mm² die, at about 28 Mb/mm² of usable
data, holds about 2.5 GB of L3: 128 slices x 16,384 sets x 20 ways x 64 B. At
16 bytes per entry plus the buckets, that is on the order of 130 million
transitions on chip. These are planning figures, not results from a layout.

## Limits

- States and actions are 32-bit, and the graph holds one next state per (state, action).
- One graph and one search at a time.
- HBM, PCIe and NVMe PHYs and controllers are IP blocks and are not in the RTL.
- The cores on this die have no atomics, so they run bare-metal programs, not the Linux build of the CPU die.
