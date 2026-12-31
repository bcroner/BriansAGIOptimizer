# BriansAGIOptimizer
AGI core to enhance performance of AGI-related activities such as building a graph and running breadth-first-search. (We don't use signed-integer neural networks because ANNs just cut down on sensory input size for the AGI to cranialize.) It's nursing student Natasha's turn for me to show off for her this time.

## What it is

SystemVerilog for a die that keeps an AGI's Knowledge Bank, the
graph of (state, action) -> next state it has learned, and plans over it:

- **Graph builder**: hardware that adds, updates and forgets transitions, four chains at a time.
- **Graph engine**: hardware breadth-first search from a state to a goal. It writes the shortest path to memory.
- **Four BriansRISCV cores** to run the rest of the AGI.
- **2.5 GiB of L3**, most of the die, so that the graph stays on chip.

[docs/DESIGN.md](docs/DESIGN.md) has the block diagram, memory format, register map, sizing and limits.

## Using it

```c
#include "graph.h"
kb_t g = { buckets, PRIME, entries, CAPACITY, path };
kb_open(&g);                                   // empty graph

kb_record_t r = { state, action, next_state, KB_LEARN };
kb_learn(&r, 1);                               // or thousands at once

int found;
int32_t len = kb_search(&g, state, goal, &found);   // path[0..len-1]
```

## Building and testing

You need Verilator 5, g++ and riscv64-unknown-elf-gcc
(on Ubuntu 24.04: `apt install verilator g++ gcc-riscv64-unknown-elf`).

```
make test        # lint, graph, sw, isa: about 12 minutes on 2 cores
make graph       # just the two graph engines: under a minute
```

| Check | Result |
|---|---|
| `make lint`: whole die, all Verilator warnings | clean |
| `make lint-full`: 128 HBM channels, 2.5 GiB L3 | clean |
| `make graph`: 600 random graphs, every chain in memory and every path compared with a C++ reference, random memory timing | pass |
| `make sw`: `hello`, `smp_demo`, `graph_test` on the four cores | pass |
| `make synth`: both engines and their registers (64-entry search table) through Yosys synthesis | about 97,000 generic cells, no latches, no problems found by `check` |
| `make isa`: riscv-tests rv64ui, um, mi, si, and ui, um under virtual memory | 156 / 156 |

`graph_test`, engines against the same work in C on one of the die's cores
(small simulated die: 4 HBM channels, 256 KiB of L3):

| | C, cycles | Hardware, cycles | |
|---|---|---|---|
| build: 2,250 records into a graph of about 1,100 entries | 501,003 | 150,281 | 3.3x |
| search: 17 breadth-first searches | 482,882 | 127,661 | 3.8x |

These are simulated cycles. Only the two engines have been through synthesis, to
generic gates. Nothing has been through place and route or silicon, so there are
no measured clock, area or power figures.

## Where it comes from

The cores, fabric, L3 and search engine come from
[BriansBonerCores](https://github.com/bcroner/BriansBonerCores) (its AGI die).
This version leaves out that die's integer neural network engine and adds the
graph builder. The graph and search are those of
[RZNAI_AGI](https://github.com/bcroner/RZNAI_AGI).

## License

GNU AGPL v3, see [LICENSE](LICENSE).
