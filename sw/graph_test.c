// The AGI core on the whole die: builds a Knowledge Bank with the graph
// builder and with a C version on the same core, checks that both hold the
// same graph, then compares searches on the engine with searches in C.
// Prints the cycles of each. Also checks the done interrupts, and a search
// too large for the engine's map, which the driver finishes in software.
#include "brv.h"
#include "graph.h"

#define PRIME    1009
#define NSTATES  400
#define NRECS    1500
#define SEARCHES 24
#define CAP      1500
#define SCRATCH  1024

static uint32_t   hb[PRIME] __attribute__((aligned(64))), cb[PRIME] __attribute__((aligned(64)));
static kb_entry_t he[CAP + 1] __attribute__((aligned(64))), ce[CAP + 1] __attribute__((aligned(64)));
static kb_record_t recs[NRECS] __attribute__((aligned(64)));
static int32_t states[NSTATES], hpath[SCRATCH] __attribute__((aligned(64))), cpath[SCRATCH];
static int32_t skey[SCRATCH], spar[SCRATCH], squeue[SCRATCH];
static uint8_t sused[SCRATCH];
static uint32_t cused;

static uint32_t seed = 2026;
static uint32_t rnd(void) { seed = seed * 1103515245u + 12345u; return seed >> 8; }

// what the builder does, in C
static void c_apply(const kb_record_t* r) {
    uint32_t* link = &cb[kb_bucket(r->init_state, PRIME)];
    while (*link) {
        kb_entry_t* e = &ce[*link];
        if (e->init_state > r->init_state || (e->init_state == r->init_state && e->action >= r->action)) break;
        link = &e->next;
    }
    kb_entry_t* e = &ce[*link];
    const int same = *link && e->init_state == r->init_state && e->action == r->action;
    if (r->op == KB_FORGET) { if (same) *link = e->next; return; }
    if (same) { e->vect_state = r->vect_state; return; }
    const uint32_t n = ++cused;
    ce[n].init_state = r->init_state; ce[n].action = r->action; ce[n].vect_state = r->vect_state;
    ce[n].next = *link;
    *link = n;
}

static volatile uint32_t irqs;
__attribute__((interrupt("machine"))) static void on_trap(void) {
    irqs |= (uint32_t)*AGI_IRQ_PEND;
    *AGI_IRQ_PEND = 3;
}

static int same_graph(void) {
    for (uint32_t b = 0; b < PRIME; ++b) {
        uint32_t i = hb[b], j = cb[b];
        for (; i && j; i = he[i].next, j = ce[j].next)
            if (he[i].init_state != ce[j].init_state || he[i].action != ce[j].action || he[i].vect_state != ce[j].vect_state) return 0;
        if (i || j) return 0;
    }
    return 1;
}

int main(void) {
    if (CSRR(mhartid) != 0) for (;;) __asm__ volatile("wfi");
    for (int i = 0; i < NSTATES; ++i) {
        int dup;
        do {
            states[i] = (int32_t)(rnd() * 2654435761u);
            if (i % 5 == 0) states[i] = (int32_t)((rnd() % 1000) * PRIME + 3);   // these share a bucket
            if (i % 7 == 0) states[i] = -states[i];
            dup = 0;
            for (int j = 0; j < i; ++j) dup |= states[j] == states[i];
        } while (dup);
    }
    const kb_t hw = { hb, PRIME, he, CAP, hpath, SCRATCH, skey, spar, squeue, sused };
    const kb_t c  = { cb, PRIME, ce, CAP, cpath, SCRATCH, skey, spar, squeue, sused };

    // touch the graph's memory so that stale L1 lines would be caught
    for (uint32_t i = 0; i < PRIME; ++i) hb[i] = 0xDEAD;
    kb_open(&hw);
    for (uint32_t i = 0; i < PRIME; ++i) if (hb[i]) fail(1);

    // two batches: the second one mostly relearns and forgets
    uint64_t t_hw = 0, t_c = 0;
    for (int pass_no = 0; pass_no < 2; ++pass_no) {
        const uint32_t n = pass_no ? NRECS / 2 : NRECS;
        for (uint32_t i = 0; i < n; ++i) {
            recs[i].init_state = states[rnd() % (NSTATES - 40)];     // the last 40 have no way out
            recs[i].action = (int32_t)(rnd() % 4) - 1;
            recs[i].vect_state = states[rnd() % NSTATES];
            recs[i].op = rnd() % 8 == 0 ? KB_FORGET : KB_LEARN;
        }
        const uint64_t a = *MTIME;
        if (kb_learn(recs, n)) fail(2);
        const uint64_t b = *MTIME;
        for (uint32_t i = 0; i < n; ++i) c_apply(&recs[i]);
        const uint64_t e = *MTIME;
        t_hw += b - a; t_c += e - b;
        if (!same_graph()) fail(3);
        if (*KB_USED != cused) fail(4);
    }
    puts_("build: "); putu(NRECS + NRECS / 2); puts_(" records, "); putu(cused); puts_(" entries: C ");
    putu(t_c); puts_(" cycles, builder "); putu(t_hw); puts_(" cycles\n");

    // searches
    const uint64_t vcap = *AGI_INFO >> 32;
    uint64_t s_hw = 0, s_c = 0, nfound = 0, novf = 0;
    for (int n = 0; n < SEARCHES; ++n) {
        const int32_t s = states[rnd() % NSTATES], g = n ? states[rnd() % NSTATES] : s;
        int f0, f1;
        const uint64_t a = *MTIME;
        const int32_t l0 = kb_search(&hw, s, g, &f0);
        const uint64_t b = *MTIME;
        const int32_t l1 = kb_search_sw(&c, s, g, &f1);
        const uint64_t e = *MTIME;
        if (*G_CMD & 8) { novf++; if (*G_VISITED * 2 > vcap) fail(5); }
        else { s_hw += b - a; s_c += e - b; }
        nfound += (uint64_t)f1;
        if (l0 != l1 || f0 != f1) fail(6);
        for (int32_t i = 0; i < l0; ++i) if (hpath[i] != cpath[i]) fail(7);
    }
    puts_("search: "); putu(SEARCHES); puts_(" searches, "); putu(nfound); puts_(" found, "); putu(novf);
    puts_(" finished in software; the others: C "); putu(s_c); puts_(" cycles, engine "); putu(s_hw); puts_(" cycles\n");

    // done interrupts
    CSRW(mtvec, (uintptr_t)on_trap);
    *AGI_IRQ_PEND = 3;
    *AGI_IRQ_EN = 3;
    *AGI_HART_IRQ = 1;
    CSRS(mie, 1u << 11);
    CSRS(mstatus, 1u << 3);
    *B_COUNT = 1;
    *B_CMD = 1;
    *G_CMD = 1;
    while (irqs != 3) {}
    puts_("interrupts: build and search\n");
    pass();
    return 0;
}
