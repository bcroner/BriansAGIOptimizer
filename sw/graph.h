// Driver for the AGI core: build a Knowledge Bank graph and search it.
//
//   kb_open(&g)                 give the graph's memory to the engines, empty it
//   kb_learn(recs, n)           apply n learn/forget records; returns how many
//                               new pairs did not fit
//   kb_search(&g, s, goal, &f)  shortest path from s to goal in g.path, start
//                               and goal included; returns its length. When no
//                               path exists, f is 0 and the path is just goal.
//                               Negative: more states than anything here holds
//
// A search that outgrows the engine's on-chip map is finished in software,
// if the caller gave the scratch arrays for it.
#pragma once
#include "agi.h"

typedef struct {
    uint32_t*   buckets;    // prime words
    uint32_t    prime;
    kb_entry_t* entries;    // capacity + 1 of them
    uint32_t    capacity;
    int32_t*    path;
    // for searches larger than the engine's map; may be 0
    uint32_t    scratch;    // slots in each of the arrays below, a power of 2
    int32_t    *skey, *spar, *squeue;
    uint8_t*    sused;
} kb_t;

static inline uint32_t kb_bucket(int32_t s, uint32_t p) {
    const int64_t b = (int64_t)s % (int64_t)p;
    return (uint32_t)(b < 0 ? b + p : b);
}

static inline void kb_wait(volatile uint64_t* cmd) { while (!(*cmd & 2)) {} }

static void kb_open(const kb_t* g) {
    *KB_BUCKETS = (uint64_t)(uintptr_t)g->buckets;
    *KB_PRIME = g->prime;
    *KB_ENTRIES = (uint64_t)(uintptr_t)g->entries;
    *KB_CAPACITY = g->capacity;
    *G_PATH = (uint64_t)(uintptr_t)g->path;
    *B_CMD = 2;
    kb_wait(B_CMD);
}

static uint32_t kb_learn(const kb_record_t* recs, uint32_t n) {
    *B_RECORDS = (uint64_t)(uintptr_t)recs;
    *B_COUNT = n;
    __asm__ volatile("fence" ::: "memory");      // the records are in memory before the command
    *B_CMD = 1;
    kb_wait(B_CMD);
    return (uint32_t)*B_DROPPED;
}

// the search in software: same order, same path as the engine
static uint32_t kb_slot(const kb_t* g, int32_t k) {
    uint32_t h = (uint32_t)k * 2654435761u;
    h ^= h >> 16;
    h &= g->scratch - 1;
    while (g->sused[h] && g->skey[h] != k) h = (h + 1) & (g->scratch - 1);
    return h;
}
static int32_t kb_search_sw(const kb_t* g, int32_t s, int32_t goal, int* found) {
    uint32_t n = 1, qh = 0, qt = 0;
    for (uint32_t i = 0; i < g->scratch; ++i) g->sused[i] = 0;
    uint32_t k = kb_slot(g, s);
    g->sused[k] = 1; g->skey[k] = s; g->spar[k] = s;
    g->squeue[qt++] = s;
    *found = s == goal;
    while (qh < qt && !*found) {
        const int32_t node = g->squeue[qh++];
        uint32_t i = g->buckets[kb_bucket(node, g->prime)];
        while (i && g->entries[i].init_state != node) i = g->entries[i].next;
        for (; i && g->entries[i].init_state == node; i = g->entries[i].next) {
            const int32_t v = g->entries[i].vect_state;
            k = kb_slot(g, v);
            if (g->sused[k]) continue;
            if (++n >= g->scratch) return -1;
            g->sused[k] = 1; g->skey[k] = v; g->spar[k] = node;
            if (v == goal) { *found = 1; break; }
            g->squeue[qt++] = v;
        }
    }
    int32_t len = 1;
    if (*found) for (int32_t t = goal; t != s; t = g->spar[kb_slot(g, t)]) ++len;
    int32_t t = goal;
    for (int32_t i = len - 1; i >= 0; --i) { g->path[i] = t; if (i) t = g->spar[kb_slot(g, t)]; }
    return len;
}

static int32_t kb_search(const kb_t* g, int32_t s, int32_t goal, int* found) {
    *G_START = (uint64_t)(uint32_t)s;
    *G_GOAL = (uint64_t)(uint32_t)goal;
    *G_CMD = 1;
    kb_wait(G_CMD);
    const uint64_t st = *G_CMD;
    if (st & 8) return g->scratch ? kb_search_sw(g, s, goal, found) : -1;
    *found = (st >> 2) & 1;
    return (int32_t)*G_LEN;
}
