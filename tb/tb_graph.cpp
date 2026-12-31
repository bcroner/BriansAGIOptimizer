// Both graph engines behind their registers (agi_ctrl.sv), against a reference
// model in C++, with randomized memory timing. No CPU, so it covers far more
// than the programs in sw/ can.
//
//   Vagi_ctrl [+rounds=N] [+seed=N]
//
// Each round lays out a graph at random alignments, clears it, and then runs
// batches of learn/forget records. After each batch the whole graph in memory
// is walked and checked: every chain sorted, no pair twice, contents equal to
// the reference, counters right, nothing written outside the graph. Then
// searches are compared with a reference breadth-first search, state by state.
#include "Vagi_ctrl.h"
#include "verilated.h"
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <queue>
#include <random>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#ifndef TB_LANES
#define TB_LANES 4
#endif
static constexpr int NL = TB_LANES + 1;
static constexpr uint64_t REGS = 0x20000000;

static std::mt19937 rng;
static uint32_t rnd(uint32_t n) { return rng() % n; }

static std::vector<uint8_t> mem;                    // addresses 0 .. size
static uint32_t rd32(uint64_t a) { uint32_t v; std::memcpy(&v, &mem.at(a), 4); return v; }
static void wr32(uint64_t a, uint32_t v) { std::memcpy(&mem.at(a), &v, 4); }

static std::unique_ptr<Vagi_ctrl> top;
static uint64_t cycles = 0;
static int max_lat = 1;
static uint64_t wr_lo = 0, wr_hi = 0;               // the engines may write only here
static int stray = 0;

struct Port { bool busy = false; int wait = 0; std::array<uint8_t, 64> line; uint64_t addr = 0; };
static Port port[NL];

static bool bit(uint32_t v, int i) { return (v >> i) & 1; }

// one clock; each port has at most one access in flight, reads see memory as
// it was when the access was taken (as the fabric's queues guarantee)
static void tick() {
    top->clk = 0;
    top->l_gnt = 0;
    top->eval();
    uint32_t gnt = 0;
    for (int p = 0; p < NL; ++p) {
        Port& q = port[p];
        const bool req = bit(top->l_req, p);
        if (!q.busy && req && rnd(4) != 0) {
            const uint64_t a = top->l_addr.at(2 * p) | uint64_t(top->l_addr.at(2 * p + 1)) << 32;
            const uint64_t la = a & ~63ull;
            if (bit(top->l_we, p)) {
                for (int b = 0; b < 64; ++b) {
                    bool en; uint8_t v;
                    if (bit(top->l_line, p)) {
                        en = (top->l_lmask.at(2 * p + b / 32) >> (b % 32)) & 1;
                        v = uint8_t(top->l_wline.at(16 * p + b / 4) >> (8 * (b % 4)));
                    } else {
                        const int k = b - int(a & 56);
                        uint8_t wm;                 // the port's byte of l_wmask, whatever its width
                        std::memcpy(&wm, reinterpret_cast<const uint8_t*>(&top->l_wmask) + p, 1);
                        en = k >= 0 && k < 8 && ((wm >> k) & 1);
                        v = en ? uint8_t(top->l_wdata.at(2 * p + k / 4) >> (8 * (k % 4))) : 0;
                    }
                    if (!en) continue;
                    if (la + b < wr_lo || la + b >= wr_hi) ++stray; else mem.at(la + b) = v;
                }
                gnt |= 1u << p;                     // writes are posted
            } else {
                q.busy = true; q.wait = int(rnd(uint32_t(max_lat))) + 1; q.addr = a;
                std::memcpy(q.line.data(), &mem.at(la), 64);
                continue;
            }
        }
        if (q.busy && --q.wait <= 0) {
            q.busy = false;
            gnt |= 1u << p;
            for (int w = 0; w < 16; ++w) std::memcpy(&top->l_rline.at(16 * p + w), &q.line[size_t(4 * w)], 4);
            std::memcpy(&top->l_rdata.at(2 * p), &q.line[q.addr & 56], 8);
        }
    }
    top->l_gnt = gnt;
    top->eval();
    top->clk = 1;
    top->eval();
    ++cycles;
}
static void reg_w(uint32_t off, uint64_t v) {
    top->gm_req = 1; top->gm_we = 1; top->gm_addr = REGS + off; top->gm_wdata = v; top->gm_wmask = 0xFF;
    tick();
    top->gm_req = 0; top->gm_we = 0;
}
static uint64_t reg_r(uint32_t off) {
    top->gm_req = 1; top->gm_we = 0; top->gm_addr = REGS + off;
    top->clk = 0; top->eval();
    const uint64_t v = top->gm_rdata;
    tick();
    top->gm_req = 0;
    return v;
}

static int errors = 0;
static void check(bool ok, const char* what) { if (!ok && ++errors <= 20) std::printf("  ERROR: %s (cycle %llu)\n", what, (unsigned long long)cycles); }
static bool wait_done(uint32_t cmd) {
    for (int i = 0; i < 20000000; ++i) if (reg_r(cmd) & 2) return true;
    check(false, "an engine never finished");
    return false;
}

using Ref = std::map<std::pair<int32_t, int32_t>, int32_t>;   // sorted by state, then action

static int64_t bucket(int64_t s, int64_t p) { const int64_t b = s % p; return b < 0 ? b + p : b; }

static std::vector<int32_t> ref_bfs(const Ref& g, int32_t s, int32_t goal, bool& found, size_t& seen_n) {
    std::unordered_map<int32_t, int32_t> par{{s, s}};
    std::queue<int32_t> q; q.push(s);
    found = s == goal;
    while (!q.empty() && !found) {
        const int32_t n = q.front(); q.pop();
        for (auto it = g.lower_bound({n, INT32_MIN}); it != g.end() && it->first.first == n; ++it)
            if (par.emplace(it->second, n).second) {
                if (it->second == goal) { found = true; break; }
                q.push(it->second);
            }
    }
    seen_n = par.size();
    std::vector<int32_t> path{goal};
    if (found) { while (path.back() != s) path.push_back(par.at(path.back())); path = {path.rbegin(), path.rend()}; }
    return path;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    int rounds = 60; uint32_t seed = 1;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a.rfind("+rounds=", 0) == 0) rounds = std::stoi(a.substr(8));
        if (a.rfind("+seed=", 0) == 0) seed = uint32_t(std::stoul(a.substr(6)));
    }
    rng.seed(seed);
    top = std::make_unique<Vagi_ctrl>();
    top->rst_n = 0; top->gm_req = 0;
    for (int i = 0; i < 4; ++i) tick();
    top->rst_n = 1;
    const uint64_t vcap = reg_r(0) >> 32;
    check((reg_r(0) & 0xFF) == TB_LANES, "INFO lanes");

    uint64_t ops = 0, searches = 0, nfound = 0, novf = 0, nfull = 0, nupd = 0, nrem = 0;
    static const uint32_t primes[] = {1, 2, 3, 7, 31, 257, 1009, 7919};
    for (int r = 0; r < rounds; ++r) {
        max_lat = r % 3 == 0 ? 1 : (r % 3 == 1 ? 8 : 60);
        const uint32_t prime = primes[rnd(8)];
        const uint32_t nst = 2 + rnd(prime < 31 ? 60 : 300), nact = 1 + rnd(6);
        const bool small = rnd(6) == 0;             // an entry array that fills up
        const uint32_t cap = small ? 1 + rnd(40) : 6000;
        // layout, with bytes that must stay as they are around each array
        mem.assign(1 << 20, 0);
        for (auto& b : mem) b = uint8_t(rng());
        const uint64_t rec = 0x1000 + 16 * rnd(4), bkt = 0x20000 + 4 * rnd(16);
        const uint64_t ent = ((bkt + 4 * prime + 63) & ~63ull) + 16 * rnd(4), path = 0xF0000 + 4 * rnd(16);
        std::vector<int32_t> st;
        std::set<int32_t> have;
        while (st.size() < nst) {
            int32_t v = int32_t(rng());
            switch (rnd(5)) { case 0: v = int32_t(rnd(40)) - 20; break; case 1: v = int32_t(prime * rnd(1000)) * (rnd(2) ? 1 : -1); break; default: break; }
            if (st.empty()) v = INT32_MIN;
            if (st.size() == 1) v = 0;
            if (have.insert(v).second) st.push_back(v);
        }
        reg_w(0x100, bkt); reg_w(0x108, prime); reg_w(0x110, ent); reg_w(0x118, cap);
        const std::vector<uint8_t> before = mem;
        wr_lo = bkt; wr_hi = bkt + 4 * prime;
        reg_w(0x210, 2);
        wait_done(0x210);
        for (uint32_t i = 0; i < prime; ++i) check(rd32(bkt + 4 * i) == 0, "clear left a bucket set");
        check(reg_r(0x120) == 0, "clear left USED set");
        wr_hi = ent + 16 * (uint64_t(cap) + 1);

        Ref ref;
        uint64_t used = 0;
        bool full = false;
        const int batches = 1 + int(rnd(5));
        for (int b = 0; b < batches; ++b) {
            const uint32_t n = b == 0 ? rnd(1200) : rnd(200);
            uint64_t e_new = 0, e_upd = 0, e_rem = 0;
            for (uint32_t i = 0; i < n; ++i) {
                const int32_t s = st[rnd(nst)], a = int32_t(rnd(nact)) - 2, v = st[rnd(nst)];
                const bool forget = rnd(8) == 0;
                wr32(rec + 16 * i, uint32_t(s)); wr32(rec + 16 * i + 4, uint32_t(a));
                wr32(rec + 16 * i + 8, uint32_t(v)); wr32(rec + 16 * i + 12, forget);
                if (forget) e_rem += ref.erase({s, a});
                else if (ref.insert_or_assign({s, a}, v).second) ++e_new; else ++e_upd;
            }
            ops += n; used += e_new;
            if (used > cap) full = true;
            reg_w(0x200, rec); reg_w(0x208, n); reg_w(0x210, 1);
            // a search given now must wait for the build and see all of it
            bool early = !full && rnd(2);
            const int32_t s0 = st[rnd(nst)], g0 = st[rnd(nst)];
            if (early) {
                wr_hi = path + 4 * 4096;
                reg_w(0x300, uint32_t(s0)); reg_w(0x308, uint32_t(g0)); reg_w(0x310, path); reg_w(0x318, 1);
            }
            wait_done(0x210);
            // walk the graph in memory
            Ref got;
            size_t total = 0;
            for (uint32_t k = 0; k < prime; ++k) {
                bool first = true; std::pair<int32_t, int32_t> last;
                for (uint32_t i = rd32(bkt + 4 * k), steps = 0; i; i = rd32(ent + 16ull * i + 12)) {
                    if (i > cap || ++steps > cap) { check(false, "broken chain"); break; }
                    const std::pair<int32_t, int32_t> key{int32_t(rd32(ent + 16ull * i)), int32_t(rd32(ent + 16ull * i + 4))};
                    check(bucket(key.first, prime) == k, "entry in the wrong bucket");
                    check(first || last < key, "chain out of order or a pair twice");
                    first = false; last = key;
                    got[key] = int32_t(rd32(ent + 16ull * i + 8)); ++total;
                }
            }
            if (!full) {
                check(got == ref && total == ref.size(), "graph differs from the reference");
                check(reg_r(0x218) == e_new && reg_r(0x220) == e_upd && reg_r(0x228) == e_rem && reg_r(0x230) == 0, "counters");
                check(reg_r(0x120) == used, "USED");
                nupd += e_upd; nrem += e_rem;
            } else {
                // which pairs were dropped depends on timing; what is there must be right
                for (auto& [k, v] : got) { auto it = ref.find(k); check(it != ref.end() && it->second == v, "wrong entry in a full graph"); }
                check(reg_r(0x120) == cap, "USED at capacity");
                if (used > cap) ++nfull;
                ref = got; used = cap;
            }
            for (int q = 0; q < 6 && errors == 0; ++q) {
                const int32_t s = early && q == 0 ? s0 : st[rnd(nst)], g = early && q == 0 ? g0 : st[rnd(nst)];
                wr_hi = path + 4 * 4096;
                if (!(early && q == 0)) { reg_w(0x300, uint32_t(s)); reg_w(0x308, uint32_t(g)); reg_w(0x310, path); reg_w(0x318, 1); }
                wait_done(0x318);
                bool found; size_t seen;
                const auto want = ref_bfs(ref, s, g, found, seen);
                const uint64_t status = reg_r(0x318);
                ++searches;
                if (seen * 2 > vcap) { ++novf; check(status & 8, "overflow not reported"); continue; }
                nfound += found;
                check(!(status & 8) && bool(status & 4) == found, "found flag");
                check(reg_r(0x320) == want.size() && reg_r(0x328) == seen, "path length or states seen");
                for (size_t i = 0; i < want.size(); ++i) check(int32_t(rd32(path + 4 * i)) == want[i], "path");
            }
            wr_hi = ent + 16 * (uint64_t(cap) + 1);
            if (errors) break;
        }
        for (uint64_t a = 0x20000; a < bkt; ++a) check(mem[a] == before[a], "wrote before the buckets");
        for (uint64_t a = bkt + 4 * prime; a < ent + 16; ++a) check(mem[a] == before[a], "wrote between the arrays or to entry 0");
        check(stray == 0, "write outside the graph");
        if (errors) { std::printf("round %d (prime %u, %u states, capacity %u) failed\n", r, prime, nst, cap); break; }
    }
    std::printf("%d rounds, %llu records (%llu updates, %llu removals, %llu batches at capacity)\n", rounds, (unsigned long long)ops,
                (unsigned long long)nupd, (unsigned long long)nrem, (unsigned long long)nfull);
    std::printf("%llu searches (%llu found a path, %llu overflowed the map)\n", (unsigned long long)searches, (unsigned long long)nfound,
                (unsigned long long)novf);
    if (errors) std::printf("FAILED: %d errors\n", errors);
    else std::printf("ALL GRAPH TESTS PASSED\n");
    top.reset();                                    // before Verilator's own statics go
    return errors ? 1 : 0;
}
