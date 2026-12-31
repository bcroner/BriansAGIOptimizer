// Graph builder: adds what the AGI has learned to the Knowledge Bank, in
// hardware. It is the counterpart of the graph engine, which searches it.
//
// Input: COUNT transition records in memory, 16 bytes each:
//   int32 init_state, int32 action, int32 vect_state, uint32 op
//   op 0  learn:  (init_state, action) now leads to vect_state
//   op 1  forget: remove (init_state, action)
// Output: the graph in memory, in the format graph_engine.sv reads:
//   buckets  PRIME 32-bit words, index of the first entry (0 = empty)
//   entries  16 bytes each: init_state, action, vect_state, next; 0 unused
// Each chain is kept sorted by (init_state, action), both signed, with one
// entry per pair, so the entries of a state are always next to each other
// (the search relies on that).
//
// How it works:
//   fetch    reads the records, a line (4 records) at a time
//   divide   a 32-stage pipeline: bucket = init_state mod PRIME, non-negative
//   lanes    LANES of them, each with its own fabric port. A bucket always
//            goes to the same lane (bucket mod LANES), through a queue, so
//            records for one bucket are applied in the order they were given
//            and no two lanes ever touch the same chain
// New entries take the next free index, shared by the lanes. When the entry
// array is full, new pairs are dropped and counted; updates still work. The
// slot of a forgotten entry is not reused.
//
// CLEAR writes zeros to the bucket array and frees every entry.
module graph_builder #(
    parameter int unsigned LANES = 4,        // power of 2, at least 2
    parameter int unsigned QD    = 4,        // records queued per lane, power of 2
    localparam int unsigned LB   = $clog2(LANES),
    localparam int unsigned QB   = $clog2(QD)
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start_build,
    input  logic        start_clear,
    input  logic [63:0] records,             // 16-byte aligned
    input  logic [31:0] count,
    input  logic [63:0] buckets,             // 4-byte aligned
    input  logic [31:0] prime,               // not 0
    input  logic [63:0] entries,             // 16-byte aligned
    input  logic [31:0] capacity,            // highest entry index that may be used
    input  logic        used_we,             // software sets the entry count
    input  logic [31:0] used_wdata,
    output logic [31:0] used,                // entries used so far (the last index given out)
    output logic        busy,
    output logic        done_pulse,
    output logic [31:0] n_new,               // results of the last build
    output logic [31:0] n_updated,
    output logic [31:0] n_removed,
    output logic [31:0] n_dropped,
    // fabric port for records and clearing
    output logic         f_req,
    output logic         f_we,
    output logic [63:0]  f_addr,
    output logic [63:0]  f_lmask,            // the data of a clear is zero
    input  logic         f_gnt,
    input  logic [511:0] f_rline,
    // fabric ports of the lanes (line accesses only)
    output logic [LANES-1:0]        l_req,
    output logic [LANES-1:0]        l_we,
    output logic [LANES-1:0][63:0]  l_addr,
    output logic [LANES-1:0][511:0] l_wline,
    output logic [LANES-1:0][63:0]  l_lmask,
    input  logic [LANES-1:0]        l_gnt,
    input  logic [LANES-1:0][511:0] l_rline
);
    typedef struct packed {
        logic        forget;
        logic [31:0] vect, action, state;
    } rec_t;

    // ---------------- control, record fetch, clear ----------------
    typedef enum logic [2:0] { IDLE, READ, ISSUE, DRAIN, CLEAR } st_e;
    st_e st;
    logic [63:0]  r_rec, r_buckets, r_entries, c_addr, c_end;
    logic [31:0]  r_prime, r_cap, left;
    logic [511:0] rline;

    logic         pipe_go;                   // the divider advances this cycle
    logic         pipe_empty, lanes_idle;
    wire          issue = st == ISSUE && pipe_go;

    assign busy = st != IDLE;

    // zero the bytes of this line that lie inside [r_buckets, c_end)
    always_comb begin
        f_req   = st == READ || st == CLEAR;
        f_we    = st == CLEAR;
        f_addr  = st == CLEAR ? c_addr : {r_rec[63:6], 6'd0};
        f_lmask = '0;
        if (st == CLEAR)
            for (int b = 0; b < 64; b++)
                f_lmask[b] = (c_addr + 64'(b)) >= r_buckets && (c_addr + 64'(b)) < c_end;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; done_pulse <= 1'b0;
            r_rec <= '0; r_buckets <= '0; r_entries <= '0; r_prime <= 32'd1; r_cap <= '0;
            left <= '0; rline <= '0; c_addr <= '0; c_end <= '0;
        end else begin
            done_pulse <= 1'b0;
            case (st)
                IDLE: if (start_build || start_clear) begin
                    r_rec <= records; r_buckets <= buckets; r_entries <= entries;
                    r_prime <= prime; r_cap <= capacity; left <= count;
                    c_addr <= {buckets[63:6], 6'd0};
                    c_end  <= buckets + {30'd0, prime, 2'b00};
                    if (start_clear) st <= CLEAR;
                    else             st <= (count == 0) ? DRAIN : READ;
                end
                READ: if (f_gnt) begin
                    rline <= f_rline;
                    st <= ISSUE;
                end
                ISSUE: if (issue) begin
                    r_rec <= r_rec + 64'd16;
                    left  <= left - 1;
                    if (left == 1)                 st <= DRAIN;
                    else if (r_rec[5:4] == 2'd3)   st <= READ;
                end
                CLEAR: if (f_gnt) begin
                    c_addr <= c_addr + 64'd64;
                    if (c_addr + 64'd64 >= c_end) st <= DRAIN;
                end
                DRAIN: if (pipe_empty && lanes_idle) begin
                    done_pulse <= 1'b1;
                    st <= IDLE;
                end
                default: st <= IDLE;
            endcase
        end
    end

    // ---------------- bucket = state mod prime (32 stages, one bit each) ----------------
    // stage s holds a record whose top s bits have been divided
    logic [32:0] dv_v;
    rec_t        dv_r   [33];
    logic [31:0] dv_num [33];                // the bits still to divide, left-aligned
    logic [31:0] dv_rem [33];
    wire [127:0] irec = rline[128 * 32'(r_rec[5:4]) +: 128];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) dv_v <= '0;
        else if (pipe_go) dv_v <= {dv_v[31:0], issue};
    end
    always_ff @(posedge clk)
        if (pipe_go) begin
            dv_r[0]   <= '{forget: irec[96], vect: irec[95:64], action: irec[63:32], state: irec[31:0]};
            dv_num[0] <= irec[31] ? -irec[31:0] : irec[31:0];
            dv_rem[0] <= '0;
            for (int s = 0; s < 32; s++) begin
                logic [32:0] t;
                t = {dv_rem[s], dv_num[s][31]};
                if (t >= {1'b0, r_prime}) t = t - {1'b0, r_prime};
                dv_r[s+1]   <= dv_r[s];
                dv_num[s+1] <= {dv_num[s][30:0], 1'b0};
                dv_rem[s+1] <= t[31:0];
            end
        end
    // the remainder of |state|, moved to 0 .. prime-1 for a negative state
    wire [31:0]   bkt  = (dv_r[32].state[31] && dv_rem[32] != 0) ? r_prime - dv_rem[32] : dv_rem[32];
    wire [LB-1:0] blane = bkt[LB-1:0];
    wire unused_num = &{1'b0, dv_num[32], irec[127:97]};

    logic [LANES-1:0] q_full, q_push, idle;
    assign pipe_go    = !(dv_v[32] && q_full[blane]);
    assign pipe_empty = dv_v == '0;
    assign lanes_idle = &idle;
    always_comb begin
        q_push = '0;
        q_push[blane] = dv_v[32] && !q_full[blane];
    end

    // ---------------- entry allocation and counters, shared by the lanes ----------------
    logic [LANES-1:0]       al_req;          // the lane needs a new entry this cycle
    logic [LANES-1:0]       al_ok;
    logic [LANES-1:0][31:0] al_idx;
    logic [LANES-1:0]       ev_upd, ev_rem;
    logic [31:0] used_nx, drop_nx, new_nx, upd_nx, rem_nx;
    always_comb begin
        used_nx = used;
        new_nx  = n_new;
        drop_nx = n_dropped;
        upd_nx  = n_updated;
        rem_nx  = n_removed;
        for (int i = 0; i < int'(LANES); i++) begin
            al_ok[i]  = used_nx < r_cap;
            al_idx[i] = used_nx + 1;
            if (al_req[i]) begin
                if (al_ok[i]) begin used_nx = used_nx + 1; new_nx = new_nx + 1; end
                else drop_nx = drop_nx + 1;
            end
            upd_nx = upd_nx + 32'(ev_upd[i]);
            rem_nx = rem_nx + 32'(ev_rem[i]);
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            used <= '0; n_new <= '0; n_dropped <= '0; n_updated <= '0; n_removed <= '0;
        end else if (st == IDLE) begin
            if (start_clear) used <= '0;
            else if (used_we) used <= used_wdata;
            if (start_build || start_clear) begin
                n_new <= '0; n_dropped <= '0; n_updated <= '0; n_removed <= '0;
            end
        end else begin
            used <= used_nx; n_new <= new_nx; n_dropped <= drop_nx; n_updated <= upd_nx; n_removed <= rem_nx;
        end
    end

    // ---------------- lanes ----------------
    typedef enum logic [2:0] { L_IDLE, L_HEAD, L_READ, L_CMP, L_ALLOC, L_ENTRY, L_LINK, L_VECT } lst_e;
    genvar g;
    generate
        for (g = 0; g < LANES; g++) begin : gen_lane
            // the lane's queue
            rec_t          q_r [QD];
            logic [31:0]   q_b [QD];
            logic [QB:0]   qn;
            logic [QB-1:0] qh, qt;
            lst_e          ls;
            wire           pop = ls == L_IDLE && qn != 0;
            assign q_full[g] = qn == (QB+1)'(QD);
            assign idle[g]   = ls == L_IDLE && qn == 0;

            always_ff @(posedge clk)
                if (q_push[g]) begin q_r[qt] <= dv_r[32]; q_b[qt] <= bkt; end
            always_ff @(posedge clk or negedge rst_n)
                if (!rst_n) begin qn <= '0; qh <= '0; qt <= '0; end
                else begin
                    if (q_push[g]) qt <= qt + 1'b1;
                    if (pop)       qh <= qh + 1'b1;
                    qn <= qn + (QB+1)'(q_push[g]) - (QB+1)'(pop);
                end

            rec_t         r;
            logic [31:0]  prev, idx, nxt;    // entry before (0 = the bucket), entry looked at, new link
            logic [31:0]  fresh;             // the new entry's index
            logic [63:0]  baddr;             // the bucket's address
            logic [511:0] line;              // the line that holds entry idx

            function automatic logic [63:0] eaddr(input logic [31:0] i);
                return r_entries + {28'd0, i, 4'd0};
            endfunction

            // entry idx against the record's key, signed
            /* verilator lint_off UNUSEDSIGNAL */   // the old vect_state, and the offset in the line
            logic [127:0] e;
            logic         eq, lt;
            wire [63:0]   ia = eaddr(idx);
            always_comb begin
                e  = line[128 * 32'(ia[5:4]) +: 128];
                eq = e[31:0] == r.state && e[63:32] == r.action;
                lt = $signed(e[31:0]) < $signed(r.state) ||
                     (e[31:0] == r.state && $signed(e[63:32]) < $signed(r.action));
            end
            wire [31:0]  enext = e[127:96];
            wire [63:0]  na    = eaddr(enext);
            /* verilator lint_on UNUSEDSIGNAL */

            // the one access of each state
            logic [63:0] a;                  // byte address
            logic [15:0] m;                  // byte mask from a
            always_comb begin
                a = baddr;
                m = 16'h000F;
                l_wline[g] = '0;
                case (ls)
                    L_READ:  a = ia;
                    L_ENTRY: begin a = eaddr(fresh); m = 16'hFFFF; l_wline[g] = {4{nxt, r.vect, r.action, r.state}}; end
                    L_VECT:  begin a = ia + 64'd8; l_wline[g] = {16{r.vect}}; end
                    L_LINK:  begin a = prev == 0 ? baddr : eaddr(prev) + 64'd12; l_wline[g] = {16{nxt}}; end
                    default: ;
                endcase
                l_req[g]   = ls inside {L_HEAD, L_READ, L_ENTRY, L_VECT, L_LINK};
                l_we[g]    = ls inside {L_ENTRY, L_VECT, L_LINK};
                l_addr[g]  = {a[63:6], 6'd0};
                l_lmask[g] = l_we[g] ? 64'(m) << a[5:0] : '0;
            end
            wire [31:0] head = l_rline[g][32 * 32'(baddr[5:2]) +: 32];

            assign al_req[g] = ls == L_ALLOC;
            assign ev_upd[g] = ls == L_CMP && eq && !r.forget;
            assign ev_rem[g] = ls == L_CMP && eq && r.forget;

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    ls <= L_IDLE; r <= '0; prev <= '0; idx <= '0; nxt <= '0; fresh <= '0; baddr <= '0; line <= '0;
                end else begin
                    case (ls)
                        L_IDLE: if (pop) begin
                            r     <= q_r[qh];
                            baddr <= r_buckets + {30'd0, q_b[qh], 2'b00};
                            prev  <= '0;
                            ls    <= L_HEAD;
                        end
                        L_HEAD: if (l_gnt[g]) begin
                            idx <= head;
                            nxt <= '0;
                            if (head != 0)     ls <= L_READ;
                            else               ls <= r.forget ? L_IDLE : L_ALLOC;
                        end
                        L_READ: if (l_gnt[g]) begin
                            line <= l_rline[g];
                            ls   <= L_CMP;
                        end
                        L_CMP:
                            if (eq) begin
                                nxt <= enext;
                                ls  <= r.forget ? L_LINK : L_VECT;
                            end else if (lt) begin
                                prev <= idx;
                                idx  <= enext;
                                nxt  <= '0;
                                if (enext == 0) ls <= r.forget ? L_IDLE : L_ALLOC;
                                else if (na[63:6] != ia[63:6]) ls <= L_READ;   // else it is in the same line
                            end else begin
                                nxt <= idx;                                    // goes before entry idx
                                ls  <= r.forget ? L_IDLE : L_ALLOC;
                            end
                        L_ALLOC: begin
                            fresh <= al_idx[g];
                            ls    <= al_ok[g] ? L_ENTRY : L_IDLE;
                        end
                        L_ENTRY: if (l_gnt[g]) begin nxt <= fresh; ls <= L_LINK; end
                        L_LINK, L_VECT: if (l_gnt[g]) ls <= L_IDLE;
                        default: ls <= L_IDLE;
                    endcase
                end
            end
        end
    endgenerate
endmodule : graph_builder
