// BriansAGIOptimizer accelerator registers (64-bit, at REGS + offset), and
// the two engines behind them.
//   0x000  INFO (read): [7:0] build lanes, [63:32] search seen-map entries
//   0x010  IRQ_EN: bit 0 build done, bit 1 search done
//   0x018  IRQ_PEND: write 1 to clear
//   0x020  HART_IRQ: harts that receive the interrupt (MEIP)
//   The graph (used by both engines)
//   0x100  BUCKETS   0x108 PRIME (0 is taken as 1)   0x110 ENTRIES
//   0x118  CAPACITY: highest entry index that may be used
//   0x120  USED: entries used so far (write while no build runs)
//   Graph builder (graph_builder.sv)
//   0x200  RECORDS   0x208 COUNT
//   0x210  CMD: write 1 build, 2 clear; read bit 0 busy, bit 1 done
//   0x218  NEW   0x220 UPDATED   0x228 REMOVED   0x230 DROPPED (read)
//   Graph engine (graph_engine.sv)
//   0x300  START   0x308 GOAL   0x310 PATH
//   0x318  CMD: write 1 search; read bit 0 busy, 1 done, 2 found, 3 overflow
//   0x320  LEN (states in the path)   0x328 VISITED (states seen)
// A command given while its own engine is busy is ignored. The engines take
// turns: a search given during a build waits for the build to end and sees
// all of it, and a build given during a search waits for the search. The
// graph's addresses are taken when an engine starts.
module agi_ctrl #(
    parameter int unsigned NUM_HARTS = 4,
    parameter int unsigned LANES     = 4,
    parameter int unsigned VCAP      = 4096,
    parameter logic [63:0] REGS      = 64'h2000_0000,
    localparam int unsigned NL       = LANES + 1  // build lanes, then the port records and searches share
)(
    input  logic                  clk,
    input  logic                  rst_n,
    input  logic                  gm_req,
    input  logic                  gm_we,
    input  logic [63:0]           gm_addr,
    input  logic [63:0]           gm_wdata,
    input  logic [7:0]            gm_wmask,
    output logic                  gm_ack,
    output logic [63:0]           gm_rdata,
    // fabric ports
    output logic [NL-1:0]         l_req,
    output logic [NL-1:0]         l_we,
    output logic [NL-1:0]         l_line,
    output logic [NL-1:0][63:0]   l_addr,
    output logic [NL-1:0][63:0]   l_wdata,
    output logic [NL-1:0][7:0]    l_wmask,
    output logic [NL-1:0][511:0]  l_wline,
    output logic [NL-1:0][63:0]   l_lmask,
    input  logic [NL-1:0]         l_gnt,
    input  logic [NL-1:0][63:0]   l_rdata,
    input  logic [NL-1:0][511:0]  l_rline,
    output logic [NUM_HARTS-1:0]  irq_meip
);
    wire [63:0] off = gm_addr - REGS;
    wire        wr  = gm_req && gm_we;
    assign gm_ack = gm_req;

    logic [1:0]           irq_en, irq_pend;
    logic [NUM_HARTS-1:0] hart_irq;
    // the graph
    logic [63:0] buckets, entries;
    logic [31:0] prime, capacity, used;
    // builder
    logic [63:0] b_records;
    logic [31:0] b_count, b_new, b_upd, b_rem, b_drop;
    logic        b_pend, b_clear, b_busy, b_done, b_dsticky;
    // search
    logic [63:0] g_path;
    logic [31:0] g_start_s, g_goal, g_len, g_vis;
    logic        g_pend, g_busy, g_done, g_found, g_ovf, g_dsticky;

    // one engine at a time; a waiting build goes first
    wire idle    = !b_busy && !g_busy;
    wire b_start = b_pend && idle;
    wire g_start = g_pend && idle && !b_pend;

    logic         f_req, f_we, s_req, s_we, s_line;
    logic [63:0]  f_addr, f_lmask, s_addr;
    graph_builder #(.LANES(LANES)) u_build (
        .clk(clk), .rst_n(rst_n),
        .start_build(b_start && !b_clear), .start_clear(b_start && b_clear),
        .records(b_records), .count(b_count),
        .buckets(buckets), .prime(prime), .entries(entries), .capacity(capacity),
        .used_we(wr && off == 64'h120), .used_wdata(gm_wdata[31:0]), .used(used),
        .busy(b_busy), .done_pulse(b_done),
        .n_new(b_new), .n_updated(b_upd), .n_removed(b_rem), .n_dropped(b_drop),
        .f_req(f_req), .f_we(f_we), .f_addr(f_addr), .f_lmask(f_lmask),
        .f_gnt(l_gnt[LANES] && b_busy), .f_rline(l_rline[LANES]),
        .l_req(l_req[LANES-1:0]), .l_we(l_we[LANES-1:0]), .l_addr(l_addr[LANES-1:0]),
        .l_wline(l_wline[LANES-1:0]), .l_lmask(l_lmask[LANES-1:0]), .l_gnt(l_gnt[LANES-1:0]),
        .l_rline(l_rline[LANES-1:0])
    );
    assign l_line[LANES-1:0]  = '1;
    assign l_wdata[LANES-1:0] = '0;
    assign l_wmask[LANES-1:0] = '0;

    graph_engine #(.VCAP(VCAP)) u_search (
        .clk(clk), .rst_n(rst_n),
        .start(g_start), .buckets(buckets), .prime(prime), .entries(entries),
        .start_state(g_start_s), .goal(g_goal), .path(g_path),
        .busy(g_busy), .done_pulse(g_done), .found(g_found), .overflow(g_ovf), .len(g_len), .visited(g_vis),
        .m_req(s_req), .m_we(s_we), .m_line(s_line), .m_addr(s_addr),
        .m_wdata(l_wdata[LANES]), .m_wmask(l_wmask[LANES]), .m_gnt(l_gnt[LANES] && g_busy),
        .m_rdata(l_rdata[LANES]), .m_rline(l_rline[LANES])
    );
    assign l_req[LANES]   = b_busy ? f_req  : s_req;
    assign l_we[LANES]    = b_busy ? f_we   : s_we;
    assign l_line[LANES]  = b_busy ? 1'b1   : s_line;
    assign l_addr[LANES]  = b_busy ? f_addr : s_addr;
    assign l_wline[LANES] = '0;
    assign l_lmask[LANES] = f_lmask;

    always_comb begin
        case (off)
            64'h000: gm_rdata = {32'(VCAP), 24'd0, 8'(LANES)};
            64'h010: gm_rdata = 64'(irq_en);
            64'h018: gm_rdata = 64'(irq_pend);
            64'h020: gm_rdata = 64'(hart_irq);
            64'h100: gm_rdata = buckets;
            64'h108: gm_rdata = 64'(prime);
            64'h110: gm_rdata = entries;
            64'h118: gm_rdata = 64'(capacity);
            64'h120: gm_rdata = 64'(used);
            64'h200: gm_rdata = b_records;
            64'h208: gm_rdata = 64'(b_count);
            64'h210: gm_rdata = {62'd0, b_dsticky, b_busy || b_pend};
            64'h218: gm_rdata = 64'(b_new);
            64'h220: gm_rdata = 64'(b_upd);
            64'h228: gm_rdata = 64'(b_rem);
            64'h230: gm_rdata = 64'(b_drop);
            64'h300: gm_rdata = 64'(g_start_s);
            64'h308: gm_rdata = 64'(g_goal);
            64'h310: gm_rdata = g_path;
            64'h318: gm_rdata = {60'd0, g_ovf, g_found, g_dsticky, g_busy || g_pend};
            64'h320: gm_rdata = 64'(g_len);
            64'h328: gm_rdata = 64'(g_vis);
            default: gm_rdata = '0;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            irq_en <= '0; irq_pend <= '0; hart_irq <= '0;
            buckets <= '0; entries <= '0; prime <= 32'd1; capacity <= '0;
            b_records <= '0; b_count <= '0; b_pend <= 1'b0; b_clear <= 1'b0; b_dsticky <= 1'b0;
            g_path <= '0; g_start_s <= '0; g_goal <= '0; g_pend <= 1'b0; g_dsticky <= 1'b0;
        end else begin
            if (b_start) b_pend <= 1'b0;
            if (g_start) g_pend <= 1'b0;
            if (wr) begin
                case (off)
                    64'h010: irq_en <= gm_wdata[1:0];
                    64'h018: irq_pend <= irq_pend & ~gm_wdata[1:0];
                    64'h020: hart_irq <= gm_wdata[NUM_HARTS-1:0];
                    64'h100: buckets <= gm_wdata;
                    64'h108: prime <= gm_wdata[31:0] == 0 ? 32'd1 : gm_wdata[31:0];
                    64'h110: entries <= gm_wdata;
                    64'h118: capacity <= gm_wdata[31:0];
                    64'h200: b_records <= gm_wdata;
                    64'h208: b_count <= gm_wdata[31:0];
                    64'h210: if (!b_busy && !b_pend && gm_wdata[1:0] != 0) begin
                        b_pend <= 1'b1; b_clear <= gm_wdata[1]; b_dsticky <= 1'b0;
                    end
                    64'h300: g_start_s <= gm_wdata[31:0];
                    64'h308: g_goal <= gm_wdata[31:0];
                    64'h310: g_path <= gm_wdata;
                    64'h318: if (!g_busy && !g_pend && gm_wdata[0]) begin g_pend <= 1'b1; g_dsticky <= 1'b0; end
                    default: ;
                endcase
            end
            // after the writes, so that an engine finishing in the same cycle is never lost
            if (b_done) begin b_dsticky <= 1'b1; irq_pend[0] <= 1'b1; end
            if (g_done) begin g_dsticky <= 1'b1; irq_pend[1] <= 1'b1; end
        end
    end

    assign irq_meip = |(irq_pend & irq_en) ? hart_irq : '0;
    wire unused_ok = &{1'b0, gm_wmask, l_rdata[LANES-1:0]};
endmodule : agi_ctrl
