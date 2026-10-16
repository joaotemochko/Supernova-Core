`timescale 1ns/1ps
`default_nettype none

import supernova_pkg::*;

/**
 * @module supernova_core
 * @brief Supernova Core — RV64GC out-of-order 4-wide, capaz de rodar Linux.
 *
 * Pipeline:
 *   F   : PC + BTB/RAS + ITLB + I-Cache (16B/ciclo) -> FQ (32 halfwords)
 *   D   : extrai, expande (RVC) e decodifica até 4 instruções; corrige
 *         predições simples (JAL, BTFN) -> registrador de decode (dq)
 *   RN  : renomeia (RAT/free list/checkpoints), aloca ROB/SQ e despacha para
 *         as filas de emissão INT (3 portas), MEM (1) e FP (1)
 *   IS  : seleção da uop pronta mais antiga por porta; wakeup das ALUs na
 *         própria seleção (dependentes emitidos no ciclo seguinte)
 *   RR  : leitura do PRF unificado (192 x 64) com bypass do barramento de WB
 *   EX  : ALU0/ALU1 (+ desvios), ALU2 (+ MUL 2 ciclos, DIV iterativo),
 *         FPU (multiciclo), LSU (AGU + DTLB + D$ + SQ)
 *   WB  : escrita no PRF, wakeup, conclusão no ROB
 *   CM  : commit em ordem de até 4 instruções; exceções/interrupções precisas;
 *         CSRs, xRET, FENCE, FENCE.I, SFENCE.VMA e WFI na cabeça do ROB
 *
 * Erros de predição são recuperados na execução (checkpoints de rename).
 * CSR/SYSTEM/FENCE/AMO são serializados no despacho (ROB vazio).
 */
module supernova_core #(
    parameter int          HART_ID      = 0,
    parameter logic [PMA_N-1:0][55:0] PMA_BASE = PMA_DEF_BASE,
    parameter logic [PMA_N-1:0][55:0] PMA_SIZE = PMA_DEF_SIZE,
    parameter logic [PMA_N-1:0][2:0]  PMA_ATTR = PMA_DEF_ATTR,
    parameter int          XLEN         = 64,
    parameter int          FLEN         = 64,
    parameter int          PADDR_WIDTH  = 56,
    parameter int          VADDR_WIDTH  = 39,
    parameter int          L1_LINE_SIZE = 64
)(
    input  wire                       clk,
    input  wire                       rst_n,
    input  wire [63:0]                reset_vector,

    output logic                      imem_req,
    output logic [PADDR_WIDTH-1:0]    imem_addr,
    input  wire                       imem_ack,
    input  wire [L1_LINE_SIZE*8-1:0]  imem_data,
    input  wire                       imem_error,

    output logic                      dmem_req,
    output logic                      dmem_we,
    output logic [PADDR_WIDTH-1:0]    dmem_addr,
    output logic [L1_LINE_SIZE*8-1:0] dmem_wdata,
    output logic [L1_LINE_SIZE-1:0]   dmem_wstrb,
    output logic                      dmem_uncached,
    input  wire                       dmem_ack,
    input  wire [L1_LINE_SIZE*8-1:0]  dmem_rdata,
    input  wire                       dmem_error,
    output logic                      dmem_is_amo,
    output logic [4:0]                dmem_amo_op,
    output logic                      dmem_upgrade,

    output logic                      ptw_mem_req,
    output logic [PADDR_WIDTH-1:0]    ptw_mem_addr,
    output logic                      ptw_mem_we,
    output logic [XLEN-1:0]           ptw_mem_wdata,
    input  wire                       ptw_mem_ack,
    input  wire [XLEN-1:0]            ptw_mem_data,
    input  wire                       ptw_mem_error,

    input  snoop_req_t                snoop_req_in,
    output snoop_resp_t               snoop_resp_out,

    input  wire                       timer_irq,
    input  wire                       external_irq,
    input  wire                       software_irq,
    input  wire                       s_external_irq,
    input  wire [63:0]                mtime,
    input  wire                       debug_req,
    output logic                      debug_halted,

    // ---------------- trace de commit (verificação / co-simulação) ----------------
    output logic [COMMIT_W-1:0]        trace_valid,
    output logic [COMMIT_W-1:0][63:0]  trace_pc,
    output logic [COMMIT_W-1:0][31:0]  trace_instr,
    output logic [COMMIT_W-1:0]        trace_rd_en,
    output logic [COMMIT_W-1:0]        trace_rd_fp,
    output logic [COMMIT_W-1:0][4:0]   trace_rd,
    output logic [COMMIT_W-1:0][63:0]  trace_rd_val,
    output logic [COMMIT_W-1:0]        trace_mmio,
    output logic                      trace_trap,
    output logic                      trace_trap_intr,
    output logic [4:0]                trace_trap_cause,
    output logic [63:0]               trace_trap_epc,
    output logic [63:0]               trace_trap_tval,
    output logic [1:0]                trace_priv
);

    assign dmem_upgrade   = 1'b0;
    assign snoop_resp_out = '0;
    assign debug_halted   = 1'b0;
    assign ptw_mem_we     = 1'b0;
    assign ptw_mem_wdata  = '0;

    // portas de writeback / wakeup
    localparam int P_ALU0 = 0, P_ALU1 = 1, P_ALU2 = 2, P_MUL = 3, P_DIV = 4, P_LSU = 5, P_FPU = 6, P_CSR = 7;
    localparam int NWB = 8;

    function automatic logic [15:0] fu_bit(input fu_t f);
        return 16'd1 << f;
    endfunction

    function automatic logic is_cf(input uop_t u);
        return (u.fu == FU_BRANCH) || (u.fu == FU_JAL) || (u.fu == FU_JALR);
    endfunction

    function automatic logic is_link(input logic [4:0] r);
        return (r == 5'd1) || (r == 5'd5);
    endfunction

    // despacho serializado: espera ROB vazio e bloqueia os seguintes até o commit
    function automatic logic ser_disp(input uop_t u);
        return u.serial || (u.fu == FU_CSR) || (u.fu == FU_SYS) || (u.fu == FU_AMO);
    endfunction

    // =====================================================================
    // Estado CSR
    // =====================================================================
    logic [1:0]  priv;
    logic [63:0] satp;
    logic        mprv, sum, mxr, tvm, tw, tsr;
    logic [1:0]  mpp, fs;
    logic [2:0]  frm;
    logic [15:0][7:0]  pmpcfg;
    trig_t [NTRIG-1:0] trig;
    logic        st_mie, st_sie, deleg_bp;
    logic        any_ex_trig;
    logic        trig_hit_we;
    logic [NTRIG-1:0][1:0] trig_hit_val;
    logic [15:0][53:0] pmpaddr;
    logic [15:0][57:0] pmp_lo, pmp_hi;
    logic              pmp_any_locked;
    logic        irq_pending, wfi_wake, csr_tlb_flush;
    logic [4:0]  irq_cause;

    // =====================================================================
    // Controle global
    // =====================================================================
    logic        flush_all;          // flush total vindo do commit
    logic [63:0] flush_pc;
    logic        br_kill;            // erro de predição resolvido na execução
    rob_idx_t    br_rob;
    logic [CKW-1:0] br_ck;
    logic [63:0] br_pc;
    logic        d_redirect;
    logic [63:0] d_redirect_pc;
    logic        tlb_flush_all;
    logic        sf_va, sf_asid;
    logic [26:0] sf_vpn;
    logic [15:0] sf_asid_val;
    logic        icache_inval;
    logic        st_quiet;
    logic        sfence_commit;

    // ROB: ponteiros com bit de volta
    logic [ROB_W:0] rob_head_p, rob_tail_p;
    rob_idx_t       rob_head;
    logic [ROB_W:0] rob_count;
    assign rob_head  = rob_head_p[ROB_W-1:0];
    assign rob_count = rob_tail_p - rob_head_p;

    // uop descartada por erro de predição ou flush total
    function automatic logic killed(input rob_idx_t r);
        return flush_all || (br_kill && (rob_age(r, rob_head) > rob_age(br_rob, rob_head)));
    endfunction

    // =====================================================================
    // PTW
    // =====================================================================
    logic        ptw_busy, ptw_resp_valid, ptw_resp_for_d, ptw_resp_page_fault;
    logic        ptw_resp_access_fault, ptw_resp_insert;
    logic [26:0] ptw_resp_vpn;
    logic [15:0] ptw_resp_asid;
    logic [43:0] ptw_resp_ppn;
    logic [1:0]  ptw_resp_level;
    logic [7:0]  ptw_resp_flags;
    logic        ptw_req_i, ptw_req_d;
    logic [26:0] ptw_vpn_i, ptw_vpn_d;

    supernova_ptw #(.PMA_BASE(PMA_BASE), .PMA_SIZE(PMA_SIZE), .PMA_ATTR(PMA_ATTR)) u_ptw (
        .clk, .rst_n,
        .satp, .sb_empty(st_quiet), .flush(tlb_flush_all), .pmpcfg, .pmp_lo, .pmp_hi, .pmp_any_locked,
        .req_i(ptw_req_i), .vpn_i(ptw_vpn_i),
        .req_d(ptw_req_d), .vpn_d(ptw_vpn_d),
        .busy(ptw_busy),
        .resp_valid(ptw_resp_valid), .resp_for_d(ptw_resp_for_d), .resp_vpn(ptw_resp_vpn), .resp_asid(ptw_resp_asid),
        .resp_page_fault(ptw_resp_page_fault), .resp_access_fault(ptw_resp_access_fault),
        .resp_insert(ptw_resp_insert), .resp_ppn(ptw_resp_ppn),
        .resp_level(ptw_resp_level), .resp_flags(ptw_resp_flags),
        .mem_req(ptw_mem_req), .mem_addr(ptw_mem_addr),
        .mem_ack(ptw_mem_ack), .mem_data(ptw_mem_data), .mem_error(ptw_mem_error)
    );

    // =====================================================================
    // FETCH
    // =====================================================================
    logic [7:0]        fq_v;
    logic [7:0][15:0]  fq_hw;
    logic [7:0][63:0]  fq_pc;
    logic [7:0][1:0]   fq_exc;
    logic [7:0]        fq_pt;
    logic [7:0][63:0]  fq_ptgt;
    logic [3:0]        fq_pop;

    logic        f_redirect;
    logic [63:0] f_redirect_pc;
    logic        bp_upd_valid, bp_upd_rvc, bp_upd_taken;
    logic [63:0] bp_upd_pc, bp_upd_target;
    logic [2:0]  bp_upd_type;
    logic        ras_arch_push, ras_arch_pop;
    logic [63:0] ras_arch_push_addr;
    logic        btb_inval, dec_ras_push;
    logic [63:0] btb_inval_pc, dec_ras_push_addr;

    always_comb begin
        f_redirect    = flush_all || br_kill || d_redirect;
        f_redirect_pc = flush_all ? flush_pc : br_kill ? br_pc : d_redirect_pc;
    end

    supernova_fetch #(.PMA_BASE(PMA_BASE), .PMA_SIZE(PMA_SIZE), .PMA_ATTR(PMA_ATTR)) u_fetch (
        .clk, .rst_n, .reset_vector,
        .redirect(f_redirect), .redirect_pc(f_redirect_pc),
        .ras_recover(flush_all || br_kill),
        .bp_upd_valid, .bp_upd_pc, .bp_upd_rvc, .bp_upd_taken, .bp_upd_target, .bp_upd_type,
        .ras_arch_push, .ras_arch_push_addr, .ras_arch_pop,
        .btb_inval, .btb_inval_pc, .dec_ras_push, .dec_ras_push_addr,
        .fq_v, .fq_hw, .fq_pc, .fq_exc, .fq_pt, .fq_ptgt, .fq_pop,
        .satp, .priv, .sf_valid(sfence_commit), .sf_va(sf_va), .sf_vpn(sf_vpn), .sf_asid(sf_asid), .sf_asid_val(sf_asid_val), .icache_inval, .pmpcfg, .pmp_lo, .pmp_hi, .pmp_any_locked,
        .ptw_req(ptw_req_i), .ptw_vpn(ptw_vpn_i), .ptw_gnt(!ptw_busy && !ptw_req_d),
        .ptw_resp_valid, .ptw_resp_for_d, .ptw_resp_vpn, .ptw_resp_asid, .ptw_resp_page_fault,
        .ptw_resp_access_fault, .ptw_resp_insert, .ptw_resp_ppn, .ptw_resp_level, .ptw_resp_flags,
        .imem_req, .imem_addr, .imem_ack, .imem_data, .imem_error
    );

    // =====================================================================
    // DECODE: extração de até 4 instruções da FQ
    // =====================================================================
    logic [8:0]       qv;
    logic [8:0][15:0] qhw;
    logic [8:0][63:0] qpc, qptgt;
    logic [8:0][1:0]  qexc;
    logic [8:0]       qpt;
    always_comb begin
        qv = {1'b0, fq_v}; qhw = {16'b0, fq_hw}; qpc = {64'b0, fq_pc};
        qptgt = {64'b0, fq_ptgt}; qexc = {2'b0, fq_exc}; qpt = {1'b0, fq_pt};
    end

    logic [DEC_W-1:0]        x_avail, x_is32, x_fexc, x_fexc2, x_alias, x_pt;
    logic [DEC_W-1:0][31:0]  x_raw;
    logic [DEC_W-1:0][1:0]   x_len, x_fcode;
    logic [DEC_W-1:0][3:0]   x_pos;
    logic [DEC_W-1:0][63:0]  x_ptgt, x_ftval, x_pc;

    always_comb begin
        logic [3:0] pos;
        logic       prev_ok;
        pos = '0;
        prev_ok = 1'b1;
        for (int k = 0; k < DEC_W; k++) begin
            x_pos[k]   = pos;
            x_pc[k]    = qpc[pos];
            x_is32[k]  = (qhw[pos][1:0] == 2'b11);
            x_fexc[k]  = qv[pos] && (qexc[pos] != 2'd0);
            x_fexc2[k] = !x_fexc[k] && x_is32[k] && qv[pos+1] && (qexc[pos+1] != 2'd0);
            x_avail[k] = prev_ok && qv[pos] && (x_fexc[k] || !x_is32[k] || qv[pos+1]);
            x_raw[k]   = x_is32[k] ? {qhw[pos+1], qhw[pos]} : {16'b0, qhw[pos]};
            x_len[k]   = (x_is32[k] && !x_fexc[k]) ? 2'd2 : 2'd1;
            x_pt[k]    = (x_is32[k] && !x_fexc[k]) ? qpt[pos+1] : qpt[pos];
            x_ptgt[k]  = (x_is32[k] && !x_fexc[k]) ? qptgt[pos+1] : qptgt[pos];
            x_alias[k] = !x_fexc[k] && !x_fexc2[k] && x_is32[k] && qpt[pos];
            x_fcode[k] = x_fexc[k] ? qexc[pos] : qexc[pos+1];
            x_ftval[k] = x_fexc[k] ? qpc[pos] : qpc[pos+1];
            prev_ok    = x_avail[k] && !x_fexc[k];
            pos        = pos + 4'(x_len[k]);
        end
    end

    logic [DEC_W-1:0][31:0] x_exp;
    logic [DEC_W-1:0]       x_cill;
    uop_t [DEC_W-1:0]       x_dec;
    for (genvar g = 0; g < DEC_W; g++) begin : g_dec
        supernova_rvc_expander u_rvc (.cinstr(x_raw[g][15:0]), .instr(x_exp[g]), .illegal(x_cill[g]));
        supernova_decoder u_decd (
            .instr(x_is32[g] ? x_raw[g] : x_exp[g]), .raw(x_raw[g]), .is_rvc(!x_is32[g]),
            .rvc_illegal(x_cill[g]), .pc(x_pc[g]), .priv, .fs, .tvm, .tw, .tsr, .frm, .uop(x_dec[g])
        );
    end

    // aplica exceções de fetch e informação de predição
    function automatic uop_t fix_uop(input uop_t u, input logic fexc, input logic fexc2,
                                     input logic [1:0] fcode, input logic [63:0] ftval,
                                     input logic pt, input logic [63:0] ptgt);
        uop_t r;
        r = u;
        r.pred_taken  = pt;
        r.pred_target = ptgt;
        if (fexc || fexc2) begin
            r.fu        = FU_NONE;
            r.exc       = 1'b1;
            r.exc_cause = (fcode == 2'd1) ? EXC_INSTR_PAGE_FAULT : EXC_INSTR_ACCESS_FAULT;
            r.exc_tval  = ftval;
            r.rd_en = 1'b0; r.rs1_en = 1'b0; r.rs2_en = 1'b0; r.rs3_en = 1'b0;
            r.serial = 1'b0;
            r.pred_taken = 1'b0;
        end
        return r;
    endfunction

    // correções de predição no decode
    task automatic dec_fix(input uop_t ui, input logic [1:0] len, output uop_t uo,
                           output logic redir, output logic [63:0] rpc,
                           output logic binv, output logic rpush);
        logic [63:0] seq, tgt;
        uo    = ui;
        redir = 1'b0;
        rpc   = '0;
        binv  = 1'b0;
        rpush = 1'b0;
        seq   = ui.pc + ((len == 2'd2) ? 64'd4 : 64'd2);
        tgt   = ui.pc + ui.imm;
        if (!ui.exc) begin
            if (ui.pred_taken && !is_cf(ui)) begin
                redir = 1'b1; rpc = seq; binv = 1'b1;
                uo.pred_taken = 1'b0;
            end else if (ui.fu == FU_JAL) begin
                if (!ui.pred_taken || ui.pred_target != tgt) begin
                    redir = 1'b1; rpc = tgt;
                    uo.pred_taken  = 1'b1;
                    uo.pred_target = tgt;
                    rpush = is_link(ui.rd) && !ui.pred_taken;
                end
            end else if (ui.fu == FU_BRANCH) begin
                if (ui.pred_taken && ui.pred_target != tgt) begin
                    redir = 1'b1; rpc = tgt;
                    uo.pred_target = tgt;
                end else if (!ui.pred_taken && ui.imm[63]) begin
                    redir = 1'b1; rpc = tgt;           // BTFN: backward taken
                    uo.pred_taken  = 1'b1;
                    uo.pred_target = tgt;
                end
            end
        end
    endtask

    // triggers de execução: por parcela de 16 bits (endereço antes do fetch,
    // dado depois), na mesma ordem do Spike
    always_comb begin
        any_ex_trig = 1'b0;
        for (int i = 0; i < NTRIG; i++) if (trig[i].valid && trig[i].ex) any_ex_trig = 1'b1;
    end

    function automatic uop_t exec_trig(input uop_t u, input logic is32, input logic [15:0] h0,
                                       input logic [15:0] h1, input logic [63:0] pc,
                                       input logic f0, input logic f1);
        uop_t      r;
        trig_res_t a;
        logic      bp;
        logic [63:0] bpa;
        logic [NTRIG-1:0][1:0] hits;
        r = u; bp = 1'b0; bpa = pc; hits = '0;
        a = trig_check(trig, 2'd0, pc, 4'd2, 1'b0, 64'd0, priv, st_mie, st_sie, deleg_bp);
        hits = hits | a.hit;
        if (a.fire) bp = 1'b1;
        else if (!f0) begin
            a = trig_check(trig, 2'd0, pc, 4'd2, 1'b1, {48'b0, h0}, priv, st_mie, st_sie, deleg_bp);
            hits = hits | a.hit;
            if (a.fire) bp = 1'b1;
            else if (is32) begin
                a = trig_check(trig, 2'd0, pc + 64'd2, 4'd2, 1'b0, 64'd0, priv, st_mie, st_sie, deleg_bp);
                hits = hits | a.hit;
                if (a.fire) begin bp = 1'b1; bpa = pc + 64'd2; end
                else if (!f1) begin
                    a = trig_check(trig, 2'd0, pc + 64'd2, 4'd2, 1'b1, {48'b0, h1}, priv, st_mie, st_sie, deleg_bp);
                    hits = hits | a.hit;
                    if (a.fire) begin bp = 1'b1; bpa = pc + 64'd2; end
                end
            end
        end
        r.trig_hit = hits;
        if (bp) begin
            r.fu = FU_NONE; r.exc = 1'b1; r.exc_cause = EXC_BREAKPOINT; r.exc_tval = bpa;
            r.rd_en = 1'b0; r.rs1_en = 1'b0; r.rs2_en = 1'b0; r.rs3_en = 1'b0;
            r.serial = 1'b0; r.pred_taken = 1'b0;
        end
        return r;
    endfunction

    uop_t [DEC_W-1:0]       x_u;
    logic [DEC_W-1:0]       x_redir, x_binv, x_rpush;
    logic [DEC_W-1:0][63:0] x_rpc;
    always_comb begin
        for (int k = 0; k < DEC_W; k++) begin
            uop_t t;
            t = fix_uop(x_dec[k], x_fexc[k], x_fexc2[k], x_fcode[k], x_ftval[k], x_pt[k], x_ptgt[k]);
            t.trig_hit = '0;
            if (any_ex_trig)
                t = exec_trig(t, x_is32[k] && !x_fexc[k], qhw[x_pos[k]], qhw[x_pos[k]+1], x_pc[k],
                              x_fexc[k], x_fexc2[k]);
            dec_fix(t, x_len[k], x_u[k], x_redir[k], x_rpc[k], x_binv[k], x_rpush[k]);
        end
    end

    // formação do grupo: para antes de aliasing de BTB e de uops serializadas;
    // termina após redirecionamento, exceção ou uop serializada
    logic [DEC_W-1:0] x_take;
    always_comb begin
        logic go;
        go = 1'b1;
        for (int k = 0; k < DEC_W; k++) begin
            x_take[k] = 1'b0;
            if (go && x_avail[k] && !x_alias[k] && !(k > 0 && ser_disp(x_u[k]))) begin
                x_take[k] = 1'b1;
                if (x_redir[k] || x_u[k].exc || ser_disp(x_u[k])) go = 1'b0;
            end else begin
                go = 1'b0;
            end
        end
    end

    // registrador de decode
    logic [DEC_W-1:0] dq_v;
    uop_t [DEC_W-1:0] dq_u;
    logic             rn_fire;
    logic             d_adv;
    assign d_adv = (dq_v == '0) || rn_fire;

    always_comb begin
        int last;
        d_redirect        = 1'b0;
        d_redirect_pc     = '0;
        btb_inval         = 1'b0;
        btb_inval_pc      = '0;
        dec_ras_push      = 1'b0;
        dec_ras_push_addr = '0;
        fq_pop            = '0;
        last              = -1;
        if (d_adv && !flush_all && !br_kill) begin
            if (x_avail[0] && x_alias[0]) begin
                // fragmento de BTB corrompeu uma instrução de 32 bits: rebusca
                d_redirect    = 1'b1;
                d_redirect_pc = x_pc[0];
                btb_inval     = 1'b1;
                btb_inval_pc  = x_pc[0];
            end else begin
                for (int k = 0; k < DEC_W; k++)
                    if (x_take[k]) begin
                        fq_pop = fq_pop + 4'(x_len[k]);
                        last   = k;
                    end
                if (last >= 0 && x_redir[last]) begin
                    d_redirect        = 1'b1;
                    d_redirect_pc     = x_rpc[last];
                    btb_inval         = x_binv[last];
                    btb_inval_pc      = x_pc[last] + ((x_len[last] == 2'd2) ? 64'd2 : 64'd0);
                    dec_ras_push      = x_rpush[last];
                    dec_ras_push_addr = x_pc[last] + ((x_len[last] == 2'd2) ? 64'd4 : 64'd2);
                end
            end
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dq_v <= '0;
        end else if (flush_all || br_kill) begin
            dq_v <= '0;
        end else if (d_adv) begin
            dq_v <= (x_avail[0] && x_alias[0]) ? '0 : x_take;
            dq_u <= x_u;
        end
    end

    // =====================================================================
    // RENAME / DISPATCH
    // =====================================================================
    logic [DEC_W-1:0]       rn_rd_en, rn_ck, rn_int, rn_mem, rn_fp, rn_st, rn_none;
    logic [DEC_W-1:0][5:0]  rn_rd, rn_rs1, rn_rs2, rn_rs3;
    preg_t [DEC_W-1:0]      rn_pd, rn_pold, rn_ps1, rn_ps2, rn_ps3;
    logic  [DEC_W-1:0]      rn_r1, rn_r2, rn_r3;
    logic  [DEC_W-1:0][CKW-1:0] rn_ckidx;
    logic  [PW:0]           pr_free;
    logic  [CKW:0]          ck_free;
    logic  [$clog2(IQI_N):0] iqi_free;
    logic  [$clog2(IQM_N):0] iqm_free;
    logic  [$clog2(IQF_N):0] iqf_free;
    logic  [SQW:0]          sq_free, sq_tail, sq_head, sq_unk_dist;
    logic                   ser_pend;   // uop serializada no ROB
    logic  [DEC_W-1:0][SQW:0] rn_sq;

    // portas de wakeup
    logic  [NWK-1:0]        wk_v;
    preg_t [NWK-1:0]        wk_p;

    always_comb begin
        for (int k = 0; k < DEC_W; k++) begin
            uop_t u;
            u = dq_u[k];
            rn_rd_en[k] = dq_v[k] && u.rd_en;
            rn_rd[k]    = {u.rd_fp, u.rd};
            rn_rs1[k]   = u.rs1_en ? {u.rs1_fp, u.rs1} : 6'd0;
            rn_rs2[k]   = u.rs2_en ? {u.rs2_fp, u.rs2} : 6'd0;
            rn_rs3[k]   = u.rs3_en ? {1'b1, u.rs3}     : 6'd0;
            rn_ck[k]    = dq_v[k] && (u.fu == FU_BRANCH || u.fu == FU_JALR);
            rn_int[k]   = dq_v[k] && (u.fu == FU_ALU || u.fu == FU_BRANCH || u.fu == FU_JAL ||
                                      u.fu == FU_JALR || u.fu == FU_MUL || u.fu == FU_DIV);
            rn_mem[k]   = dq_v[k] && (u.fu == FU_LOAD || u.fu == FU_STORE || u.fu == FU_AMO);
            rn_fp[k]    = dq_v[k] && (u.fu == FU_FPU);
            rn_st[k]    = dq_v[k] && (u.fu == FU_STORE);
            rn_none[k]  = dq_v[k] && !rn_int[k] && !rn_mem[k] && !rn_fp[k];
        end
    end

    // recursos necessários pelo grupo
    logic rn_ok;
    always_comb begin
        int n_v, n_rd, n_ck, n_int, n_mem, n_fp, n_st;
        logic [SQW:0] s;
        n_v = 0; n_rd = 0; n_ck = 0; n_int = 0; n_mem = 0; n_fp = 0; n_st = 0;
        s = sq_tail;
        for (int k = 0; k < DEC_W; k++) begin
            rn_sq[k] = s;
            n_v   += int'(dq_v[k]);
            n_rd  += int'(rn_rd_en[k]);
            n_ck  += int'(rn_ck[k]);
            n_int += int'(rn_int[k]);
            n_mem += int'(rn_mem[k]);
            n_fp  += int'(rn_fp[k]);
            n_st  += int'(rn_st[k]);
            if (rn_st[k]) s = s + 1'b1;
        end
        rn_ok = (dq_v != '0) &&
                (int'(rob_count) + n_v <= ROB_N) &&
                (n_rd  <= int'(pr_free)) &&
                (n_ck  <= int'(ck_free)) &&
                (n_int <= int'(iqi_free)) &&
                (n_mem <= int'(iqm_free)) &&
                (n_fp  <= int'(iqf_free)) &&
                (n_st  <= int'(sq_free)) &&
                (ser_disp(dq_u[0]) ? (rob_count == '0) : !ser_pend);
        rn_fire = rn_ok && !flush_all && !br_kill;
    end

    supernova_rename u_rename (
        .clk, .rst_n,
        .in_v(dq_v), .in_rd_en(rn_rd_en), .in_rd(rn_rd), .in_rs1(rn_rs1), .in_rs2(rn_rs2), .in_rs3(rn_rs3),
        .in_ck(rn_ck), .fire(rn_fire),
        .out_pd(rn_pd), .out_pold(rn_pold), .out_ps1(rn_ps1), .out_ps2(rn_ps2), .out_ps3(rn_ps3),
        .out_r1(rn_r1), .out_r2(rn_r2), .out_r3(rn_r3), .out_ck(rn_ckidx),
        .free_cnt(pr_free), .ck_free_cnt(ck_free),
        .wk_v, .wk_p,
        .cm_rd_en(cm_rd_en), .cm_rd(cm_rd), .cm_pd(cm_pd), .cm_pold(cm_pold), .cm_ck_n(cm_ck_n),
        .br_recover(br_kill && !flush_all), .br_ck, .flush_all
    );

    // uops para as filas de emissão
    exu_t [DEC_W-1:0] rn_e;
    always_comb begin
        for (int k = 0; k < DEC_W; k++) begin
            uop_t u;
            exu_t e;
            u = dq_u[k];
            e = '0;
            e.pc = u.pc; e.is_rvc = u.is_rvc; e.fu = u.fu; e.imm = u.imm; e.alu_op = u.alu_op;
            e.op_a_pc = u.op_a_pc; e.op_a_zero = u.op_a_zero; e.op_b_imm = u.op_b_imm; e.word = u.word;
            e.funct3 = u.funct3; e.mem_fp = u.mem_fp; e.amo_op = u.amo_op; e.fop = u.fop;
            e.fp_dbl = u.fp_dbl; e.fp_src_dbl = u.fp_src_dbl; e.fp_int_sz = u.fp_int_sz; e.rm = u.rm;
            e.pred_taken = u.pred_taken; e.pred_target = u.pred_target;
            e.rd_en = u.rd_en; e.pd = rn_pd[k];
            e.ps1 = rn_ps1[k]; e.ps2 = rn_ps2[k]; e.ps3 = rn_ps3[k];
            e.ras_link = is_link(u.rd);
            e.ras_ret  = (u.fu == FU_JALR) && !is_link(u.rd) && is_link(u.rs1);
            e.rob = rob_idx_t'(rob_tail_p) + rob_idx_t'(k);
            e.has_ck = rn_ck[k]; e.ck = rn_ckidx[k];
            e.sq = rn_sq[k];
            rn_e[k] = e;
        end
    end

    // =====================================================================
    // ROB
    // =====================================================================
    typedef struct packed {
        logic [63:0]    pc;
        logic [31:0]    instr;
        logic           is_rvc;
        fu_t            fu;
        logic           rd_en, rd_fp;
        logic [4:0]     rd;
        preg_t          pd, pold;
        logic           has_ck, is_store;
        logic           ras_push, ras_pop;
        logic [NTRIG-1:0][1:0] trig_hit;
    } rob_s_t;

    rob_s_t     rob_s    [ROB_N];
    logic       rob_done [ROB_N];
    logic       rob_exc  [ROB_N];
    logic [4:0] rob_cause[ROB_N];
    logic       rob_side [ROB_N];
    logic       rob_mmio [ROB_N];
    logic       rob_bpa  [ROB_N];
    logic [4:0] rob_ff   [ROB_N];
    logic [NTRIG-1:0][1:0] rob_ltrig [ROB_N];

    // uop serializada em voo (uma por vez)
    uop_t  ser_u;
    preg_t ser_ps1, ser_ps2, ser_pd;

    // checkpoints: tail da SQ após o desvio
    logic [SQW:0] ck_sq [NCK];

    // exceção mais antiga registrada (tval)
    logic        xr_v;
    rob_idx_t    xr_rob;
    logic [63:0] xr_tval;

    // =====================================================================
    // FILAS DE EMISSÃO
    // =====================================================================
    logic [DEC_W-1:0] iqi_in, iqm_in, iqf_in;
    assign iqi_in = rn_fire ? rn_int : '0;
    assign iqm_in = rn_fire ? rn_mem : '0;
    assign iqf_in = rn_fire ? rn_fp  : '0;

    // INT: porta 0/1 = ALU + desvios; porta 2 = ALU + MUL + DIV
    logic        div_blk, fpu_blk, mem_sel_ok;
    logic [2:0][15:0] iqi_pfu;
    always_comb begin
        iqi_pfu[0] = fu_bit(FU_ALU) | fu_bit(FU_BRANCH) | fu_bit(FU_JAL) | fu_bit(FU_JALR);
        iqi_pfu[1] = iqi_pfu[0];
        iqi_pfu[2] = fu_bit(FU_ALU) | fu_bit(FU_MUL) | (div_blk ? 16'd0 : fu_bit(FU_DIV));
    end

    logic [2:0]          isi_v;
    exu_t [2:0]          isi_u;
    logic [2:0][$clog2(IQI_N)-1:0] isi_slot;

    supernova_iq #(.N(IQI_N), .NP(3), .IS_MEM(1'b0)) u_iqi (
        .clk, .rst_n,
        .in_v(iqi_in), .in_u(rn_e), .in_r1(rn_r1), .in_r2(rn_r2), .in_r3(rn_r3), .free_cnt(iqi_free),
        .wk_v, .wk_p,
        .port_fu(iqi_pfu), .out_v(isi_v), .out_u(isi_u), .out_slot(isi_slot),
        .rob_head, .br_kill, .br_rob, .flush_all,
        .m_done(1'b0), .m_replay(1'b0), .m_replay_sq(1'b0), .m_slot('0),
        .sq_head, .sq_unk_dist, .sq_pop(1'b0)
    );

    logic                ism_v;
    exu_t                ism_u;
    logic [$clog2(IQM_N)-1:0] ism_slot;
    logic                m_done_q, m_replay_q, m_replay_sq_q;
    logic [$clog2(IQM_N)-1:0] m_fb_slot;
    logic                sq_pop;

    supernova_iq #(.N(IQM_N), .NP(1), .IS_MEM(1'b1)) u_iqm (
        .clk, .rst_n,
        .in_v(iqm_in), .in_u(rn_e), .in_r1(rn_r1), .in_r2(rn_r2), .in_r3(rn_r3), .free_cnt(iqm_free),
        .wk_v, .wk_p,
        .port_fu(mem_sel_ok ? (fu_bit(FU_LOAD) | fu_bit(FU_STORE) | fu_bit(FU_AMO)) : 16'd0),
        .out_v(ism_v), .out_u(ism_u), .out_slot(ism_slot),
        .rob_head, .br_kill, .br_rob, .flush_all,
        .m_done(m_done_q), .m_replay(m_replay_q), .m_replay_sq(m_replay_sq_q), .m_slot(m_fb_slot),
        .sq_head, .sq_unk_dist, .sq_pop
    );

    logic                isf_v;
    exu_t                isf_u;

    supernova_iq #(.N(IQF_N), .NP(1), .IS_MEM(1'b0)) u_iqf (
        .clk, .rst_n,
        .in_v(iqf_in), .in_u(rn_e), .in_r1(rn_r1), .in_r2(rn_r2), .in_r3(rn_r3), .free_cnt(iqf_free),
        .wk_v, .wk_p,
        .port_fu(fpu_blk ? 16'd0 : fu_bit(FU_FPU)), .out_v(isf_v), .out_u(isf_u), .out_slot(),
        .rob_head, .br_kill, .br_rob, .flush_all,
        .m_done(1'b0), .m_replay(1'b0), .m_replay_sq(1'b0), .m_slot('0),
        .sq_head, .sq_unk_dist, .sq_pop(1'b0)
    );

    // =====================================================================
    // PRF + barramento de writeback
    // =====================================================================
    logic [63:0] prf [NPREG];
    logic  [NWB-1:0]        wb_v;
    preg_t [NWB-1:0]        wb_p;
    logic  [NWB-1:0][63:0]  wb_d;

    function automatic logic [63:0] rd_op(input preg_t p);
        logic [63:0] v;
        v = prf[p];
        for (int i = 0; i < NWB; i++) if (wb_v[i] && wb_p[i] == p) v = wb_d[i];
        if (p == '0) v = '0;
        return v;
    endfunction

    // =====================================================================
    // Pipelines INT (portas 0..2): IS -> RR -> EX
    // =====================================================================
    logic [2:0]        rr_v, ex_v;
    exu_t [2:0]        rr_u, ex_u;
    logic [2:0][63:0]  ex_a, ex_b;

    // ALU
    function automatic logic [63:0] alu(input alu_op_t op, input logic word,
                                        input logic [63:0] a, input logic [63:0] b);
        logic [63:0] r;
        logic [5:0]  sh;
        sh = word ? {1'b0, b[4:0]} : b[5:0];
        case (op)
            ALU_ADD:  r = a + b;
            ALU_SUB:  r = a - b;
            ALU_SLL:  r = word ? {32'b0, a[31:0] << sh[4:0]} : (a << sh);
            ALU_SLT:  r = {63'b0, $signed(a) < $signed(b)};
            ALU_SLTU: r = {63'b0, a < b};
            ALU_XOR:  r = a ^ b;
            ALU_SRL:  r = word ? {32'b0, a[31:0] >> sh[4:0]} : (a >> sh);
            ALU_SRA:  r = word ? {32'b0, 32'($signed(a[31:0]) >>> sh[4:0])} : 64'($signed(a) >>> sh);
            ALU_OR:   r = a | b;
            ALU_AND:  r = a & b;
            default:  r = '0;
        endcase
        if (word) r = {{32{r[31]}}, r[31:0]};
        return r;
    endfunction

    logic [2:0][63:0] ex_res;
    logic [2:0]       br_taken, br_mis;
    logic [2:0][63:0] br_target, br_seq;

    always_comb begin
        for (int s = 0; s < 3; s++) begin
            logic [63:0] opa, opb, act, prd;
            opa = ex_u[s].op_a_zero ? 64'd0 : (ex_u[s].op_a_pc ? ex_u[s].pc : ex_a[s]);
            opb = ex_u[s].op_b_imm ? ex_u[s].imm : ex_b[s];
            br_seq[s]    = ex_u[s].pc + (ex_u[s].is_rvc ? 64'd2 : 64'd4);
            br_taken[s]  = 1'b0;
            br_target[s] = ex_u[s].pc + ex_u[s].imm;
            case (ex_u[s].fu)
                FU_JAL:  br_taken[s] = 1'b1;
                FU_JALR: begin
                    br_taken[s]  = 1'b1;
                    br_target[s] = (ex_a[s] + ex_u[s].imm) & ~64'd1;
                end
                FU_BRANCH: begin
                    case (ex_u[s].funct3)
                        3'b000:  br_taken[s] = (ex_a[s] == ex_b[s]);
                        3'b001:  br_taken[s] = (ex_a[s] != ex_b[s]);
                        3'b100:  br_taken[s] = ($signed(ex_a[s]) <  $signed(ex_b[s]));
                        3'b101:  br_taken[s] = ($signed(ex_a[s]) >= $signed(ex_b[s]));
                        3'b110:  br_taken[s] = (ex_a[s] <  ex_b[s]);
                        default: br_taken[s] = (ex_a[s] >= ex_b[s]);
                    endcase
                end
                default: ;
            endcase
            act = br_taken[s] ? br_target[s] : br_seq[s];
            prd = ex_u[s].pred_taken ? ex_u[s].pred_target : br_seq[s];
            br_mis[s] = ex_v[s] && (ex_u[s].fu == FU_BRANCH || ex_u[s].fu == FU_JALR) && (act != prd);
            case (ex_u[s].fu)
                FU_JAL, FU_JALR: ex_res[s] = br_seq[s];
                default:         ex_res[s] = alu(ex_u[s].alu_op, ex_u[s].word, opa, opb);
            endcase
        end
    end

    // erro de predição: o mais antigo entre as portas de desvio
    always_comb begin
        int sel;
        sel = -1;
        for (int s = 0; s < 2; s++)
            if (br_mis[s] && (sel < 0 || rob_age(ex_u[s].rob, rob_head) < rob_age(ex_u[sel].rob, rob_head)))
                sel = s;
        br_kill = (sel >= 0) && !flush_all;
        br_rob  = ex_u[sel < 0 ? 0 : sel].rob;
        br_ck   = ex_u[sel < 0 ? 0 : sel].ck;
        br_pc   = br_taken[sel < 0 ? 0 : sel] ? br_target[sel < 0 ? 0 : sel] : br_seq[sel < 0 ? 0 : sel];
    end

    // atualização do preditor (um desvio por ciclo; prioridade ao erro de predição)
    always_comb begin
        int s;
        logic lnk, ret;
        s = -1;
        if (br_kill) s = (br_rob == ex_u[0].rob && br_mis[0]) ? 0 : 1;
        else if (ex_v[0] && (ex_u[0].fu == FU_BRANCH || ex_u[0].fu == FU_JAL || ex_u[0].fu == FU_JALR)) s = 0;
        else if (ex_v[1] && (ex_u[1].fu == FU_BRANCH || ex_u[1].fu == FU_JAL || ex_u[1].fu == FU_JALR)) s = 1;
        bp_upd_valid = (s >= 0) && !flush_all;
        if (s < 0) s = 0;
        lnk = ex_u[s].ras_link && ex_u[s].fu != FU_BRANCH;
        ret = ex_u[s].ras_ret;
        bp_upd_pc     = ex_u[s].pc;
        bp_upd_rvc    = ex_u[s].is_rvc;
        bp_upd_taken  = br_taken[s];
        bp_upd_target = br_target[s];
        if (ex_u[s].fu == FU_BRANCH) bp_upd_type = 3'd0;
        else if (lnk)                bp_upd_type = 3'd2;
        else if (ret)                bp_upd_type = 3'd3;
        else if (ex_u[s].fu == FU_JAL) bp_upd_type = 3'd1;
        else                         bp_upd_type = 3'd4;
    end

    // MUL (porta 2): RR -> X1 (operandos) -> X2 (produto, WB)
    logic        mul_v;
    exu_t        mul_u;
    logic [63:0] mul_a, mul_b, mul_res;
    always_comb begin
        logic [129:0] p;
        logic         sa, sb;
        sa = (mul_u.funct3 == 3'b001) || (mul_u.funct3 == 3'b010);
        sb = (mul_u.funct3 == 3'b001);
        p  = 130'($signed({sa & mul_a[63], mul_a}) * $signed({sb & mul_b[63], mul_b}));
        case (mul_u.funct3)
            3'b000:  mul_res = mul_u.word ? {{32{p[31]}}, p[31:0]} : p[63:0];
            default: mul_res = p[127:64];
        endcase
    end

    // DIV (porta 2)
    logic        div_busy, div_done;
    exu_t        div_u;
    logic [63:0] div_res;
    logic        div_start;
    assign div_start = ex_v[2] && ex_u[2].fu == FU_DIV && !killed(ex_u[2].rob);

    supernova_div u_div (
        .clk, .rst_n,
        .start(div_start), .kill(div_busy && killed(div_u.rob)),
        .funct3(ex_u[2].funct3), .word(ex_u[2].word),
        .a(ex_a[2]), .b(ex_b[2]),
        .done(div_done), .result(div_res)
    );
    assign div_blk = div_busy || (rr_v[2] && rr_u[2].fu == FU_DIV) || (ex_v[2] && ex_u[2].fu == FU_DIV);

    // =====================================================================
    // Pipeline FP: IS -> RR -> EX (FPU multiciclo)
    // =====================================================================
    logic        rrf_v, exf_v;
    exu_t        rrf_u, exf_u;
    logic [63:0] exf_a, exf_b, exf_c;
    logic        fpu_busy, fpu_done, fpu_start;
    exu_t        fpu_u;
    logic [63:0] fpu_res;
    logic [4:0]  fpu_flags;
    assign fpu_start = exf_v && !killed(exf_u.rob);

    supernova_fpu u_fpu (
        .clk, .rst_n,
        .start(fpu_start), .kill(fpu_busy && killed(fpu_u.rob)),
        .op(exf_u.fop), .dbl(exf_u.fp_dbl), .src_dbl(exf_u.fp_src_dbl),
        .int_sz(exf_u.fp_int_sz), .rm(exf_u.rm),
        .a(exf_a), .b(exf_b), .c(exf_c),
        .done(fpu_done), .result(fpu_res), .fflags(fpu_flags)
    );
    assign fpu_blk = fpu_busy || rrf_v || exf_v;

    // =====================================================================
    // Pipeline MEM: IS -> RR -> M (LSU)
    // =====================================================================
    logic        rrm_v, m_v;
    exu_t        rrm_u, m_u;
    logic [$clog2(IQM_N)-1:0] rrm_slot, m_slot;
    logic [63:0] m_a, m_b;

    logic        lsu_done, lsu_exc, lsu_replay, lsu_replay_sq, lsu_side, lsu_inflight, lsu_mmio, lsu_bpa;
    logic [63:0] lsu_result, lsu_tval;
    logic [4:0]  lsu_cause;
    logic [NTRIG-1:0][1:0] lsu_trig_hit;
    logic        m_kill, m_leave;
    logic [2:0]  sq_alloc_n, sq_commit_n;
    logic        sq_rb;
    logic [SQW:0] sq_rb_tail;

    assign m_kill  = m_v && killed(m_u.rob);
    assign m_leave = !m_v || m_kill || lsu_done;
    assign mem_sel_ok = !rrm_v || m_leave;

    logic side_ok;
    assign side_ok = m_v && (m_u.rob == rob_head) && (rob_count != '0) && !irq_pending && !flush_all;

    always_comb begin
        int n;
        n = 0;
        for (int k = 0; k < DEC_W; k++) n += int'(rn_st[k]);
        sq_alloc_n = rn_fire ? 3'(n) : 3'd0;
        sq_rb      = br_kill && !flush_all;
        sq_rb_tail = ck_sq[br_ck];
    end

    supernova_lsu #(.PMA_BASE(PMA_BASE), .PMA_SIZE(PMA_SIZE), .PMA_ATTR(PMA_ATTR)) u_lsu (
        .clk, .rst_n,
        .req_valid(m_v), .req_fu(m_u.fu),
        .req_size(m_u.funct3), .req_fp(m_u.mem_fp), .req_amo_op(m_u.amo_op),
        .req_vaddr(m_a + m_u.imm), .req_wdata(m_b), .req_sq(m_u.sq),
        .side_ok, .kill(m_kill),
        .done(lsu_done), .result(lsu_result), .exc(lsu_exc), .exc_cause(lsu_cause),
        .exc_tval(lsu_tval), .replay(lsu_replay), .replay_sq(lsu_replay_sq),
        .side_effect(lsu_side), .side_inflight(lsu_inflight), .mmio(lsu_mmio),
        .bp_after(lsu_bpa), .trig_hit(lsu_trig_hit), .trig,
        .trig_mie(st_mie), .trig_sie(st_sie), .trig_deleg(deleg_bp),
        .sq_alloc_n, .sq_tail, .sq_head, .sq_free, .sq_unk_dist,
        .sq_rollback(sq_rb), .sq_rollback_tail(sq_rb_tail), .sq_flush(flush_all),
        .sq_commit_n, .sq_pop, .st_quiet,
        .satp, .priv, .mprv, .mpp, .sum, .mxr, .sf_valid(sfence_commit), .sf_va(sf_va), .sf_vpn(sf_vpn), .sf_asid(sf_asid), .sf_asid_val(sf_asid_val), .pmpcfg, .pmp_lo, .pmp_hi, .pmp_any_locked,
        .ptw_req(ptw_req_d), .ptw_vpn(ptw_vpn_d), .ptw_gnt(!ptw_busy),
        .ptw_resp_valid, .ptw_resp_for_d, .ptw_resp_vpn, .ptw_resp_asid, .ptw_resp_page_fault,
        .ptw_resp_access_fault, .ptw_resp_insert, .ptw_resp_ppn, .ptw_resp_level, .ptw_resp_flags,
        .snoop_inv_valid(snoop_req_in.valid && snoop_req_in.op == COH_INVALIDATE),
        .snoop_inv_line(snoop_req_in.addr[55:6]),
        .dmem_req, .dmem_we, .dmem_addr, .dmem_wdata, .dmem_wstrb, .dmem_uncached,
        .dmem_is_amo, .dmem_amo_op,
        .dmem_ack, .dmem_rdata, .dmem_error
    );

    logic m_ok;      // LSU concluiu a uop (sem replay) e ela não foi descartada
    assign m_ok = m_v && !m_kill && lsu_done && !lsu_replay;

    // retorno para a fila MEM (registrado não é necessário: combinacional)
    assign m_done_q      = m_ok;
    assign m_replay_q    = m_v && !m_kill && lsu_done && lsu_replay;
    assign m_replay_sq_q = lsu_replay_sq;
    assign m_fb_slot     = m_slot;

    // =====================================================================
    // Writeback / wakeup
    // =====================================================================
    logic        csr_wr;      // escrita do rd de CSR no commit
    logic [63:0] csr_rdata;

    always_comb begin
        for (int s = 0; s < 3; s++) begin
            wb_v[s] = ex_v[s] && ex_u[s].rd_en && (ex_u[s].fu != FU_MUL) && (ex_u[s].fu != FU_DIV);
            wb_p[s] = ex_u[s].pd;
            wb_d[s] = ex_res[s];
        end
        wb_v[P_MUL] = mul_v && mul_u.rd_en;
        wb_p[P_MUL] = mul_u.pd;
        wb_d[P_MUL] = mul_res;
        wb_v[P_DIV] = div_done && div_busy && div_u.rd_en && !killed(div_u.rob);
        wb_p[P_DIV] = div_u.pd;
        wb_d[P_DIV] = div_res;
        wb_v[P_LSU] = m_ok && m_u.rd_en && !lsu_exc;
        wb_p[P_LSU] = m_u.pd;
        wb_d[P_LSU] = lsu_result;
        wb_v[P_FPU] = fpu_done && fpu_busy && fpu_u.rd_en && !killed(fpu_u.rob);
        wb_p[P_FPU] = fpu_u.pd;
        wb_d[P_FPU] = fpu_res;
        wb_v[P_CSR] = csr_wr && ser_u.rd_en;
        wb_p[P_CSR] = ser_pd;
        wb_d[P_CSR] = csr_rdata;

        // wakeup: ALUs na seleção, MUL no RR, demais no WB
        for (int s = 0; s < 3; s++) begin
            wk_v[s] = isi_v[s] && isi_u[s].rd_en && (isi_u[s].fu != FU_MUL) && (isi_u[s].fu != FU_DIV);
            wk_p[s] = isi_u[s].pd;
        end
        wk_v[P_MUL] = rr_v[2] && rr_u[2].fu == FU_MUL && rr_u[2].rd_en;
        wk_p[P_MUL] = rr_u[2].pd;
        for (int i = P_DIV; i < NWK; i++) begin
            wk_v[i] = wb_v[i];
            wk_p[i] = wb_p[i];
        end
    end

    // =====================================================================
    // COMMIT
    // =====================================================================
    logic [COMMIT_W-1:0]       cm_v;           // efetivadas neste ciclo
    rob_idx_t [COMMIT_W-1:0]   cm_idx;
    logic [COMMIT_W-1:0]       cm_rd_en;
    logic [COMMIT_W-1:0][5:0]  cm_rd;
    preg_t [COMMIT_W-1:0]      cm_pd, cm_pold;
    logic [2:0]                cm_ck_n;

    logic        csr_illegal;
    logic [63:0] trap_target, xret_target;
    logic        trap_valid, trap_intr;
    logic [4:0]  trap_cause;
    logic [63:0] trap_epc, trap_tval;
    logic        do_mret, do_sret;
    logic        csr_commit;
    logic        fencei_commit;
    logic        serial_flush;
    logic [63:0] serial_pc;
    logic        exc_head;
    logic [63:0] ser_a, ser_b;     // operandos da uop serializada (PRF)

    assign ser_a = (ser_ps1 == '0) ? 64'd0 : prf[ser_ps1];
    assign ser_b = (ser_ps2 == '0) ? 64'd0 : prf[ser_ps2];

    always_comb begin
        logic stop, ras_used;
        rob_idx_t h;
        logic [63:0] nxt;
        trap_valid = 1'b0; trap_intr = 1'b0; trap_cause = '0; trap_epc = '0; trap_tval = '0;
        do_mret = 1'b0; do_sret = 1'b0;
        csr_commit = 1'b0; csr_wr = 1'b0;
        sfence_commit = 1'b0; fencei_commit = 1'b0;
        serial_flush = 1'b0; serial_pc = '0;
        exc_head = 1'b0;
        cm_v = '0;
        stop = 1'b0;
        ras_used = 1'b0;

        for (int k = 0; k < COMMIT_W; k++) cm_idx[k] = rob_head + rob_idx_t'(k);
        h   = rob_head;
        nxt = rob_s[h].pc + (rob_s[h].is_rvc ? 64'd2 : 64'd4);

        if (rob_count != '0) begin
            if (irq_pending && !rob_side[h] && !lsu_inflight) begin
                trap_valid = 1'b1; trap_intr = 1'b1; trap_cause = irq_cause;
                trap_epc = rob_s[h].pc; trap_tval = '0;
                stop = 1'b1;
            end else if (!rob_done[h]) begin
                stop = 1'b1;
            end else if (rob_exc[h]) begin
                exc_head = 1'b1;
                trap_valid = 1'b1; trap_cause = rob_cause[h];
                trap_epc = rob_s[h].pc; trap_tval = xr_tval;
                stop = 1'b1;
            end else if (rob_s[h].fu == FU_CSR) begin
                stop = 1'b1;
                if (csr_illegal) begin
                    exc_head = 1'b1;
                    trap_valid = 1'b1; trap_cause = EXC_ILLEGAL_INSTR;
                    trap_epc = rob_s[h].pc; trap_tval = {32'b0, rob_s[h].instr};
                end else begin
                    cm_v[0] = 1'b1; csr_commit = 1'b1; csr_wr = 1'b1;
                    serial_flush = 1'b1; serial_pc = nxt;
                end
            end else if (rob_s[h].fu == FU_SYS) begin
                stop = 1'b1;
                case (ser_u.sys)
                    SYS_MRET: begin cm_v[0] = 1'b1; do_mret = 1'b1; end
                    SYS_SRET: begin cm_v[0] = 1'b1; do_sret = 1'b1; end
                    SYS_WFI: begin
                        if (wfi_wake) begin cm_v[0] = 1'b1; serial_flush = 1'b1; serial_pc = nxt; end
                    end
                    SYS_FENCEI: begin
                        if (st_quiet) begin
                            cm_v[0] = 1'b1; fencei_commit = 1'b1;
                            serial_flush = 1'b1; serial_pc = nxt;
                        end
                    end
                    SYS_SFENCE: begin
                        cm_v[0] = 1'b1; sfence_commit = 1'b1;
                        serial_flush = 1'b1; serial_pc = nxt;
                    end
                    default: begin   // FENCE: stores anteriores visíveis
                        if (st_quiet) cm_v[0] = 1'b1;
                    end
                endcase
            end

            // commit em ordem das demais
            for (int k = 0; k < COMMIT_W; k++) begin
                rob_idx_t e;
                e = cm_idx[k];
                if (!stop) begin
                    if ((ROB_W+1)'(k) >= rob_count) stop = 1'b1;
                    else if (!rob_done[e] || rob_exc[e]) stop = 1'b1;
                    else if (k > 0 && (rob_s[e].fu == FU_CSR || rob_s[e].fu == FU_SYS)) stop = 1'b1;
                    else if (k > 0 && irq_pending) stop = 1'b1;
                    else if ((rob_s[e].ras_push || rob_s[e].ras_pop) && ras_used) stop = 1'b1;
                    else begin
                        cm_v[k] = 1'b1;
                        if (rob_s[e].ras_push || rob_s[e].ras_pop) ras_used = 1'b1;
                        if (rob_bpa[e]) stop = 1'b1;
                    end
                end
            end
        end

        // trigger com temporização "após": a instrução efetiva e o trap ocorre na seguinte
        if (!trap_valid) begin
            for (int k = 0; k < COMMIT_W; k++) begin
                rob_idx_t e;
                e = cm_idx[k];
                if (cm_v[k] && rob_bpa[e] && !trap_valid) begin
                    trap_valid = 1'b1; trap_intr = 1'b0; trap_cause = EXC_BREAKPOINT;
                    trap_epc   = rob_s[e].pc + (rob_s[e].is_rvc ? 64'd2 : 64'd4);
                    trap_tval  = xr_tval;
                    serial_flush = 1'b0;
                end
            end
        end

        flush_all = trap_valid || serial_flush || do_mret || do_sret;
        flush_pc  = trap_valid ? trap_target : (do_mret || do_sret) ? xret_target : serial_pc;
    end

    // efeitos do commit
    always_comb begin
        int nck, nst;
        nck = 0; nst = 0;
        trig_hit_we  = 1'b0;
        trig_hit_val = '0;
        ras_arch_push = 1'b0; ras_arch_pop = 1'b0; ras_arch_push_addr = '0;
        for (int k = 0; k < COMMIT_W; k++) begin
            rob_idx_t e;
            e = cm_idx[k];
            cm_rd_en[k] = cm_v[k] && rob_s[e].rd_en;
            cm_rd[k]    = {rob_s[e].rd_fp, rob_s[e].rd};
            cm_pd[k]    = rob_s[e].pd;
            cm_pold[k]  = rob_s[e].pold;
            if (cm_v[k]) begin
                nck += int'(rob_s[e].has_ck);
                nst += int'(rob_s[e].is_store);
                trig_hit_we  = 1'b1;
                trig_hit_val = trig_hit_val | rob_s[e].trig_hit | rob_ltrig[e];
                if (rob_s[e].ras_push) begin
                    ras_arch_push      = 1'b1;
                    ras_arch_push_addr = rob_s[e].pc + (rob_s[e].is_rvc ? 64'd2 : 64'd4);
                end
                if (rob_s[e].ras_pop) ras_arch_pop = 1'b1;
            end
        end
        if (exc_head) begin
            trig_hit_we  = 1'b1;
            trig_hit_val = trig_hit_val | rob_s[rob_head].trig_hit | rob_ltrig[rob_head];
        end
        cm_ck_n     = 3'(nck);
        sq_commit_n = 3'(nst);
    end

    // PTW: descarta walks em andamento em SFENCE.VMA ou troca de satp
    assign tlb_flush_all = sfence_commit || csr_tlb_flush;
    assign sf_va       = ser_u.instr[19:15] != 5'd0;
    assign sf_vpn      = ser_a[38:12];
    assign sf_asid     = ser_u.instr[24:20] != 5'd0;
    assign sf_asid_val = ser_b[15:0];
    assign icache_inval  = fencei_commit;

    logic        fp_dirty;
    logic [4:0]  fflags_set;
    logic [2:0]  n_commit;
    always_comb begin
        fp_dirty   = 1'b0;
        fflags_set = '0;
        n_commit   = '0;
        for (int k = 0; k < COMMIT_W; k++) begin
            rob_idx_t e;
            e = cm_idx[k];
            if (cm_v[k]) begin
                n_commit = n_commit + 1'b1;
                if (rob_s[e].rd_en && rob_s[e].rd_fp) fp_dirty = 1'b1;
                if (rob_s[e].fu == FU_FPU) fflags_set = fflags_set | rob_ff[e];
            end
        end
    end

    supernova_csr #(.HART_ID(HART_ID)) u_csr (
        .clk, .rst_n,
        .csr_addr(ser_u.csr), .csr_op(ser_u.funct3), .csr_wsrc(ser_u.funct3[2] ? ser_u.imm : ser_a),
        .csr_wnz(ser_u.instr[19:15] != 5'd0), .csr_commit,
        .csr_rdata, .csr_illegal,
        .trap_valid, .trap_intr, .trap_cause, .trap_epc, .trap_tval, .trap_target,
        .mret(do_mret), .sret(do_sret), .xret_target,
        .instret_inc(n_commit),
        .fp_dirty, .fflags_set,
        .irq_mtip(timer_irq), .irq_msip(software_irq), .irq_meip(external_irq),
        .irq_seip(s_external_irq), .mtime,
        .irq_pending, .irq_cause, .wfi_wake,
        .priv, .satp, .mprv, .mpp, .sum, .mxr, .tvm, .tw, .tsr, .fs, .frm,
        .pmpcfg, .pmpaddr, .pmp_lo, .pmp_hi, .pmp_any_locked,
        .trig, .mie_out(st_mie), .sie_out(st_sie), .deleg_bp, .trig_hit_we, .trig_hit_val,
        .tlb_flush(csr_tlb_flush)
    );

    // =====================================================================
    // Sequencial
    // =====================================================================
    // PRF
    always_ff @(posedge clk) begin
        for (int i = 0; i < NWB; i++)
            if (wb_v[i] && wb_p[i] != '0) prf[wb_p[i]] <= wb_d[i];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rob_head_p <= '0;
            rob_tail_p <= '0;
            ser_pend   <= 1'b0;
            xr_v       <= 1'b0;
            rr_v <= '0; ex_v <= '0;
            rrf_v <= 1'b0; exf_v <= 1'b0;
            rrm_v <= 1'b0; m_v <= 1'b0;
            mul_v <= 1'b0;
            div_busy <= 1'b0;
            fpu_busy <= 1'b0;
        end else begin
            // ---------------- ROB: conclusão ----------------
            for (int s = 0; s < 3; s++)
                if (ex_v[s] && ex_u[s].fu != FU_MUL && ex_u[s].fu != FU_DIV) rob_done[ex_u[s].rob] <= 1'b1;
            if (mul_v) rob_done[mul_u.rob] <= 1'b1;
            if (div_done && div_busy) rob_done[div_u.rob] <= 1'b1;
            if (fpu_done && fpu_busy) begin
                rob_done[fpu_u.rob] <= 1'b1;
                rob_ff[fpu_u.rob]   <= fpu_flags;
            end
            if (m_ok) begin
                rob_done[m_u.rob]  <= 1'b1;
                rob_exc[m_u.rob]   <= lsu_exc;
                rob_cause[m_u.rob] <= lsu_cause;
                rob_side[m_u.rob]  <= lsu_side;
                rob_mmio[m_u.rob]  <= lsu_mmio;
                rob_bpa[m_u.rob]   <= lsu_bpa && !lsu_exc;
                rob_ltrig[m_u.rob] <= lsu_trig_hit;
            end

            // ---------------- ROB: despacho ----------------
            if (rn_fire) begin
                for (int k = 0; k < DEC_W; k++) begin
                    if (dq_v[k]) begin
                        uop_t u;
                        rob_idx_t e;
                        rob_s_t s;
                        u = dq_u[k];
                        e = rn_e[k].rob;
                        s.pc = u.pc; s.instr = u.instr; s.is_rvc = u.is_rvc; s.fu = u.fu;
                        s.rd_en = u.rd_en; s.rd_fp = u.rd_fp; s.rd = u.rd;
                        s.pd = rn_pd[k]; s.pold = rn_pold[k];
                        s.has_ck = rn_ck[k]; s.is_store = rn_st[k];
                        s.ras_push = (u.fu == FU_JAL || u.fu == FU_JALR) && is_link(u.rd);
                        s.ras_pop  = rn_e[k].ras_ret;
                        s.trig_hit = u.trig_hit;
                        rob_s[e]     <= s;
                        rob_done[e]  <= rn_none[k];
                        rob_exc[e]   <= u.exc;
                        rob_cause[e] <= u.exc_cause;
                        rob_side[e]  <= 1'b0;
                        rob_mmio[e]  <= 1'b0;
                        rob_bpa[e]   <= 1'b0;
                        rob_ff[e]    <= '0;
                        rob_ltrig[e] <= '0;
                        if (rn_ck[k]) ck_sq[rn_ckidx[k]] <= rn_sq[k];
                    end
                end
                if (ser_disp(dq_u[0])) begin
                    ser_pend <= 1'b1;
                    ser_u    <= dq_u[0];
                    ser_ps1  <= rn_ps1[0];
                    ser_ps2  <= rn_ps2[0];
                    ser_pd   <= rn_pd[0];
                end
            end

            // ---------------- ROB: ponteiros ----------------
            begin
                logic [ROB_W:0] nhead;
                nhead = rob_head_p;
                for (int k = 0; k < COMMIT_W; k++) if (cm_v[k]) nhead = nhead + 1'b1;
                rob_head_p <= nhead;
                if (flush_all) begin
                    rob_tail_p <= nhead;
                end else if (br_kill) begin
                    rob_tail_p <= rob_head_p + (ROB_W+1)'(rob_age(br_rob, rob_head)) + 1'b1;
                end else if (rn_fire) begin
                    logic [ROB_W:0] t;
                    t = rob_tail_p;
                    for (int k = 0; k < DEC_W; k++) if (dq_v[k]) t = t + 1'b1;
                    rob_tail_p <= t;
                end
                // a uop serializada é a única no ROB: sai no primeiro commit
                if (flush_all || cm_v[0]) ser_pend <= 1'b0;
            end

            // ---------------- registro de exceção (tval) ----------------
            begin
                logic        v;
                rob_idx_t    r;
                logic [63:0] t;
                v = xr_v; r = xr_rob; t = xr_tval;
                if (v && br_kill && rob_age(r, rob_head) > rob_age(br_rob, rob_head)) v = 1'b0;
                if (m_ok && (lsu_exc || lsu_bpa) &&
                    (!v || rob_age(m_u.rob, rob_head) < rob_age(r, rob_head))) begin
                    v = 1'b1; r = m_u.rob; t = lsu_exc ? lsu_tval : (m_a + m_u.imm);
                end
                if (rn_fire && !v) begin
                    for (int k = DEC_W - 1; k >= 0; k--)
                        if (dq_v[k] && dq_u[k].exc) begin
                            v = 1'b1; r = rn_e[k].rob; t = dq_u[k].exc_tval;
                        end
                end
                if (flush_all) v = 1'b0;
                xr_v <= v; xr_rob <= r; xr_tval <= t;
            end

            // ---------------- INT: IS -> RR -> EX ----------------
            for (int s = 0; s < 3; s++) begin
                rr_v[s] <= isi_v[s] && !killed(isi_u[s].rob);
                rr_u[s] <= isi_u[s];
                ex_v[s] <= rr_v[s] && !killed(rr_u[s].rob);
                ex_u[s] <= rr_u[s];
                ex_a[s] <= rd_op(rr_u[s].ps1);
                ex_b[s] <= rd_op(rr_u[s].ps2);
            end

            // MUL
            mul_v <= ex_v[2] && ex_u[2].fu == FU_MUL && !killed(ex_u[2].rob);
            mul_u <= ex_u[2];
            mul_a <= ex_a[2];
            mul_b <= ex_b[2];

            // DIV
            if (div_start) begin
                div_busy <= 1'b1;
                div_u    <= ex_u[2];
            end else if (div_busy && (div_done || killed(div_u.rob))) begin
                div_busy <= 1'b0;
            end

            // ---------------- FP ----------------
            rrf_v <= isf_v && !killed(isf_u.rob);
            rrf_u <= isf_u;
            exf_v <= rrf_v && !killed(rrf_u.rob);
            exf_u <= rrf_u;
            exf_a <= rd_op(rrf_u.ps1);
            exf_b <= rd_op(rrf_u.ps2);
            exf_c <= rd_op(rrf_u.ps3);
            if (fpu_start) begin
                fpu_busy <= 1'b1;
                fpu_u    <= exf_u;
            end else if (fpu_busy && (fpu_done || killed(fpu_u.rob))) begin
                fpu_busy <= 1'b0;
            end

            // ---------------- MEM ----------------
            if (m_leave) begin
                m_v    <= rrm_v && !killed(rrm_u.rob);
                m_u    <= rrm_u;
                m_slot <= rrm_slot;
                m_a    <= rd_op(rrm_u.ps1);
                m_b    <= rd_op(rrm_u.ps2);
            end
            if (mem_sel_ok) begin
                rrm_v    <= ism_v && !killed(ism_u.rob);
                rrm_u    <= ism_u;
                rrm_slot <= ism_slot;
            end else if (rrm_v && killed(rrm_u.rob)) begin
                rrm_v <= 1'b0;
            end
        end
    end

    // =====================================================================
    // Trace
    // =====================================================================
    always_comb begin
        for (int k = 0; k < COMMIT_W; k++) begin
            rob_idx_t e;
            e = cm_idx[k];
            trace_valid[k]  = cm_v[k];
            trace_pc[k]     = rob_s[e].pc;
            trace_instr[k]  = rob_s[e].instr;
            trace_rd_en[k]  = cm_rd_en[k];
            trace_rd_fp[k]  = rob_s[e].rd_fp;
            trace_rd[k]     = rob_s[e].rd;
            trace_rd_val[k] = (rob_s[e].fu == FU_CSR) ? csr_rdata :
                              (rob_s[e].pd == '0) ? 64'd0 : prf[rob_s[e].pd];
            trace_mmio[k]   = rob_mmio[e];
        end
        trace_trap       = trap_valid;
        trace_trap_intr  = trap_intr;
        trace_trap_cause = trap_cause;
        trace_trap_epc   = trap_epc;
        trace_trap_tval  = trap_tval;
        trace_priv       = priv;
    end

endmodule
