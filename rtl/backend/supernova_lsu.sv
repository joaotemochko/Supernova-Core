`timescale 1ns/1ps
`default_nettype none

import supernova_pkg::*;

/**
 * @module supernova_lsu
 * @brief Load/Store Unit do Supernova (porta de memória do backend OoO).
 *
 * - Store queue (SQ) especulativa: stores executam fora de ordem (tradução,
 *   PMP/PMA, triggers) e gravam endereço físico/dado na SQ; são drenados para
 *   o store buffer (SB) e para a D-Cache somente após o commit, em ordem.
 * - Loads buscam na SQ o store mais novo e mais antigo que eles que se
 *   sobrepõe: forwarding se o store cobre todos os bytes; caso contrário o
 *   load volta à fila de emissão até a SQ drenar ('wait_sq').
 * - D-Cache L1 VIPT 32KB, 8 vias, linha 64B, write-through / no-write-allocate,
 *   hit em 1 ciclo. SB coalescente drenado para dmem em ordem; toda leitura
 *   de memória (refill, MMIO, atômicos, PTW) aguarda o SB vazio.
 * - Operações com efeito colateral ou raras só executam na cabeça do ROB
 *   ('side_ok') e com a SQ sem stores efetivados pendentes: leituras MMIO,
 *   AMO/LR/SC (na interconexão) e acessos que cruzam doubleword (2 fases).
 *   Fora dessa condição retornam 'replay'.
 * - DTLB + PTW compartilhado (Sv39, Svade). Uma operação por vez (bloqueante
 *   em miss de cache/TLB).
 */
module supernova_lsu #(
    parameter logic [PMA_N-1:0][55:0] PMA_BASE = PMA_DEF_BASE,
    parameter logic [PMA_N-1:0][55:0] PMA_SIZE = PMA_DEF_SIZE,
    parameter logic [PMA_N-1:0][2:0]  PMA_ATTR = PMA_DEF_ATTR,
    parameter int SB_DEPTH = 8
)(
    input  wire          clk,
    input  wire          rst_n,

    // requisição (uop no estágio M; estável até done)
    input  wire          req_valid,
    input  fu_t          req_fu,         // FU_LOAD / FU_STORE / FU_AMO
    input  wire  [2:0]   req_size,       // funct3
    input  wire          req_fp,
    input  wire  [4:0]   req_amo_op,
    input  wire  [63:0]  req_vaddr,
    input  wire  [63:0]  req_wdata,
    input  wire  [SQW:0] req_sq,         // store: entrada própria; load: tail da SQ no rename
    input  wire          side_ok,        // cabeça do ROB, sem interrupção/flush pendente
    input  wire          kill,           // uop descartada

    output logic         done,
    output logic [63:0]  result,
    output logic         exc,
    output logic [4:0]   exc_cause,
    output logic [63:0]  exc_tval,
    output logic         replay,         // não executou: volta à fila de emissão
    output logic         replay_sq,      // ... e espera a SQ drenar (senão: espera a cabeça do ROB)
    output logic         side_effect,    // efeito colateral realizado (não interrompível)
    output logic         side_inflight,  // efeito colateral em andamento (bloqueia interrupções)
    output logic         bp_after,       // trigger com temporização "após": trap na próxima instrução
    output logic [NTRIG-1:0][1:0] trig_hit,
    input  trig_t [NTRIG-1:0] trig,
    input  wire          trig_mie,
    input  wire          trig_sie,
    input  wire          trig_deleg,
    output logic         mmio,           // leitura não-cacheável concluída

    // ---------------- store queue ----------------
    input  wire  [2:0]   sq_alloc_n,     // stores despachados neste ciclo
    output logic [SQW:0] sq_tail,
    output logic [SQW:0] sq_head,
    output logic [SQW:0] sq_free,
    output logic [SQW:0] sq_unk_dist,    // distância da cabeça até o 1º store sem endereço
    input  wire          sq_rollback,    // erro de predição: descarta stores mais novos
    input  wire  [SQW:0] sq_rollback_tail,
    input  wire          sq_flush,       // flush total: descarta stores não efetivados
    input  wire  [2:0]   sq_commit_n,    // stores efetivados neste ciclo
    output logic         sq_pop,         // um store saiu da SQ neste ciclo
    output logic         st_quiet,       // SQ sem stores efetivados e SB vazio

    // estado de tradução
    input  wire  [63:0]  satp,
    input  wire  [1:0]   priv,
    input  wire          mprv,
    input  wire  [1:0]   mpp,
    input  wire          sum,
    input  wire          mxr,
    input  wire          sf_valid,       // SFENCE.VMA
    input  wire          sf_va,
    input  wire  [26:0]  sf_vpn,
    input  wire          sf_asid,
    input  wire  [15:0]  sf_asid_val,
    input  wire  [15:0][7:0]  pmpcfg,
    input  wire  [15:0][57:0] pmp_lo,
    input  wire  [15:0][57:0] pmp_hi,
    input  wire               pmp_any_locked,

    // PTW
    output logic         ptw_req,
    output logic [26:0]  ptw_vpn,
    input  wire          ptw_gnt,
    input  wire          ptw_resp_valid,
    input  wire          ptw_resp_for_d,
    input  wire  [26:0]  ptw_resp_vpn,
    input  wire  [15:0]  ptw_resp_asid,
    input  wire          ptw_resp_page_fault,
    input  wire          ptw_resp_access_fault,
    input  wire          ptw_resp_insert,
    input  wire  [43:0]  ptw_resp_ppn,
    input  wire  [1:0]   ptw_resp_level,
    input  wire  [7:0]   ptw_resp_flags,

    // invalidação de linha vinda da interconexão (escrita de outro agente)
    input  wire          snoop_inv_valid,
    input  wire  [49:0]  snoop_inv_line,     // paddr[55:6]

    // memória de dados
    output logic         dmem_req,
    output logic         dmem_we,
    output logic [55:0]  dmem_addr,
    output logic [511:0] dmem_wdata,
    output logic [63:0]  dmem_wstrb,
    output logic         dmem_uncached,
    output logic         dmem_is_amo,        // operação atômica (executada na interconexão)
    output logic [4:0]   dmem_amo_op,        // funct5: LR=00010, SC=00011, AMO*
    input  wire          dmem_ack,
    input  wire  [511:0] dmem_rdata,
    input  wire          dmem_error
);
    localparam int WAYS = 8;
    localparam int SETS = 64;
    localparam int SBW  = $clog2(SB_DEPTH);

    // =====================================================================
    // Arrays da D-Cache
    // =====================================================================
    logic [43:0] dc_tag   [SETS][WAYS];
    logic [WAYS-1:0] dc_valid [SETS];
    logic [63:0] dc_data  [SETS][WAYS][8];
    logic [2:0]  dc_victim [SETS];

    // =====================================================================
    // Store queue
    // =====================================================================
    // ponteiros com bit de volta: [head, cptr) efetivados, [cptr, tail) especulativos
    logic [SQW:0]  q_head, q_cptr, q_tail;
    logic          sq_av   [SQ_N];      // endereço conhecido
    logic          sq_skip [SQ_N];      // já executado direto no SB (cruza doubleword)
    logic          sq_unc  [SQ_N];
    logic [52:0]   sq_pa   [SQ_N];      // paddr[55:3]
    logic [7:0]    sq_mask [SQ_N];
    logic [63:0]   sq_data [SQ_N];      // posicionado no doubleword

    logic [SQW:0]  sq_count;
    logic          sq_drained;          // nenhum store efetivado pendente
    assign sq_count   = q_tail - q_head;
    assign sq_head    = q_head;
    assign sq_tail    = q_tail;
    assign sq_free    = (SQW+1)'(SQ_N) - sq_count;
    assign sq_drained = (q_cptr == q_head);

    always_comb begin
        sq_unk_dist = sq_count;
        for (int k = SQ_N - 1; k >= 0; k--) begin
            logic [SQW-1:0] e;
            e = SQW'(q_head) + SQW'(k);
            if ((SQW+1)'(k) < sq_count && !sq_av[e]) sq_unk_dist = (SQW+1)'(k);
        end
    end

    // =====================================================================
    // Store buffer
    // =====================================================================
    // entradas por linha de 64B; stores cacheáveis à mesma linha são fundidos
    logic [49:0]  sb_addr [SB_DEPTH];   // paddr[55:6]
    logic [511:0] sb_data [SB_DEPTH];
    logic [63:0]  sb_strb [SB_DEPTH];
    logic        sb_unc  [SB_DEPTH];
    logic [SBW-1:0] sb_head, sb_tail;
    logic [SBW:0]   sb_count;
    logic           sb_empty;
    assign sb_empty = (sb_count == '0);
    assign st_quiet = sb_empty && sq_drained;

    // =====================================================================
    // FSM
    // =====================================================================
    typedef enum logic [2:0] {
        L_IDLE, L_PTW_REQ, L_PTW_WAIT, L_DRAIN_REFILL, L_REFILL, L_DRAIN_UNC, L_UNC, L_ATOM
    } lstate_t;
    lstate_t state;
    logic [55:0] refill_paddr_q;
    logic [55:0] unc_paddr_q;
    logic [7:0]  unc_mask_q;
    logic        uc_issued;
    logic [55:0] atom_paddr_q;
    logic        atom_q;
    logic [7:0]  atom_mask_q;
    logic        orphan;    // transação em voo pertence a uma uop já descartada

    // tipo de acesso
    logic is_load, is_store, is_lr, is_sc, is_amo_rmw;
    assign is_load    = (req_fu == FU_LOAD);
    assign is_store   = (req_fu == FU_STORE);
    assign is_lr      = (req_fu == FU_AMO) && (req_amo_op == 5'b00010);
    assign is_sc      = (req_fu == FU_AMO) && (req_amo_op == 5'b00011);
    assign is_amo_rmw = (req_fu == FU_AMO) && !is_lr && !is_sc;

    logic acc_read_perm;   // usa permissões de leitura (load, LR)
    assign acc_read_perm = is_load || is_lr;

    // ---------------------------------------------------------------------
    // Alinhamento: acessos desalinhados são suportados em hardware.
    // Um acesso que cruza o limite de doubleword é feito em 2 fases
    // (ph=0: doubleword do endereço; ph=1: doubleword seguinte), cada uma com
    // tradução, PMP/PMA e cache próprios. AMO/LR/SC desalinhados: access fault.
    // ---------------------------------------------------------------------
    logic        misaligned, xdw, xdw_page;
    logic [3:0]  nbytes;
    logic        ph;                 // fase atual (registrador)
    logic [63:0] ld_lo;              // doubleword baixo lido na fase 0
    logic [15:0] full_mask;
    logic [63:0] cur_vaddr;
    always_comb begin
        nbytes = 4'd1 << req_size[1:0];
        case (req_size[1:0])
            2'b00:   misaligned = 1'b0;
            2'b01:   misaligned = req_vaddr[0];
            2'b10:   misaligned = req_vaddr[1:0] != 2'b00;
            default: misaligned = req_vaddr[2:0] != 3'b000;
        endcase
        xdw      = (4'(req_vaddr[2:0]) + nbytes) > 4'd8;
        xdw_page = xdw && (req_vaddr[11:3] == 9'h1FF);
        full_mask  = ((16'd1 << nbytes) - 16'd1) << req_vaddr[2:0];
        cur_vaddr  = ph ? {req_vaddr[63:3] + 61'd1, 3'b000} : req_vaddr;
    end

    // execução só na cabeça do ROB e com stores anteriores já no SB
    logic head_ok;
    assign head_ok = side_ok && sq_drained;

    // ---------------------------------------------------------------------
    // Tradução
    // ---------------------------------------------------------------------
    logic [1:0] priv_eff;
    logic       vm;
    assign priv_eff = (mprv && priv == 2'b11) ? mpp : priv;
    assign vm       = (satp[63:60] == 4'd8) && (priv_eff != 2'b11);

    logic        dtlb_hit;
    logic [43:0] dtlb_ppn;
    logic [7:0]  dtlb_flags;
    logic [3:0]  dtlb_idx;
    logic        perm_fault;
    logic        inval_dtlb;

    supernova_tlb #(.ENTRIES(16)) u_dtlb (
        .clk, .rst_n,
        .lookup_vpn   (cur_vaddr[38:12]),
        .lookup_asid  (satp[59:44]),
        .lookup_hit   (dtlb_hit),
        .lookup_ppn   (dtlb_ppn),
        .lookup_flags (dtlb_flags),
        .lookup_idx   (dtlb_idx),
        .insert_valid (ptw_resp_valid && ptw_resp_for_d && ptw_resp_insert && !sf_valid),
        .insert_asid  (ptw_resp_asid),
        .insert_vpn   (ptw_resp_vpn),
        .insert_ppn   (ptw_resp_ppn),
        .insert_level (ptw_resp_level),
        .insert_flags (ptw_resp_flags),
        .flush        (sf_valid),
        .flush_va     (sf_va),
        .flush_vpn    (sf_vpn),
        .flush_asid   (sf_asid),
        .flush_asid_val(sf_asid_val),
        .inval_valid  (inval_dtlb),
        .inval_idx    (dtlb_idx)
    );

    always_comb begin
        logic u, r, w, x, a, d;
        r = dtlb_flags[1]; w = dtlb_flags[2]; x = dtlb_flags[3];
        u = dtlb_flags[4]; a = dtlb_flags[6]; d = dtlb_flags[7];
        perm_fault = 1'b0;
        if (u ? (priv_eff == 2'b01 && !sum) : (priv_eff == 2'b00)) perm_fault = 1'b1;
        if (acc_read_perm) begin
            if (!(r || (mxr && x))) perm_fault = 1'b1;
            if (!a) perm_fault = 1'b1;
        end else begin
            if (!w) perm_fault = 1'b1;
            if (!a || !d) perm_fault = 1'b1;
        end
    end

    logic        noncanon;
    logic [55:0] paddr;
    assign noncanon = cur_vaddr[63:39] != {25{cur_vaddr[38]}};
    assign paddr    = vm ? {dtlb_ppn, cur_vaddr[11:0]} : cur_vaddr[55:0];

    logic pmp_ok;
    supernova_pmp u_pmp (.cfg(pmpcfg), .lo(pmp_lo), .hi(pmp_hi), .any_locked(pmp_any_locked), .addr(paddr), .use_lo(bmask[3:0] != 4'd0), .use_hi(bmask[7:4] != 4'd0),
                      .acc(acc_read_perm ? 2'd0 : 2'd1), .priv(priv_eff), .ok(pmp_ok));
    logic cacheable, pma_ok;
    supernova_pma #(.N(PMA_N), .BASE(PMA_BASE), .SIZE(PMA_SIZE), .ATTR(PMA_ATTR)) u_pma (
        .addr(paddr), .ok(pma_ok), .cacheable(cacheable), .exec()
    );

    // ---------------------------------------------------------------------
    // Lookup na D-Cache
    // ---------------------------------------------------------------------
    logic [5:0]  idx;
    logic [2:0]  wsel;
    logic        dc_hit;
    logic [63:0] dc_word;
    assign idx  = cur_vaddr[11:6];
    assign wsel = cur_vaddr[5:3];

    always_comb begin
        dc_hit     = 1'b0;
        dc_word    = '0;
        for (int w = 0; w < WAYS; w++) begin
            if (dc_valid[idx][w] && dc_tag[idx][w] == paddr[55:12]) begin
                dc_hit     = 1'b1;
                dc_word    = dc_data[idx][w][wsel];
            end
        end
    end

    // ---------------------------------------------------------------------
    // Dados de escrita / alinhamento de leitura
    // ---------------------------------------------------------------------
    logic [7:0]  bmask;
    logic [63:0] st_data;   // dado posicionado no doubleword
    always_comb begin
        bmask = ph ? full_mask[15:8] : full_mask[7:0];
    end

    function automatic logic [63:0] load_extend(input logic [63:0] dw, input logic [2:0] off,
                                                input logic [2:0] sz, input logic fp);
        logic [63:0] s;
        s = dw >> {off, 3'b000};
        if (fp) begin
            return (sz[1:0] == 2'b10) ? {32'hFFFF_FFFF, s[31:0]} : s;
        end
        case (sz)
            3'b000:  return {{56{s[7]}},  s[7:0]};
            3'b001:  return {{48{s[15]}}, s[15:0]};
            3'b010:  return {{32{s[31]}}, s[31:0]};
            3'b100:  return {56'b0, s[7:0]};
            3'b101:  return {48'b0, s[15:0]};
            3'b110:  return {32'b0, s[31:0]};
            default: return s;
        endcase
    endfunction

    // AMO/LR/SC: executados na interconexão; valor antigo vem da resposta
    logic [63:0] at_data;            // doubleword retornado pela interconexão
    logic        at_issued;
    logic [63:0] amo_old, amo_src, amo_res;
    logic        amo_w;
    assign amo_w   = (req_size[1:0] == 2'b10);
    assign amo_old = amo_w ? {{32{at_data[{req_vaddr[2], 5'b11111}]}}, at_data[req_vaddr[2]*32 +: 32]} : at_data;
    assign amo_src = amo_w ? {{32{req_wdata[31]}}, req_wdata[31:0]} : req_wdata;
    assign amo_res = amo_compute(req_amo_op, amo_old, amo_src);

    always_comb begin
        if (req_fu == FU_AMO)
            st_data = amo_w ? {req_wdata[31:0], req_wdata[31:0]} : req_wdata;
        else
            st_data = ph ? 64'({64'b0, req_wdata} >> {(4'd8 - 4'(req_vaddr[2:0])), 3'b000})
                         : (req_wdata << {req_vaddr[2:0], 3'b000});
    end

    // ---------------------------------------------------------------------
    // Busca na SQ (loads): store mais novo, mais antigo que o load, que se
    // sobrepõe aos bytes lidos
    // ---------------------------------------------------------------------
    logic        fwd_hit, fwd_conflict;
    logic [63:0] fwd_data;
    always_comb begin
        logic [SQW:0] n_old;
        logic         found;
        logic [SQW-1:0] fe;
        n_old = req_sq - q_head;
        found = 1'b0;
        fe    = '0;
        fwd_conflict = 1'b0;
        for (int k = 0; k < SQ_N; k++) begin
            logic [SQW-1:0] e;
            e = SQW'(q_head) + SQW'(k);
            if ((SQW+1)'(k) < n_old) begin
                if (!sq_av[e]) fwd_conflict = 1'b1;   // não deveria ocorrer (emissão espera)
                else if (!sq_skip[e] && sq_pa[e] == paddr[55:3] && (sq_mask[e] & bmask) != 8'd0) begin
                    found = 1'b1;
                    fe    = e;
                end
            end
        end
        fwd_hit  = found && ((sq_mask[fe] & bmask) == bmask) && !sq_unc[fe];
        if (found && !fwd_hit) fwd_conflict = 1'b1;
        fwd_data = sq_data[fe];
    end

    logic [63:0] ld_dw;    // doubleword lido (forwarding da SQ ou D-Cache)
    assign ld_dw = fwd_hit ? fwd_data : dc_word;

    // dado de load: combina as duas fases quando o acesso cruza doubleword
    function automatic logic [63:0] load_result(input logic [63:0] dw);
        logic [127:0] w;
        if (xdw && ph) begin
            w = {dw, ld_lo} >> {req_vaddr[2:0], 3'b000};
            return load_extend(w[63:0], 3'd0, req_size, req_fp);
        end
        return load_extend(dw, req_vaddr[2:0], req_size, req_fp);
    endfunction

    // ---------------------------------------------------------------------
    // Triggers de load/store (semântica do Spike)
    // ---------------------------------------------------------------------
    logic        any_ld_trig, any_st_trig;
    logic [63:0] len_mask, st_val, ld_raw_c, ld_raw_u, amo_raw;
    trig_res_t   tr_la, tr_s, tr_ldc, tr_ldu, tr_amo_ld, tr_amo_st;
    always_comb begin
        logic [127:0] w;
        any_ld_trig = 1'b0; any_st_trig = 1'b0;
        for (int i = 0; i < NTRIG; i++) begin
            if (trig[i].valid && trig[i].ld) any_ld_trig = 1'b1;
            if (trig[i].valid && trig[i].st) any_st_trig = 1'b1;
        end
        len_mask = (nbytes == 4'd8) ? '1 : ((64'd1 << {nbytes, 3'b000}) - 64'd1);
        st_val   = req_wdata & len_mask;
        // dado bruto (não estendido) lido, para comparação de valor
        w        = (xdw && ph) ? {ld_dw, ld_lo} : {64'b0, ld_dw};
        ld_raw_c = 64'(w >> {req_vaddr[2:0], 3'b000}) & len_mask;
        w        = (xdw && ph) ? {uc_data, ld_lo} : {64'b0, uc_data};
        ld_raw_u = 64'(w >> {req_vaddr[2:0], 3'b000}) & len_mask;
        amo_raw  = amo_w ? {32'b0, amo_old[31:0]} : amo_old;   // valor lido (LR/AMO)
        tr_la = '0; tr_s = '0; tr_ldc = '0; tr_ldu = '0; tr_amo_ld = '0; tr_amo_st = '0;
        if (any_ld_trig) begin
            tr_la     = trig_check(trig, 2'd1, req_vaddr, nbytes, 1'b0, 64'd0, priv, trig_mie, trig_sie, trig_deleg);
            tr_ldc    = trig_check(trig, 2'd1, req_vaddr, nbytes, 1'b1, ld_raw_c, priv, trig_mie, trig_sie, trig_deleg);
            tr_ldu    = trig_check(trig, 2'd1, req_vaddr, nbytes, 1'b1, ld_raw_u, priv, trig_mie, trig_sie, trig_deleg);
            tr_amo_ld = trig_check(trig, 2'd1, req_vaddr, nbytes, 1'b1, amo_raw, priv, trig_mie, trig_sie, trig_deleg);
        end
        if (any_st_trig) begin
            tr_s      = trig_check(trig, 2'd2, req_vaddr, nbytes, 1'b1, st_val, priv, trig_mie, trig_sie, trig_deleg);
            tr_amo_st = trig_check(trig, 2'd2, req_vaddr, nbytes, 1'b1,
                                   amo_w ? {32'b0, amo_res[31:0]} : amo_res, priv, trig_mie, trig_sie, trig_deleg);
        end
    end


    // =====================================================================
    // Lógica principal (combinacional) para o estado IDLE
    // =====================================================================
    logic        uc_data_valid;     // dado de leitura não-cacheável disponível
    logic [63:0] uc_data;
    logic        uc_error;

    logic do_sq_write;              // store executado: grava a entrada da SQ
    logic do_direct_push;           // store que cruza doubleword: direto no SB
    logic go_atom;
    logic go_ptw, go_refill, go_unc;
    logic ph_adv;                   // fase 0 concluída, avança para fase 1
    logic [63:0] ph_lo_val;
    logic direct_full;              // SB cheio para o push direto

    always_comb begin
        done       = 1'b0;
        result     = '0;
        exc        = 1'b0;
        exc_cause  = '0;
        exc_tval   = (ph && xdw_page) ? cur_vaddr : req_vaddr;
        replay     = 1'b0;
        replay_sq  = 1'b0;
        ph_adv     = 1'b0;
        ph_lo_val  = '0;
        bp_after   = 1'b0;
        trig_hit   = '0;
        do_sq_write    = 1'b0;
        do_direct_push = 1'b0;
        go_atom    = 1'b0;
        go_ptw     = 1'b0;
        go_refill  = 1'b0;
        go_unc     = 1'b0;
        inval_dtlb = 1'b0;

        if (req_valid && !kill && !orphan) begin
            if (state == L_ATOM) begin
                if (at_issued) begin
                    done = 1'b1;
                    if (uc_error) begin
                        exc = 1'b1;
                        exc_cause = is_lr ? EXC_LOAD_ACCESS_FAULT : EXC_STORE_ACCESS_FAULT;
                    end else if (is_sc) begin
                        result   = {63'b0, at_data[0]};
                        // trigger de store em SC só é avaliado após o sucesso (aproximação)
                        bp_after = !at_data[0] && tr_s.fire;
                        trig_hit = at_data[0] ? '0 : tr_s.hit;
                    end else if (is_lr) begin
                        result   = load_extend(at_data, req_vaddr[2:0], req_size, 1'b0);
                        bp_after = (tr_la.fire && tr_la.after) || (!tr_la.fire && tr_amo_ld.fire);
                        trig_hit = tr_la.hit | (tr_la.fire ? '0 : tr_amo_ld.hit);
                    end else begin
                        logic pend;
                        result = amo_old;
                        pend   = (tr_la.fire && tr_la.after) || (!tr_la.fire && tr_amo_ld.fire);
                        // triggers de dado em AMO: o acesso já ocorreu (aproximação: "após")
                        bp_after = pend || tr_amo_st.fire;
                        trig_hit = tr_la.hit | (tr_la.fire ? '0 : (tr_amo_ld.hit | tr_amo_st.hit));
                    end
                end
            end else if (state == L_UNC) begin
                if (uc_data_valid) begin
                    if (uc_error) begin
                        done = 1'b1; exc = 1'b1; exc_cause = EXC_LOAD_ACCESS_FAULT;
                    end else if (xdw && !ph) begin
                        ph_adv = 1'b1; ph_lo_val = uc_data;
                    end else begin
                        done = 1'b1;
                        result = load_result(uc_data);
                        bp_after = (tr_la.fire && tr_la.after) || (!tr_la.fire && tr_ldu.fire);
                        trig_hit = tr_la.hit | (tr_la.fire ? '0 : tr_ldu.hit);
                    end
                end
            end else if (state == L_PTW_WAIT) begin
                if (ptw_resp_valid && ptw_resp_for_d &&
                    (ptw_resp_page_fault || ptw_resp_access_fault)) begin
                    done = 1'b1; exc = 1'b1;
                    if (ptw_resp_page_fault)
                        exc_cause = acc_read_perm ? EXC_LOAD_PAGE_FAULT : EXC_STORE_PAGE_FAULT;
                    else
                        exc_cause = acc_read_perm ? EXC_LOAD_ACCESS_FAULT : EXC_STORE_ACCESS_FAULT;
                end
            end else if (state == L_REFILL) begin
                if (dmem_ack && dmem_error) begin
                    done = 1'b1; exc = 1'b1;
                    exc_cause = acc_read_perm ? EXC_LOAD_ACCESS_FAULT : EXC_STORE_ACCESS_FAULT;
                end
            end else if (state == L_IDLE) begin
                if (!ph && (is_load || is_lr) && tr_la.fire && !tr_la.after) begin
                    done = 1'b1; exc = 1'b1; exc_cause = EXC_BREAKPOINT; trig_hit = tr_la.hit;
                end else if (!ph && is_store && tr_s.fire && !tr_s.after) begin
                    done = 1'b1; exc = 1'b1; exc_cause = EXC_BREAKPOINT; trig_hit = tr_s.hit;
                end else if (misaligned && req_fu == FU_AMO) begin
                    // AMO/LR/SC desalinhados: access fault (Zicclsm sem Zama16b)
                    done = 1'b1; exc = 1'b1;
                    exc_cause = is_lr ? EXC_LOAD_ACCESS_FAULT : EXC_STORE_ACCESS_FAULT;
                end else if (!ph && xdw && !head_ok) begin
                    // cruza doubleword: só na cabeça do ROB, com a SQ drenada
                    done = 1'b1; replay = 1'b1; replay_sq = side_ok;
                end else if (vm && noncanon) begin
                    done = 1'b1; exc = 1'b1;
                    exc_cause = acc_read_perm ? EXC_LOAD_PAGE_FAULT : EXC_STORE_PAGE_FAULT;
                end else if (vm && !dtlb_hit) begin
                    go_ptw = 1'b1;
                end else if (vm && perm_fault) begin
                    done = 1'b1; exc = 1'b1; inval_dtlb = 1'b1;
                    exc_cause = acc_read_perm ? EXC_LOAD_PAGE_FAULT : EXC_STORE_PAGE_FAULT;
                end else if (!pma_ok || !pmp_ok) begin
                    // endereço físico inexistente: access fault precisa
                    done = 1'b1; exc = 1'b1;
                    exc_cause = acc_read_perm ? EXC_LOAD_ACCESS_FAULT : EXC_STORE_ACCESS_FAULT;
                end else if (is_store) begin
                    // ---------------- store ----------------
                    if (!xdw) begin
                        do_sq_write = 1'b1;
                        done = 1'b1;
                        bp_after = tr_s.fire && tr_s.after; trig_hit = tr_s.hit;
                    end else if (!direct_full) begin
                        do_direct_push = 1'b1;
                        if (!ph) ph_adv = 1'b1;
                        else begin
                            do_sq_write = 1'b1;
                            done = 1'b1;
                            bp_after = tr_s.fire && tr_s.after; trig_hit = tr_s.hit;
                        end
                    end
                end else if (!cacheable) begin
                    // ---------------- MMIO / não cacheável ----------------
                    if (is_load) begin
                        if (head_ok || ph) go_unc = 1'b1;
                        else begin done = 1'b1; replay = 1'b1; replay_sq = side_ok; end
                    end else begin
                        // AMO/LR/SC em região não cacheável: access fault
                        done = 1'b1; exc = 1'b1;
                        exc_cause = is_lr ? EXC_LOAD_ACCESS_FAULT : EXC_STORE_ACCESS_FAULT;
                    end
                end else begin
                    // ---------------- cacheável ----------------
                    if (is_load) begin
                        if (!xdw && fwd_conflict) begin
                            done = 1'b1; replay = 1'b1; replay_sq = 1'b1;
                        end else if ((!xdw && fwd_hit) || dc_hit) begin
                            if (xdw && !ph) begin
                                ph_adv = 1'b1; ph_lo_val = dc_word;
                            end else begin
                                done   = 1'b1;
                                result = load_result(ld_dw);
                                bp_after = (tr_la.fire && tr_la.after) || (!tr_la.fire && tr_ldc.fire);
                                trig_hit = tr_la.hit | (tr_la.fire ? '0 : tr_ldc.hit);
                            end
                        end else begin
                            go_refill = 1'b1;
                        end
                    end else if (!head_ok) begin
                        done = 1'b1; replay = 1'b1; replay_sq = side_ok;
                    end else if (is_lr) begin
                        go_atom = 1'b1;
                    end else if (is_amo_rmw && tr_la.fire && !tr_la.after) begin
                        done = 1'b1; exc = 1'b1; exc_cause = EXC_BREAKPOINT; trig_hit = tr_la.hit;
                    end else begin
                        go_atom = 1'b1;
                    end
                end
            end
        end
    end

    assign side_effect = done && !exc && !replay &&
                         ((is_store && xdw) || is_sc || is_amo_rmw || (state == L_UNC));
    assign mmio        = done && !exc && (state == L_UNC);
    assign side_inflight = (state == L_UNC) || (state == L_ATOM) || (ph && is_store && req_valid);

    // =====================================================================
    // Interface PTW
    // =====================================================================
    assign ptw_req = (state == L_PTW_REQ) && req_valid && !kill;
    assign ptw_vpn = cur_vaddr[38:12];

    // =====================================================================
    // Drenagem da SQ -> SB (+ escrita na D-Cache em hit)
    // =====================================================================
    // A drenagem fica bloqueada enquanto a FSM usa a porta dmem ou espera o
    // SB esvaziar (refill, MMIO, atômicos).
    logic           drain_ok, drain_go, drain_skip;
    logic [SQW-1:0] dh;
    assign dh       = SQW'(q_head);
    assign drain_ok = !sq_drained && sq_av[dh] &&
                      (state == L_IDLE || state == L_PTW_REQ || state == L_PTW_WAIT);
    assign drain_skip = drain_ok && sq_skip[dh];

    // fonte do push no SB: drenagem da SQ ou store direto (exclusivos: o store
    // direto exige a SQ drenada)
    logic         push_v, push_unc, push_full;
    logic [55:0]  push_pa;       // endereço do doubleword
    logic [7:0]   push_mask;
    logic [63:0]  push_data;
    always_comb begin
        if (do_direct_push) begin
            push_v    = 1'b1;
            push_pa   = {paddr[55:3], 3'b000};
            push_mask = bmask;
            push_data = st_data;
            push_unc  = !cacheable;
        end else begin
            push_v    = drain_ok && !drain_skip;
            push_pa   = {sq_pa[dh], 3'b000};
            push_mask = sq_mask[dh];
            push_data = sq_data[dh];
            push_unc  = sq_unc[dh];
        end
    end

    // fusão com entrada existente (exceto a cabeça, que está em escrita)
    logic           sb_merge;
    logic [SBW-1:0] sb_merge_idx;
    always_comb begin
        sb_merge     = 1'b0;
        sb_merge_idx = '0;
        for (int k = 1; k < SB_DEPTH; k++) begin
            logic [SBW-1:0] e;
            e = sb_head + SBW'(k);
            if ((SBW+1)'(k) < sb_count && !sb_unc[e] && sb_addr[e] == push_pa[55:6] && !push_unc) begin
                sb_merge     = 1'b1;
                sb_merge_idx = e;
            end
        end
        push_full = (sb_count == (SBW+1)'(SB_DEPTH)) && !sb_merge;
    end
    assign direct_full = push_full;
    assign drain_go    = drain_ok && (drain_skip || !push_full);
    assign sq_pop      = drain_go;

    // hit da D-Cache para o push (escrita do doubleword)
    logic       push_hit;
    logic [2:0] push_way;
    always_comb begin
        logic [5:0] pi;
        pi       = push_pa[11:6];
        push_hit = 1'b0;
        push_way = '0;
        for (int w = 0; w < WAYS; w++)
            if (dc_valid[pi][w] && dc_tag[pi][w] == push_pa[55:12]) begin
                push_hit = 1'b1;
                push_way = 3'(w);
            end
    end

    logic do_push;
    assign do_push = do_direct_push || (drain_go && !drain_skip);

    // =====================================================================
    // Interface dmem: store buffer tem prioridade; leituras só com SB vazio
    // =====================================================================
    logic sb_active;
    assign sb_active = !sb_empty;

    always_comb begin
        dmem_req      = 1'b0;
        dmem_we       = 1'b0;
        dmem_addr     = '0;
        dmem_wdata    = '0;
        dmem_wstrb    = '0;
        dmem_uncached = 1'b0;
        dmem_is_amo   = 1'b0;
        dmem_amo_op   = '0;
        if (sb_active) begin
            dmem_req      = 1'b1;
            dmem_we       = 1'b1;
            dmem_addr     = {sb_addr[sb_head], 6'b0};
            dmem_wdata    = sb_data[sb_head];
            dmem_wstrb    = sb_strb[sb_head];
            dmem_uncached = sb_unc[sb_head];
        end else if (state == L_REFILL) begin
            dmem_req      = 1'b1;
            dmem_addr     = {refill_paddr_q[55:6], 6'b0};
            dmem_wstrb    = '1;
        end else if (state == L_ATOM && !at_issued) begin
            dmem_req      = 1'b1;
            dmem_is_amo   = 1'b1;
            dmem_amo_op   = req_amo_op;
            dmem_addr     = {atom_paddr_q[55:3], 3'b000};
            dmem_wdata    = {8{st_data}};
            dmem_wstrb    = 64'(atom_mask_q) << {atom_paddr_q[5:3], 3'b000};
        end else if (state == L_UNC && !uc_issued) begin
            dmem_req      = 1'b1;
            dmem_uncached = 1'b1;
            dmem_addr     = {unc_paddr_q[55:3], 3'b000};
            dmem_wstrb    = 64'(unc_mask_q) << {unc_paddr_q[5:3], 3'b000};
        end
    end


    assign uc_data_valid = (state == L_UNC) && uc_issued;

    // =====================================================================
    // Sequencial
    // =====================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= L_IDLE;
            sb_head        <= '0;
            sb_tail        <= '0;
            sb_count       <= '0;
            q_head         <= '0;
            q_cptr         <= '0;
            q_tail         <= '0;
            atom_paddr_q   <= '0;
            atom_mask_q    <= '0;
            at_issued      <= 1'b0;
            at_data        <= '0;
            atom_q         <= 1'b0;
            refill_paddr_q <= '0;
            unc_paddr_q    <= '0;
            unc_mask_q     <= '0;
            uc_issued      <= 1'b0;
            uc_data        <= '0;
            uc_error       <= 1'b0;
            orphan         <= 1'b0;
            ph             <= 1'b0;
            ld_lo          <= '0;
            for (int s = 0; s < SETS; s++) begin
                dc_valid[s]  <= '0;
                dc_victim[s] <= '0;
            end
            for (int i = 0; i < SQ_N; i++) begin
                sq_av[i]   <= 1'b0;
                sq_skip[i] <= 1'b0;
            end
        end else begin
            // ---------------- store queue ----------------
            begin
                logic [SQW:0] ncptr;
                ncptr = q_cptr + (SQW+1)'(sq_commit_n);
                q_cptr <= ncptr;
                if (sq_flush) begin
                    q_tail <= ncptr;
                end else if (sq_rollback) begin
                    q_tail <= sq_rollback_tail;
                end else begin
                    for (int k = 0; k < DEC_W; k++)
                        if (3'(k) < sq_alloc_n) begin
                            sq_av[SQW'(q_tail) + SQW'(k)]   <= 1'b0;
                            sq_skip[SQW'(q_tail) + SQW'(k)] <= 1'b0;
                        end
                    q_tail <= q_tail + (SQW+1)'(sq_alloc_n);
                end
                if (drain_go) q_head <= q_head + 1'b1;
                if (do_sq_write) begin
                    logic [SQW-1:0] e;
                    e = SQW'(req_sq);
                    sq_av[e]   <= 1'b1;
                    sq_skip[e] <= xdw;
                    sq_unc[e]  <= !cacheable;
                    sq_pa[e]   <= paddr[55:3];
                    sq_mask[e] <= bmask;
                    sq_data[e] <= st_data;
                end
            end

            // ---------------- store buffer ----------------
            begin
                logic pop, push;
                pop  = sb_active && dmem_ack;
                push = do_push && !sb_merge;
                if (do_push && sb_merge) begin
                    for (int b = 0; b < 8; b++)
                        if (push_mask[b]) begin
                            sb_data[sb_merge_idx][{push_pa[5:3], 3'(b)}*8 +: 8] <= push_data[b*8 +: 8];
                            sb_strb[sb_merge_idx][{push_pa[5:3], 3'(b)}] <= 1'b1;
                        end
                end
                if (push) begin
                    sb_addr[sb_tail] <= push_pa[55:6];
                    sb_data[sb_tail] <= {8{push_data}};
                    sb_strb[sb_tail] <= 64'(push_mask) << {push_pa[5:3], 3'b000};
                    sb_unc[sb_tail]  <= push_unc;
                    sb_tail <= sb_tail + 1'b1;
                end
                if (pop) sb_head <= sb_head + 1'b1;
                sb_count <= sb_count + (SBW+1)'(push) - (SBW+1)'(pop);
            end

            // ---------------- fases de acesso desalinhado ----------------
            if (kill || done || !req_valid) ph <= 1'b0;
            else if (ph_adv) begin
                ph    <= 1'b1;
                ld_lo <= ph_lo_val;
            end

            // invalidação por escrita de outro agente (coerência das L1D write-through)
            if (snoop_inv_valid) begin
                for (int w = 0; w < WAYS; w++)
                    if (dc_tag[snoop_inv_line[5:0]][w] == snoop_inv_line[49:6])
                        dc_valid[snoop_inv_line[5:0]][w] <= 1'b0;
            end

            // ---------------- escrita na cache (store drenado / direto) ----------------
            if (do_push && push_hit && !push_unc) begin
                for (int b = 0; b < 8; b++)
                    if (push_mask[b]) dc_data[push_pa[11:6]][push_way][push_pa[5:3]][b*8 +: 8] <= push_data[b*8 +: 8];
            end

            // ---------------- FSM ----------------
            if (kill && (state == L_PTW_WAIT || state == L_REFILL || state == L_UNC || state == L_ATOM))
                orphan <= 1'b1;
            if (state == L_IDLE)
                orphan <= 1'b0;

            case (state)
                L_IDLE: begin
                    if (go_ptw)         state <= L_PTW_REQ;
                    else if (go_refill) begin
                        state          <= L_DRAIN_REFILL;
                        refill_paddr_q <= paddr;
                    end else if (go_atom) begin
                        state        <= L_DRAIN_UNC;
                        atom_q       <= 1'b1;
                        unc_paddr_q  <= paddr;
                        unc_mask_q   <= bmask;
                        atom_paddr_q <= paddr;
                        atom_mask_q  <= bmask;
                    end else if (go_unc) begin
                        state       <= L_DRAIN_UNC;
                        atom_q      <= 1'b0;
                        unc_paddr_q <= paddr;
                        unc_mask_q  <= bmask;
                    end
                end
                L_PTW_REQ: begin
                    if (kill || !req_valid) state <= L_IDLE;
                    else if (ptw_gnt)       state <= L_PTW_WAIT;
                end
                L_PTW_WAIT: begin
                    // walk sempre termina; resultado é inserido na DTLB
                    if (ptw_resp_valid && ptw_resp_for_d) state <= L_IDLE;
                end
                L_DRAIN_REFILL: begin
                    if (kill) state <= L_IDLE;
                    else if (sb_empty) state <= L_REFILL;
                end
                L_REFILL: begin
                    if (dmem_ack && !sb_active) begin
                        if (!dmem_error) begin
                            logic [5:0] ri;
                            ri = refill_paddr_q[11:6];
                            dc_valid[ri][dc_victim[ri]] <= 1'b1;
                            dc_tag[ri][dc_victim[ri]]   <= refill_paddr_q[55:12];
                            for (int k = 0; k < 8; k++)
                                dc_data[ri][dc_victim[ri]][k] <= dmem_rdata[k*64 +: 64];
                            dc_victim[ri] <= dc_victim[ri] + 1'b1;
                        end
                        state <= L_IDLE;
                    end
                end
                L_DRAIN_UNC: begin
                    if (kill) state <= L_IDLE;
                    else if (sb_empty) begin
                        state     <= atom_q ? L_ATOM : L_UNC;
                        uc_issued <= 1'b0;
                        at_issued <= 1'b0;
                    end
                end
                L_ATOM: begin
                    if (!at_issued) begin
                        if (dmem_ack && !sb_active) begin
                            at_issued <= 1'b1;
                            at_data   <= dmem_rdata[atom_paddr_q[5:3]*64 +: 64];
                            uc_error  <= dmem_error;
                        end
                    end else begin
                        state     <= L_IDLE;
                        at_issued <= 1'b0;
                    end
                end
                L_UNC: begin
                    if (!uc_issued) begin
                        if (dmem_ack) begin
                            uc_issued <= 1'b1;
                            uc_data   <= dmem_rdata[unc_paddr_q[5:3]*64 +: 64];
                            uc_error  <= dmem_error;
                        end
                    end else begin
                        // resultado entregue neste ciclo (done) ou descartado
                        state     <= L_IDLE;
                        uc_issued <= 1'b0;
                    end
                end
                default: state <= L_IDLE;
            endcase

        end
    end

endmodule
