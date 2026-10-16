`timescale 1ns/1ps
`default_nettype none

import supernova_pkg::*;

/**
 * @module supernova_rename
 * @brief Renomeação de registradores do Supernova (até DEC_W uops por ciclo).
 *
 * - PRF unificado: registradores arquiteturais 0..31 (x) e 32..63 (f) são
 *   mapeados em NPREG registradores físicos. x0 é fixo em p0 (zero, sempre
 *   pronto) e nunca é realocado.
 * - Free list em bit-vector; RAT especulativa (rename) e RAT efetivada
 *   (commit), com a free list efetivada correspondente para flush total.
 * - Checkpoints por desvio (fila circular, liberados no commit em ordem):
 *   cópia da RAT após o desvio + lista dos registradores alocados depois dele.
 *   Erro de predição: RAT <- cópia, free |= alocados depois do desvio.
 * - Tabela de prontos (busy table) atualizada pelas portas de wakeup.
 */
module supernova_rename (
    input  wire                         clk,
    input  wire                         rst_n,

    // ---------------- grupo em renomeação ----------------
    input  wire  [DEC_W-1:0]            in_v,
    input  wire  [DEC_W-1:0]            in_rd_en,
    input  wire  [DEC_W-1:0][5:0]       in_rd,      // arquitetural {fp, idx}
    input  wire  [DEC_W-1:0][5:0]       in_rs1,     // fontes desabilitadas: 0
    input  wire  [DEC_W-1:0][5:0]       in_rs2,
    input  wire  [DEC_W-1:0][5:0]       in_rs3,
    input  wire  [DEC_W-1:0]            in_ck,      // cria checkpoint (desvio)
    input  wire                         fire,       // grupo despachado neste ciclo

    output preg_t [DEC_W-1:0]           out_pd,
    output preg_t [DEC_W-1:0]           out_pold,
    output preg_t [DEC_W-1:0]           out_ps1,
    output preg_t [DEC_W-1:0]           out_ps2,
    output preg_t [DEC_W-1:0]           out_ps3,
    output logic  [DEC_W-1:0]           out_r1,     // fonte pronta
    output logic  [DEC_W-1:0]           out_r2,
    output logic  [DEC_W-1:0]           out_r3,
    output logic  [DEC_W-1:0][CKW-1:0]  out_ck,
    output logic  [PW:0]                free_cnt,
    output logic  [CKW:0]               ck_free_cnt,

    // ---------------- wakeup ----------------
    input  wire  [NWK-1:0]              wk_v,
    input  preg_t [NWK-1:0]             wk_p,

    // ---------------- commit ----------------
    input  wire  [COMMIT_W-1:0]         cm_rd_en,
    input  wire  [COMMIT_W-1:0][5:0]    cm_rd,
    input  preg_t [COMMIT_W-1:0]        cm_pd,
    input  preg_t [COMMIT_W-1:0]        cm_pold,
    input  wire  [2:0]                  cm_ck_n,    // checkpoints liberados

    // ---------------- recuperação ----------------
    input  wire                         br_recover,
    input  wire  [CKW-1:0]              br_ck,
    input  wire                         flush_all
);
    // =====================================================================
    // Estado
    // =====================================================================
    preg_t             rat   [NARCH];
    preg_t             crat  [NARCH];
    logic [NPREG-1:0]  free_v, cfree_v;
    logic [NPREG-1:0]  ready_v;

    preg_t             ck_rat   [NCK][NARCH];
    logic [NPREG-1:0]  ck_alloc [NCK];
    logic [CKW:0]      ck_head, ck_tail;     // com bit de volta

    assign ck_free_cnt = (CKW+1)'(NCK) - (ck_tail - ck_head);

    // =====================================================================
    // Alocação: até DEC_W registradores livres (menores índices)
    // =====================================================================
    preg_t [DEC_W-1:0] fl_pick;
    always_comb begin
        logic [NPREG-1:0] f;
        f = free_v;
        for (int k = 0; k < DEC_W; k++) begin
            fl_pick[k] = '0;
            for (int p = NPREG - 1; p >= 1; p--)
                if (f[p]) fl_pick[k] = PW'(p);
            f[fl_pick[k]] = 1'b0;
        end
    end

    always_comb begin
        free_cnt = '0;
        for (int p = 1; p < NPREG; p++) free_cnt = free_cnt + (PW+1)'(free_v[p]);
    end

    // wakeup no mesmo ciclo
    function automatic logic woken(input preg_t p, input logic [NWK-1:0] v, input preg_t [NWK-1:0] t);
        for (int i = 0; i < NWK; i++) if (v[i] && t[i] == p) return 1'b1;
        return 1'b0;
    endfunction

    // =====================================================================
    // Renomeação do grupo (dependências internas resolvidas em ordem)
    // =====================================================================
    preg_t [DEC_W-1:0] pd_slot;      // registrador alocado por slot
    always_comb begin
        int n;
        n = 0;
        for (int k = 0; k < DEC_W; k++) begin
            pd_slot[k] = '0;
            if (in_v[k] && in_rd_en[k]) begin
                pd_slot[k] = fl_pick[n];
                n++;
            end
        end
    end

    always_comb begin
        for (int k = 0; k < DEC_W; k++) begin
            preg_t p1, p2, p3, po;
            logic  r1, r2, r3;
            p1 = rat[in_rs1[k]]; p2 = rat[in_rs2[k]]; p3 = rat[in_rs3[k]]; po = rat[in_rd[k]];
            r1 = ready_v[p1] || woken(p1, wk_v, wk_p);
            r2 = ready_v[p2] || woken(p2, wk_v, wk_p);
            r3 = ready_v[p3] || woken(p3, wk_v, wk_p);
            for (int j = 0; j < k; j++) begin
                if (in_v[j] && in_rd_en[j]) begin
                    if (in_rd[j] == in_rs1[k]) begin p1 = pd_slot[j]; r1 = 1'b0; end
                    if (in_rd[j] == in_rs2[k]) begin p2 = pd_slot[j]; r2 = 1'b0; end
                    if (in_rd[j] == in_rs3[k]) begin p3 = pd_slot[j]; r3 = 1'b0; end
                    if (in_rd[j] == in_rd[k])  po = pd_slot[j];
                end
            end
            out_ps1[k] = p1; out_ps2[k] = p2; out_ps3[k] = p3;
            out_r1[k]  = r1; out_r2[k]  = r2; out_r3[k]  = r3;
            out_pold[k] = po;
            out_pd[k]   = pd_slot[k];
        end
    end

    // índices de checkpoint por slot
    always_comb begin
        logic [CKW:0] t;
        t = ck_tail;
        for (int k = 0; k < DEC_W; k++) begin
            out_ck[k] = CKW'(t);
            if (in_v[k] && in_ck[k]) t = t + 1'b1;
        end
    end

    // =====================================================================
    // Sequencial
    // =====================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int a = 0; a < NARCH; a++) begin
                rat[a]  <= PW'(a);
                crat[a] <= PW'(a);
            end
            free_v  <= {{(NPREG-NARCH){1'b1}}, {NARCH{1'b0}}};
            cfree_v <= {{(NPREG-NARCH){1'b1}}, {NARCH{1'b0}}};
            ready_v <= '1;
            ck_head <= '0;
            ck_tail <= '0;
        end else begin
            logic [NPREG-1:0] nfree, ncfree;
            nfree  = free_v;
            ncfree = cfree_v;

            // ---------------- commit ----------------
            for (int k = 0; k < COMMIT_W; k++) begin
                if (cm_rd_en[k]) begin
                    crat[cm_rd[k]] <= cm_pd[k];
                    ncfree[cm_pd[k]]   = 1'b0;
                    ncfree[cm_pold[k]] = 1'b1;
                    nfree[cm_pold[k]]  = 1'b1;
                end
            end
            // a RAT efetivada considera commits do mesmo ciclo em ordem
            for (int k = 0; k < COMMIT_W; k++)
                for (int j = k + 1; j < COMMIT_W; j++)
                    if (cm_rd_en[k] && cm_rd_en[j] && cm_rd[k] == cm_rd[j])
                        crat[cm_rd[k]] <= cm_pd[j];
            ck_head <= ck_head + (CKW+1)'(cm_ck_n);

            // ---------------- wakeup ----------------
            for (int i = 0; i < NWK; i++) if (wk_v[i]) ready_v[wk_p[i]] <= 1'b1;

            if (flush_all) begin
                // RAT <- RAT efetivada (incluindo commits deste ciclo)
                for (int a = 0; a < NARCH; a++) rat[a] <= crat[a];
                for (int k = 0; k < COMMIT_W; k++)
                    if (cm_rd_en[k]) rat[cm_rd[k]] <= cm_pd[k];
                for (int k = 0; k < COMMIT_W; k++)
                    for (int j = k + 1; j < COMMIT_W; j++)
                        if (cm_rd_en[k] && cm_rd_en[j] && cm_rd[k] == cm_rd[j])
                            rat[cm_rd[k]] <= cm_pd[j];
                free_v  <= ncfree;
                ck_tail <= ck_head + (CKW+1)'(cm_ck_n);
                ready_v <= '1;
            end else if (br_recover) begin
                for (int a = 0; a < NARCH; a++) rat[a] <= ck_rat[br_ck][a];
                free_v  <= nfree | ck_alloc[br_ck];
                // posição absoluta do checkpoint (entre head e tail) + 1
                ck_tail <= ck_head + (CKW+1)'(CKW'(br_ck - CKW'(ck_head))) + 1'b1;
            end else begin
                // ---------------- renomeação ----------------
                if (fire) begin
                    preg_t cur [NARCH];
                    logic [NPREG-1:0] grp_alloc;
                    for (int a = 0; a < NARCH; a++) cur[a] = rat[a];
                    for (int k = 0; k < DEC_W; k++) begin
                        if (in_v[k] && in_rd_en[k]) begin
                            cur[in_rd[k]] = pd_slot[k];
                            nfree[pd_slot[k]] = 1'b0;
                            ready_v[pd_slot[k]] <= 1'b0;
                        end
                        if (in_v[k] && in_ck[k]) begin
                            for (int a = 0; a < NARCH; a++) ck_rat[out_ck[k]][a] <= cur[a];
                        end
                    end
                    for (int a = 0; a < NARCH; a++) rat[a] <= cur[a];

                    // listas de alocação: checkpoints existentes recebem todo o
                    // grupo; os novos, os slots posteriores ao desvio
                    grp_alloc = '0;
                    for (int k = 0; k < DEC_W; k++)
                        if (in_v[k] && in_rd_en[k]) grp_alloc[pd_slot[k]] = 1'b1;
                    for (int c = 0; c < NCK; c++) ck_alloc[c] <= ck_alloc[c] | grp_alloc;
                    for (int k = 0; k < DEC_W; k++) begin
                        if (in_v[k] && in_ck[k]) begin
                            logic [NPREG-1:0] later;
                            later = '0;
                            for (int j = k + 1; j < DEC_W; j++)
                                if (in_v[j] && in_rd_en[j]) later[pd_slot[j]] = 1'b1;
                            ck_alloc[out_ck[k]] <= later;
                        end
                    end
                    begin
                        logic [CKW:0] t;
                        t = ck_tail;
                        for (int k = 0; k < DEC_W; k++) if (in_v[k] && in_ck[k]) t = t + 1'b1;
                        ck_tail <= t;
                    end
                end
                free_v <= nfree;
            end
            cfree_v <= ncfree;
        end
    end

endmodule
