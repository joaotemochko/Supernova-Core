`timescale 1ns/1ps
`default_nettype none

import supernova_pkg::*;

/**
 * @module supernova_iq
 * @brief Fila de emissão (reservation station) do Supernova.
 *
 * - Entradas não ordenadas; até DEC_W inserções por ciclo nas posições livres.
 * - Wakeup por comparação de tags físicas com as portas de wakeup.
 * - Seleção por porta (porta 0 primeiro): a uop pronta mais antiga (idade no
 *   ROB) cuja unidade funcional a porta aceita ('port_fu').
 * - Squash por idade (erro de predição) ou total.
 * - MEM (IS_MEM=1): a entrada permanece na fila até a LSU concluir ('done');
 *   em 'replay' volta a esperar: pela cabeça do ROB ou por um store sair da
 *   SQ. Loads só são emitidos quando todos os stores mais antigos já têm
 *   endereço conhecido.
 */
module supernova_iq #(
    parameter int N      = 16,
    parameter int NP     = 1,
    parameter bit IS_MEM = 1'b0
)(
    input  wire                         clk,
    input  wire                         rst_n,

    // inserção
    input  wire  [DEC_W-1:0]            in_v,
    input  exu_t [DEC_W-1:0]            in_u,
    input  wire  [DEC_W-1:0]            in_r1,
    input  wire  [DEC_W-1:0]            in_r2,
    input  wire  [DEC_W-1:0]            in_r3,
    output logic [$clog2(N):0]          free_cnt,

    // wakeup
    input  wire  [NWK-1:0]              wk_v,
    input  preg_t [NWK-1:0]             wk_p,

    // seleção
    input  wire  [NP-1:0][15:0]         port_fu,    // máscara de fu_t aceitos por porta
    output logic [NP-1:0]               out_v,
    output exu_t [NP-1:0]               out_u,
    output logic [NP-1:0][$clog2(N)-1:0] out_slot,

    // squash
    input  rob_idx_t                    rob_head,
    input  wire                         br_kill,
    input  rob_idx_t                    br_rob,
    input  wire                         flush_all,

    // retorno da LSU (IS_MEM)
    input  wire                         m_done,
    input  wire                         m_replay,
    input  wire                         m_replay_sq,
    input  wire  [$clog2(N)-1:0]        m_slot,
    input  wire  [SQW:0]                sq_head,
    input  wire  [SQW:0]                sq_unk_dist,
    input  wire                         sq_pop
);
    localparam int SW = $clog2(N);

    logic   [N-1:0] v, iss, r1, r2, r3, w_sq, w_head;
    exu_t   u [N];

    always_comb begin
        free_cnt = '0;
        for (int i = 0; i < N; i++) free_cnt = free_cnt + (SW+1)'(!v[i]);
    end

    // posições livres para as inserções (só as uops válidas consomem posições)
    logic [DEC_W-1:0][SW-1:0] ins_slot;
    always_comb begin
        logic [N-1:0] f;
        f = ~v;
        for (int k = 0; k < DEC_W; k++) begin
            ins_slot[k] = '0;
            for (int i = N - 1; i >= 0; i--) if (f[i]) ins_slot[k] = SW'(i);
            if (in_v[k]) f[ins_slot[k]] = 1'b0;
        end
    end

    // =====================================================================
    // Elegibilidade e seleção
    // =====================================================================
    logic [N-1:0] elig;
    always_comb begin
        for (int i = 0; i < N; i++) begin
            elig[i] = v[i] && !iss[i] && r1[i] && r2[i] && r3[i];
            if (IS_MEM) begin
                if (w_sq[i]) elig[i] = 1'b0;
                if (w_head[i] && u[i].rob != rob_head) elig[i] = 1'b0;
                if (u[i].fu == FU_LOAD && (u[i].sq - sq_head) > sq_unk_dist) elig[i] = 1'b0;
            end
        end
    end

    always_comb begin
        logic [N-1:0] taken;
        taken = '0;
        for (int p = 0; p < NP; p++) begin
            int       best;
            rob_idx_t best_age;
            best = -1;
            best_age = '0;
            for (int i = 0; i < N; i++) begin
                rob_idx_t a;
                a = rob_age(u[i].rob, rob_head);
                if (elig[i] && !taken[i] && port_fu[p][u[i].fu] && (best < 0 || a < best_age)) begin
                    best = i;
                    best_age = a;
                end
            end
            out_v[p]    = (best >= 0);
            out_slot[p] = SW'(best < 0 ? 0 : best);
            out_u[p]    = u[out_slot[p]];
            if (best >= 0) taken[best] = 1'b1;
        end
    end

    // =====================================================================
    // Sequencial
    // =====================================================================
    function automatic logic woken(input preg_t p, input logic [NWK-1:0] wv, input preg_t [NWK-1:0] wp);
        for (int i = 0; i < NWK; i++) if (wv[i] && wp[i] == p) return 1'b1;
        return 1'b0;
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v <= '0; iss <= '0; w_sq <= '0; w_head <= '0;
        end else begin
            // wakeup
            for (int i = 0; i < N; i++) begin
                if (woken(u[i].ps1, wk_v, wk_p)) r1[i] <= 1'b1;
                if (woken(u[i].ps2, wk_v, wk_p)) r2[i] <= 1'b1;
                if (woken(u[i].ps3, wk_v, wk_p)) r3[i] <= 1'b1;
                if (sq_pop) w_sq[i] <= 1'b0;
            end

            // emissão
            for (int p = 0; p < NP; p++) begin
                if (out_v[p]) begin
                    if (IS_MEM) iss[out_slot[p]] <= 1'b1;
                    else        v[out_slot[p]]   <= 1'b0;
                end
            end

            // retorno da LSU
            if (IS_MEM) begin
                if (m_done) begin
                    v[m_slot]   <= 1'b0;
                    iss[m_slot] <= 1'b0;
                end else if (m_replay) begin
                    iss[m_slot]    <= 1'b0;
                    w_sq[m_slot]   <= m_replay_sq && !sq_pop;
                    w_head[m_slot] <= !m_replay_sq;
                end
            end

            // inserção
            for (int k = 0; k < DEC_W; k++) begin
                if (in_v[k]) begin
                    v[ins_slot[k]]      <= 1'b1;
                    iss[ins_slot[k]]    <= 1'b0;
                    w_sq[ins_slot[k]]   <= 1'b0;
                    w_head[ins_slot[k]] <= 1'b0;
                    u[ins_slot[k]]      <= in_u[k];
                    r1[ins_slot[k]]     <= in_r1[k];
                    r2[ins_slot[k]]     <= in_r2[k];
                    r3[ins_slot[k]]     <= in_r3[k];
                end
            end

            // squash
            if (flush_all) begin
                v <= '0;
                iss <= '0;
            end else if (br_kill) begin
                for (int i = 0; i < N; i++)
                    if (rob_age(u[i].rob, rob_head) > rob_age(br_rob, rob_head)) begin
                        v[i]   <= 1'b0;
                        iss[i] <= 1'b0;
                    end
            end
        end
    end

endmodule
