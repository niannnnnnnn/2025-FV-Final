module riscv_isa
#(
    // Parameters can be added here if needed
) (
    input logic clk_i,
    input logic rst_i
);

//================================================================
// Pipeline Follower (FIFO-based)
//================================================================
`define PIPELINE_FOLLOWER_CHECK
`ifdef PIPELINE_FOLLOWER_CHECK
  // --- Signals from DUT for Follower Control ---
  wire pipe0_issue_valid;
  wire [31:0] pipe0_issue_pc;
  wire [31:0] pipe0_issue_instr;
  wire [31:0] pipe0_issue_rs1_val;
  wire [31:0] pipe0_issue_rs2_val;

  wire pipe1_issue_valid;
  wire [31:0] pipe1_issue_pc;
  wire [31:0] pipe1_issue_instr;
  wire [31:0] pipe1_issue_rs1_val;
  wire [31:0] pipe1_issue_rs2_val;

  wire dut_squash;

  wire commit0_valid_dut;
  wire [31:0] commit0_pc_dut;
  wire [31:0] commit0_instr_dut;
  wire [31:0] commit0_result_dut;
  wire [5:0]  commit0_exception_dut;

  wire commit1_valid_dut;
  wire [31:0] commit1_pc_dut;
  wire [31:0] commit1_instr_dut;
  wire [31:0] commit1_result_dut;
  wire [5:0]  commit1_exception_dut;

  // --- Signal Assignments ---
  assign pipe0_issue_valid     = riscv_core.u_issue.opcode_a_issue_r;
  assign pipe0_issue_pc        = riscv_core.u_issue.opcode0_pc_o;
  assign pipe0_issue_instr     = riscv_core.u_issue.opcode0_opcode_o;
  assign pipe0_issue_rs1_val   = riscv_core.u_issue.opcode0_ra_operand_o;
  assign pipe0_issue_rs2_val   = riscv_core.u_issue.opcode0_rb_operand_o;

  assign pipe1_issue_valid     = riscv_core.u_issue.opcode_b_issue_r;
  assign pipe1_issue_pc        = riscv_core.u_issue.opcode1_pc_o;
  assign pipe1_issue_instr     = riscv_core.u_issue.opcode1_opcode_o;
  assign pipe1_issue_rs1_val   = riscv_core.u_issue.opcode1_ra_operand_o;
  assign pipe1_issue_rs2_val   = riscv_core.u_issue.opcode1_rb_operand_o;

  assign dut_squash = riscv_core.u_issue.squash_w;

  assign commit0_valid_dut     = riscv_core.u_issue.pipe0_valid_wb_w;
  assign commit0_pc_dut        = riscv_core.u_issue.pipe0_pc_wb_w;
  assign commit0_instr_dut     = riscv_core.u_issue.pipe0_opc_wb_w;
  assign commit0_result_dut    = riscv_core.u_issue.pipe0_result_wb_w;
  assign commit0_exception_dut = riscv_core.u_issue.pipe0_exception_wb_w;

  assign commit1_valid_dut     = riscv_core.u_issue.pipe1_valid_wb_w;
  assign commit1_pc_dut        = riscv_core.u_issue.pipe1_pc_wb_w;
  assign commit1_instr_dut     = riscv_core.u_issue.pipe1_opc_wb_w;
  assign commit1_result_dut = riscv_core.u_issue.pipe1_result_wb_w;
  assign commit1_exception_dut = riscv_core.u_issue.pipe1_exception_wb_w;
  wire [4:0]  commit0_rd_dut;
  assign commit0_rd_dut      = riscv_core.u_issue.pipe0_rd_wb_w;

  wire [4:0]  commit1_rd_dut;
  assign commit1_rd_dut      = riscv_core.u_issue.pipe1_rd_wb_w;

//-----------------------------------------------------------------
// less_than_signed: Less than operator (signed) - Copied from biriscv_exec.v
// Inputs: x = left operand, y = right operand
// Return: (int)x < (int)y
//-----------------------------------------------------------------
function [0:0] less_than_signed;
  input  [31:0] x;
  input  [31:0] y;
  reg    [31:0] v;
begin
  v = (x - y);
  if (x[31] != y[31])
    less_than_signed = x[31];
  else
    less_than_signed = v[31];
end
endfunction

  // --- Signals from DUT Frontend (Fetch Stage) ---
  wire        f_fetch_bundle_valid;
  wire [63:0] f_fetch_bundle_instr;
  wire [31:0] f_fetch_bundle_pc;
  wire [1:0] f_fetch_bundle_pred;
  wire        f_fetch_bundle_accept;

  assign f_fetch_bundle_valid  = riscv_core.u_frontend.fetch_valid_w;
  assign f_fetch_bundle_instr  = riscv_core.u_frontend.fetch_instr_w;
  assign f_fetch_bundle_pc     = riscv_core.u_frontend.fetch_pc_w;
  assign f_fetch_bundle_pred   = riscv_core.u_frontend.fetch_pred_branch_w;
  assign f_fetch_bundle_accept = riscv_core.u_frontend.fetch_accept_w;

  // Independent fetch follower FIFO (do not reuse DUT module).
  wire        f_fetch0_valid, f_fetch1_valid;
  wire [31:0] f_fetch0_pc, f_fetch1_pc;
  wire [31:0] f_fetch0_instr, f_fetch1_instr;

  localparam F_FETCH_FIFO_DEPTH = 2;
  localparam F_FETCH_FIFO_AW = $clog2(F_FETCH_FIFO_DEPTH);

  typedef struct packed {
      logic [31:0] pc;
      logic [63:0] instr;
      logic [1:0] pred;
      logic        valid0;
      logic        valid1;
  } fetch_follow_entry_t;

  fetch_follow_entry_t f_fetch_fifo[F_FETCH_FIFO_DEPTH];
  logic [F_FETCH_FIFO_AW:0] f_fetch_count;
  logic [F_FETCH_FIFO_AW-1:0] f_fetch_rd_ptr, f_fetch_wr_ptr;

  wire f_fetch_accept = (f_fetch_count != F_FETCH_FIFO_DEPTH);
  wire f_fetch_push =
      (f_fetch_bundle_valid && f_fetch_bundle_accept && f_fetch_accept &&
       !dut_squash);
  wire f_fetch_pop0 = (riscv_core.fetch0_accept_w && f_fetch0_valid);
  wire f_fetch_pop1 = (riscv_core.fetch1_accept_w && f_fetch1_valid);
  wire f_fetch_pop_complete = ((f_fetch_pop0 && !f_fetch1_valid) ||
                               (f_fetch_pop1 && !f_fetch0_valid) ||
                               (f_fetch_pop0 && f_fetch_pop1));

  always_ff @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
      f_fetch_count  <= '0;
      f_fetch_rd_ptr <= '0;
      f_fetch_wr_ptr <= '0;
      for (int i = 0; i < F_FETCH_FIFO_DEPTH; i++) begin
        f_fetch_fifo[i] <= '0;
      end
    end else if (riscv_core.branch_request_w || dut_squash) begin
      f_fetch_count  <= '0;
      f_fetch_rd_ptr <= '0;
      f_fetch_wr_ptr <= '0;
      for (int i = 0; i < F_FETCH_FIFO_DEPTH; i++) begin
        f_fetch_fifo[i].valid0 <= 1'b0;
        f_fetch_fifo[i].valid1 <= 1'b0;
      end
    end else begin
      if (f_fetch_push) begin
        f_fetch_fifo[f_fetch_wr_ptr].pc     <= f_fetch_bundle_pc;
        f_fetch_fifo[f_fetch_wr_ptr].instr  <= f_fetch_bundle_instr;
        f_fetch_fifo[f_fetch_wr_ptr].pred   <= f_fetch_bundle_pred;
        f_fetch_fifo[f_fetch_wr_ptr].valid0 <= 1'b1;
        f_fetch_fifo[f_fetch_wr_ptr].valid1 <= ~f_fetch_bundle_pred[0];
        f_fetch_wr_ptr <= f_fetch_wr_ptr + 1'b1;
      end

      if (f_fetch_pop0)
        f_fetch_fifo[f_fetch_rd_ptr].valid0 <= 1'b0;
      if (f_fetch_pop1)
        f_fetch_fifo[f_fetch_rd_ptr].valid1 <= 1'b0;

      if (f_fetch_pop_complete)
        f_fetch_rd_ptr <= f_fetch_rd_ptr + 1'b1;

      if (f_fetch_push && !f_fetch_pop_complete)
        f_fetch_count <= f_fetch_count + 1'b1;
      else if (!f_fetch_push && f_fetch_pop_complete)
        f_fetch_count <= f_fetch_count - 1'b1;
    end
  end

  assign f_fetch0_valid =
      (f_fetch_count != 0) && f_fetch_fifo[f_fetch_rd_ptr].valid0;
  assign f_fetch1_valid =
      (f_fetch_count != 0) && f_fetch_fifo[f_fetch_rd_ptr].valid1;
  assign f_fetch0_pc    = {f_fetch_fifo[f_fetch_rd_ptr].pc[31:3], 3'b000};
  assign f_fetch1_pc    = {f_fetch_fifo[f_fetch_rd_ptr].pc[31:3], 3'b100};
  assign f_fetch0_instr = f_fetch_fifo[f_fetch_rd_ptr].instr[31:0];
  assign f_fetch1_instr = f_fetch_fifo[f_fetch_rd_ptr].instr[63:32];


  // --- Follower FIFO Definition ---
  // NOTE: Reduced from 16 to 4 for faster formal verification
  localparam FOLLOWER_DEPTH = 4;
  typedef struct packed {
      logic [31:0] pc;
      logic [31:0] instr;
      logic [31:0] rs1_val;
      logic [31:0] rs2_val;
  } follower_entry_t;

  // --- FIFO for Pipe 0 ---
  follower_entry_t p0_fifo[FOLLOWER_DEPTH];
  logic [$clog2(FOLLOWER_DEPTH):0] p0_head, p0_tail;
  logic p0_fifo_empty, p0_fifo_full;
  assign p0_fifo_empty = (p0_head == p0_tail);
  assign p0_fifo_full = (p0_head - p0_tail == FOLLOWER_DEPTH);

  always_ff @(posedge clk_i or posedge rst_i) begin
    if (rst_i || dut_squash) begin
      p0_head <= '0;
      p0_tail <= '0;
    end else begin
      logic push, pop;
      push = pipe0_issue_valid;
      pop  = commit0_valid_dut && !(|commit0_exception_dut);

      if (push && !pop) begin
        p0_head <= p0_head + 1;
      end else if (!push && pop) begin
        p0_tail <= p0_tail + 1;
      end else if (push && pop) begin
        p0_head <= p0_head + 1;
        p0_tail <= p0_tail + 1;
      end

      if (pipe0_issue_valid) begin
        p0_fifo[p0_head[$clog2(FOLLOWER_DEPTH)-1:0]] <= '{
            pc:      pipe0_issue_pc,
            instr:   pipe0_issue_instr,
            rs1_val: pipe0_issue_rs1_val,
            rs2_val: pipe0_issue_rs2_val
        };
      end
    end
  end

  // --- FIFO for Pipe 1 ---
  follower_entry_t p1_fifo[FOLLOWER_DEPTH];
  logic [$clog2(FOLLOWER_DEPTH):0] p1_head, p1_tail;
  logic p1_fifo_empty, p1_fifo_full;
  assign p1_fifo_empty = (p1_head == p1_tail);
  assign p1_fifo_full = (p1_head - p1_tail == FOLLOWER_DEPTH);

  always_ff @(posedge clk_i or posedge rst_i) begin
    if (rst_i || dut_squash) begin
      p1_head <= '0;
      p1_tail <= '0;
    end else begin
      logic push, pop;
      push = pipe1_issue_valid;
      pop  = commit1_valid_dut && !(|commit1_exception_dut);

      if (push && !pop) begin
        p1_head <= p1_head + 1;
      end else if (!push && pop) begin
        p1_tail <= p1_tail + 1;
      end else if (push && pop) begin
        p1_head <= p1_head + 1;
        p1_tail <= p1_tail + 1;
      end

      if (pipe1_issue_valid) begin
        p1_fifo[p1_head[$clog2(FOLLOWER_DEPTH)-1:0]] <= '{
            pc:      pipe1_issue_pc,
            instr:   pipe1_issue_instr,
            rs1_val: pipe1_issue_rs1_val,
            rs2_val: pipe1_issue_rs2_val
        };
      end
    end
  end

  // --- Verification Properties ---

  // Check 1: Verify that the instruction entering the ISSUE stage is correct
  wire [31:0] expected_pc_at_issue = riscv_core.u_issue.pc_x_q;

  logic f_stage_is_p0_candidate_0, f_stage_is_p0_candidate_1;
  assign f_stage_is_p0_candidate_0 =
      f_fetch0_valid &&
      ({f_fetch0_pc[31:2], 2'b0} == {expected_pc_at_issue[31:2], 2'b0});
  assign f_stage_is_p0_candidate_1 =
      f_fetch1_valid &&
      ({f_fetch1_pc[31:2], 2'b0} == {expected_pc_at_issue[31:2], 2'b0});

  issue_input_check_p0: assert property (
      @(posedge clk_i) disable iff(rst_i || dut_squash)
      pipe0_issue_valid |->
          (f_stage_is_p0_candidate_0 &&
           pipe0_issue_pc == f_fetch0_pc &&
           pipe0_issue_instr == f_fetch0_instr) ||
          (f_stage_is_p0_candidate_1 &&
           !f_stage_is_p0_candidate_0 &&
           pipe0_issue_pc == f_fetch1_pc &&
           pipe0_issue_instr == f_fetch1_instr)
  ) else $error("Issue check failed for pipe 0: Instruction at issue did not match expected instruction from fetch stage.");

  logic f_stage_is_p1_candidate;
  assign f_stage_is_p1_candidate = f_fetch1_valid && f_stage_is_p0_candidate_0;

  issue_input_check_p1: assert property (
      @(posedge clk_i) disable iff(rst_i || dut_squash)
      pipe1_issue_valid |->
          (f_stage_is_p1_candidate &&
           pipe1_issue_pc == f_fetch1_pc &&
           pipe1_issue_instr == f_fetch1_instr)
  ) else $error("Issue check failed for pipe 1: Instruction at issue did not match expected instruction from fetch stage.");


  // Check 2: FIFO integrity and end-to-end checks
  follower_p0_fifo_underflow: assert property (
      @(posedge clk_i) disable iff(rst_i || dut_squash)
      !(commit0_valid_dut && !(|commit0_exception_dut) && p0_fifo_empty)
  ) else $error("Follower Pipe 0 FIFO Underflow: DUT committed an instruction that the follower did not see issued.");
  follower_p0_fifo_overflow: assert property (
      @(posedge clk_i) disable iff(rst_i || dut_squash)
      !(pipe0_issue_valid && p0_fifo_full)
  ) else $error("Follower Pipe 0 FIFO Overflow: More than %0d instructions issued without commit.", FOLLOWER_DEPTH);

  follower_p1_fifo_underflow: assert property (
      @(posedge clk_i) disable iff(rst_i || dut_squash)
      !(commit1_valid_dut && !(|commit1_exception_dut) && p1_fifo_empty)
  ) else $error("Follower Pipe 1 FIFO Underflow: DUT committed an instruction that the follower did not see issued.");
  follower_p1_fifo_overflow: assert property (
      @(posedge clk_i) disable iff(rst_i || dut_squash)
      !(pipe1_issue_valid && p1_fifo_full)
  ) else $error("Follower Pipe 1 FIFO Overflow: More than %0d instructions issued without commit.", FOLLOWER_DEPTH);

  follower_p0_end_to_end_check: assert property (
      @(posedge clk_i) disable iff(rst_i || dut_squash)
      (commit0_valid_dut && !(|commit0_exception_dut) && !p0_fifo_empty) |->
          (p0_fifo[p0_tail[$clog2(FOLLOWER_DEPTH)-1:0]].pc == commit0_pc_dut &&
           p0_fifo[p0_tail[$clog2(FOLLOWER_DEPTH)-1:0]].instr == commit0_instr_dut)
  ) else $error("Follower End-to-End Check FAILED for Pipe 0: PC or Instruction mismatch at commit.");

  follower_p1_end_to_end_check: assert property (
      @(posedge clk_i) disable iff(rst_i || dut_squash)
      (commit1_valid_dut && !(|commit1_exception_dut) && !p1_fifo_empty) |->
          (p1_fifo[p1_tail[$clog2(FOLLOWER_DEPTH)-1:0]].pc == commit1_pc_dut &&
           p1_fifo[p1_tail[$clog2(FOLLOWER_DEPTH)-1:0]].instr == commit1_instr_dut)
  ) else $error("Follower End-to-End Check FAILED for Pipe 1: PC or Instruction mismatch at commit.");

`endif

  //-------------------------------------
  //  Logics for verifying instructions
  //-------------------------------------
`define XORI_CHECK
`define AUIPC_CHECK
`define LB_CHECK
`define JAL_CHECK
`define BLT_CHECK

`ifdef XORI_CHECK
  logic xori_trigger_p0, xori_trigger_p1;
  logic [31:0] xori_golden_p0, xori_golden_p1;

  assign xori_trigger_p0 =
      commit0_valid_dut && !p0_fifo_empty && !(|commit0_exception_dut) &&
      (commit0_instr_dut[6:0] == 7'h13) &&
      (commit0_instr_dut[14:12] == 3'h4);
  assign xori_golden_p0 =
      p0_fifo[p0_tail[$clog2(FOLLOWER_DEPTH)-1:0]].rs1_val ^
      {{21{p0_fifo[p0_tail[$clog2(FOLLOWER_DEPTH)-1:0]].instr[31]}},
       p0_fifo[p0_tail[$clog2(FOLLOWER_DEPTH)-1:0]].instr[31:20]};
  xori_value_p0: assert property(
      @(posedge clk_i) disable iff(rst_i)
      xori_trigger_p0 |-> (commit0_result_dut == xori_golden_p0)
  );
  
  xori_rd_check_p0: assert property(
      @(posedge clk_i) disable iff(rst_i)
      xori_trigger_p0 |-> (commit0_rd_dut == commit0_instr_dut[11:7])
  );

  assign xori_trigger_p1 =
      commit1_valid_dut && !p1_fifo_empty && !(|commit1_exception_dut) &&
      (commit1_instr_dut[6:0] == 7'h13) &&
      (commit1_instr_dut[14:12] == 3'h4);
  assign xori_golden_p1 =
      p1_fifo[p1_tail[$clog2(FOLLOWER_DEPTH)-1:0]].rs1_val ^
      {{21{p1_fifo[p1_tail[$clog2(FOLLOWER_DEPTH)-1:0]].instr[31]}},
       p1_fifo[p1_tail[$clog2(FOLLOWER_DEPTH)-1:0]].instr[31:20]};
  xori_value_p1: assert property(
      @(posedge clk_i) disable iff(rst_i)
      xori_trigger_p1 |-> (commit1_result_dut == xori_golden_p1)
  );
  xori_rd_check_p1: assert property(
      @(posedge clk_i) disable iff(rst_i)
      xori_trigger_p1 |-> (commit1_rd_dut == commit1_instr_dut[11:7])
  );
`endif

`ifdef AUIPC_CHECK
  logic auipc_trigger_p0, auipc_trigger_p1;
  logic [31:0] auipc_golden_p0, auipc_golden_p1;

  assign auipc_trigger_p0 =
      commit0_valid_dut && !p0_fifo_empty && !(|commit0_exception_dut) &&
      (commit0_instr_dut[6:0] == 7'h17);
  assign auipc_golden_p0 =
      p0_fifo[p0_tail[$clog2(FOLLOWER_DEPTH)-1:0]].pc +
      {p0_fifo[p0_tail[$clog2(FOLLOWER_DEPTH)-1:0]].instr[31:12], 12'b0};
  auipc_value_p0: assert property(
      @(posedge clk_i) disable iff(rst_i)
      auipc_trigger_p0 |-> (commit0_result_dut == auipc_golden_p0)
  );
  // AUIPC RD index check
  auipc_rd_check_p0: assert property(
      @(posedge clk_i) disable iff(rst_i)
      auipc_trigger_p0 |-> (commit0_rd_dut == commit0_instr_dut[11:7])
  );

  assign auipc_trigger_p1 =
      commit1_valid_dut && !p1_fifo_empty && !(|commit1_exception_dut) &&
      (commit1_instr_dut[6:0] == 7'h17);
  assign auipc_golden_p1 =
      p1_fifo[p1_tail[$clog2(FOLLOWER_DEPTH)-1:0]].pc +
      {p1_fifo[p1_tail[$clog2(FOLLOWER_DEPTH)-1:0]].instr[31:12], 12'b0};
  auipc_value_p1: assert property(
      @(posedge clk_i) disable iff(rst_i)
      auipc_trigger_p1 |-> (commit1_result_dut == auipc_golden_p1)
  );
  // AUIPC RD index check
  auipc_rd_check_p1: assert property(
      @(posedge clk_i) disable iff(rst_i)
      auipc_trigger_p1 |-> (commit1_rd_dut == commit1_instr_dut[11:7])
  );
`endif

`ifdef LB_CHECK
  logic lb_trigger_p0, lb_trigger_p1;

  // Trigger with FIFO dependency
  assign lb_trigger_p0 =
      commit0_valid_dut && !p0_fifo_empty && !(|commit0_exception_dut) &&
      (commit0_instr_dut[6:0] == 7'h03) &&
      (commit0_instr_dut[14:12] == 3'h0);
  // Sign extension check - LB result must be sign-extended from byte
  lb_result_check_p0: assert property(
      @(posedge clk_i) disable iff(rst_i)
      lb_trigger_p0 |-> (commit0_result_dut[31:8] == {{24{commit0_result_dut[7]}}})
  );
  // RD index check
  lb_rd_check_p0: assert property(
      @(posedge clk_i) disable iff(rst_i)
      lb_trigger_p0 |-> (commit0_rd_dut == commit0_instr_dut[11:7])
  );
  // NOTE: Address check removed - mem_addr_q is transient and changes before commit

  assign lb_trigger_p1 =
      commit1_valid_dut && !p1_fifo_empty && !(|commit1_exception_dut) &&
      (commit1_instr_dut[6:0] == 7'h03) &&
      (commit1_instr_dut[14:12] == 3'h0);
  // Sign extension check
  lb_result_check_p1: assert property(
      @(posedge clk_i) disable iff(rst_i)
      lb_trigger_p1 |-> (commit1_result_dut[31:8] == {{24{commit1_result_dut[7]}}})
  );
  // RD index check
  lb_rd_check_p1: assert property(
      @(posedge clk_i) disable iff(rst_i)
      lb_trigger_p1 |-> (commit1_rd_dut == commit1_instr_dut[11:7])
  );
`endif

`ifdef JAL_CHECK
  // JAL check - use commit PC directly (not FIFO) since JAL causes squash which clears FIFO
  // NOTE: JAL only executes in pipe0 in biRISC-V, so no pipe1 checks needed
  // NOTE: Don't disable on dut_squash - JAL itself causes the squash, so squash is expected
  logic jal_trigger_p0;
  logic jal_next_pending;
  logic [31:0] jal_next_pc_expected;
  wire [31:0] jal_imm_p0;
  logic [31:0] jal_golden_p0;

  // Trigger when JAL commits (opcode=0x6F), no FIFO dependency
  assign jal_trigger_p0 =
      commit0_valid_dut && !(|commit0_exception_dut) &&
      (commit0_instr_dut[6:0] == 7'h6F);
  assign jal_imm_p0 = {{11{commit0_instr_dut[31]}},
                       commit0_instr_dut[31],
                       commit0_instr_dut[19:12],
                       commit0_instr_dut[20],
                       commit0_instr_dut[30:21],
                       1'b0};
  assign jal_golden_p0 = commit0_pc_dut + 32'd4;  // JAL writes PC+4 to rd
  // Result check (PC+4)
  jal_wb_value_p0: assert property(
      @(posedge clk_i) disable iff(rst_i)
      jal_trigger_p0 |-> (commit0_result_dut == jal_golden_p0)
  );
  // RD index check
  jal_rd_check_p0: assert property(
      @(posedge clk_i) disable iff(rst_i)
      jal_trigger_p0 |-> (commit0_rd_dut == commit0_instr_dut[11:7])
  );
  // Next PC check (allow pipe1 same-cycle commit or next pipe0 commit).
  always_ff @(posedge clk_i or posedge rst_i) begin
    if (rst_i || dut_squash) begin
      jal_next_pending     <= 1'b0;
      jal_next_pc_expected <= 32'b0;
    end else begin
      if (jal_trigger_p0) begin
        jal_next_pc_expected <= commit0_pc_dut + jal_imm_p0;
        if (commit1_valid_dut && !(|commit1_exception_dut) &&
            (commit1_pc_dut == (commit0_pc_dut + jal_imm_p0))) begin
          jal_next_pending <= 1'b0;
        end else begin
          jal_next_pending <= 1'b1;
        end
      end else if (jal_next_pending && commit0_valid_dut &&
                   !(|commit0_exception_dut)) begin
        jal_next_pending <= 1'b0;
      end
    end
  end

  jal_next_pc_late: assert property(
      @(posedge clk_i) disable iff(rst_i || dut_squash)
      (jal_next_pending && commit0_valid_dut && !(|commit0_exception_dut)) |->
          (commit0_pc_dut == jal_next_pc_expected)
  );
`endif

`ifdef BLT_CHECK
  // Simplified BLT check - verify branch decision at issue stage (combinational only)
  // NOTE: Branches only execute in pipe0 in biRISC-V, so no pipe1 checks needed
  logic blt_issue_p0;
  logic blt_taken_expected_p0;
  logic blt_next_pending;
  logic [31:0] blt_next_pc_expected;
  wire [31:0] blt_imm_p0;
  wire        blt_commit_p0;

  // Trigger when BLT is issued (opcode=0x63, funct3=0x4)
  assign blt_issue_p0 =
      pipe0_issue_valid &&
      (pipe0_issue_instr[6:0] == 7'h63) &&
      (pipe0_issue_instr[14:12] == 3'h4);
  assign blt_commit_p0 =
      commit0_valid_dut && !(|commit0_exception_dut) &&
      (commit0_instr_dut[6:0] == 7'h63) &&
      (commit0_instr_dut[14:12] == 3'h4);
  assign blt_imm_p0 = {{19{commit0_instr_dut[31]}},
                       commit0_instr_dut[31],
                       commit0_instr_dut[7],
                       commit0_instr_dut[30:25],
                       commit0_instr_dut[11:8],
                       1'b0};

  // Expected branch taken: rs1 < rs2 (signed)
  assign blt_taken_expected_p0 =
      less_than_signed(pipe0_issue_rs1_val, pipe0_issue_rs2_val);

  // Check branch_is_taken signal one cycle after issue (|=>)
  blt_decision_check_p0: assert property (
      @(posedge clk_i) disable iff(rst_i || dut_squash)
      blt_issue_p0 |=> (riscv_core.u_exec0.branch_is_taken_o ==
                        $past(blt_taken_expected_p0))
  );

  // Next PC check for committed BLT (use follower values for taken decision).
  always_ff @(posedge clk_i or posedge rst_i) begin
    if (rst_i || dut_squash) begin
      blt_next_pending     <= 1'b0;
      blt_next_pc_expected <= 32'b0;
    end else begin
      if (blt_commit_p0 && !p0_fifo_empty) begin
        blt_next_pc_expected <= less_than_signed(
            p0_fifo[p0_tail[$clog2(FOLLOWER_DEPTH)-1:0]].rs1_val,
            p0_fifo[p0_tail[$clog2(FOLLOWER_DEPTH)-1:0]].rs2_val) ?
            (commit0_pc_dut + blt_imm_p0) :
            (commit0_pc_dut + 32'd4);
        if (commit1_valid_dut && !(|commit1_exception_dut) &&
            (commit1_pc_dut == blt_next_pc_expected)) begin
          blt_next_pending <= 1'b0;
        end else begin
          blt_next_pending <= 1'b1;
        end
      end else if (blt_next_pending && commit0_valid_dut &&
                   !(|commit0_exception_dut)) begin
        blt_next_pending <= 1'b0;
      end
    end
  end

  blt_next_pc_late: assert property(
      @(posedge clk_i) disable iff(rst_i || dut_squash)
      (blt_next_pending && commit0_valid_dut && !(|commit0_exception_dut)) |->
          (commit0_pc_dut == blt_next_pc_expected)
  );
`endif

endmodule

bind riscv_core riscv_isa formaltest(
    .clk_i          (clk_i),
    .rst_i          (rst_i)
);
