// Moqu Alqudah
// Conv: speed-optimized convolution with line buffers, K*K parallel pipelined multipliers, and a pipelined adder tree
//--------------------------------------------------------------//
module Conv #(
    parameter WIDTH = 24,
    parameter R = 16,
    parameter C = 17,
    parameter K = 9,

    localparam ACCW   = $clog2(K * K * (128'd1 << (2 * WIDTH - 2)) + (1 << (WIDTH - 1))) + 1,
    localparam MAXS   = ((R > C) ? R : C) - K + 1,
    localparam S_BITS = $clog2(MAXS + 1)
) (
    input clk,
    reset,
    input [WIDTH-1:0] INPUT_TDATA,
    input INPUT_TVALID,
    input [S_BITS+7:0] INPUT_TUSER,
    output INPUT_TREADY,
    output [WIDTH-1:0] OUTPUT_TDATA,
    output OUTPUT_TVALID,
    input OUTPUT_TREADY
);
//-------------------------------BLOCK 1: Input Loader FSM-------------------------------//
  // tracks which word of an input set is arriving: W (only when new_W = 1), then B, then the R*C values of X
  // FIRST handles the first word of each set
  logic new_W, accept;        // new_W = TUSER bit 0; accept = a word moves this cycle
  logic [S_BITS-1:0] TUSER_S; // stride S from TUSER
  logic [6:0] TUSER_Q;        // shift amount Q from TUSER
  logic w_accept, b_accept, x_accept, sq_load; // accept split by phase --> sq_load capture S and Q
  logic last_w, last_x;       // last W word / last X word of the set

  enum logic [1:0] {
    FIRST,
    LOAD_W,
    LOAD_B,
    LOAD_X
  }
      state, next_state;   // loader state

  assign new_W   = INPUT_TUSER[0];
  assign TUSER_S = INPUT_TUSER[S_BITS:1];
  assign TUSER_Q = INPUT_TUSER[S_BITS+7 : S_BITS+1];
  assign accept  = INPUT_TVALID && INPUT_TREADY;

  always_ff @(posedge clk) begin
    if (reset == 1) state <= FIRST;
    else state <= next_state;
  end

  always_comb begin
    next_state = state;

    if (accept == 1) begin
      case (state)
        FIRST: begin
          if (new_W == 1) next_state = LOAD_W;
          else next_state = LOAD_X;
        end

        LOAD_W: begin
          if (last_w == 1) next_state = LOAD_B;
        end

        LOAD_B: next_state = LOAD_X;

        LOAD_X: begin
          if (last_x == 1) next_state = FIRST;
        end

        default: next_state = FIRST;
      endcase
    end
  end

  assign w_accept = accept && ((state == LOAD_W) || ((state == FIRST) && new_W));
  assign b_accept = accept && (state == LOAD_B);
  assign x_accept = accept && ((state == LOAD_X) || ((state == FIRST) && !new_W));
  assign sq_load  = accept && (state == FIRST) && new_W; // S and Q come from TUSER on the first word of a new_W=1 set

//-------------------------------BLOCK 2: load registers-------------------------------//
  // row/col counters give each accepted W and X word its position
  // last_w and last_x mark the end of the W and X phases
  localparam W_COUNT_BITS = (K > 1) ? $clog2(K) : 1; // counter widths (at least 1 bit)
  localparam R_COUNT_BITS = (R > 1) ? $clog2(R) : 1;
  localparam C_COUNT_BITS = (C > 1) ? $clog2(C) : 1;

  logic [W_COUNT_BITS - 1:0] w_row, w_col;  // position of the next W word
  logic [R_COUNT_BITS - 1:0] r;             // row of the next X word
  logic [C_COUNT_BITS - 1:0] c;             // col of the next X word

  logic signed [WIDTH - 1:0] W[K][K];       // weight registers (replace the baseline W memory)
  logic signed [WIDTH - 1:0] B_reg;         // bias
  logic [S_BITS - 1:0] S_reg;               // stride
  logic [6:0] Q_reg;                        // shift amount

  assign last_w = (w_row == K - 1) && (w_col == K - 1);
  assign last_x = (r == R - 1) && (c == C - 1);

  always_ff @(posedge clk) begin
    if (reset == 1) begin
      w_row <= 0;
      w_col <= 0;
    end else if (w_accept == 1) begin
      if (w_col == K - 1) begin
        w_col <= 0;
        w_row <= (w_row == K - 1) ? 0 : w_row + 1;
      end else w_col <= w_col + 1;
    end
  end

  always_ff @(posedge clk) begin
    if (reset == 1) begin
      for (int i = 0; i < K; i = i + 1) begin
        for (int j = 0; j < K; j = j + 1) W[i][j] <= 0;
      end
    end else if (w_accept == 1) W[w_row][w_col] <= INPUT_TDATA;
  end

  always_ff @(posedge clk) begin
    if (reset == 1) begin
      S_reg <= 0;
      Q_reg <= 0;
      B_reg <= 0;
    end else begin
      if (sq_load == 1) begin
        S_reg <= TUSER_S;
        Q_reg <= TUSER_Q;
      end

      if (b_accept == 1) B_reg <= INPUT_TDATA;
    end
  end

  always_ff @(posedge clk) begin
    if (reset == 1) begin
      r <= 0;
      c <= 0;
    end else if (x_accept == 1) begin
      if (c == C - 1) begin
        c <= 0;
        r <= (r == R - 1) ? 0 : r + 1;
      end else c <= c + 1;
    end
  end

//-----------------------BLOCK 3: line buffers + KxK window-------------------------------//
  // K - 1 line buffer (depth C) hold the previous rows of X; this replaces the baseline X memory
  // each accepted X shifts the buffers by one and moves one new column into the KxK window 
  logic signed [WIDTH - 1:0] lb[K - 1][C];  // line buffers: the previous K-1 rows of X
  logic signed [WIDTH - 1:0] win[K][K];     // KxK window of X values

  always_ff @(posedge clk) begin
    if (reset == 1) begin
      for (int i = 0; i < K - 1; i = i + 1) begin
        for (int k = 0; k < C; k = k + 1) lb[i][k] <= 0;
      end
    end else if (x_accept == 1) begin
      for (int i = 0; i < K - 1; i = i + 1) begin
        for (int k = 1; k < C; k = k + 1) lb[i][k] <= lb[i][k-1];
      end

      lb[K-2][0] <= INPUT_TDATA;

      for (int i = 0; i < K - 2; i = i + 1) lb[i][0] <= lb[i+1][C-1];
    end
  end

  always_ff @(posedge clk) begin
    if (reset == 1) begin
      for (int i = 0; i < K; i = i + 1) begin
        for (int j = 0; j < K; j = j + 1) win[i][j] <= 0;
      end
    end else if (x_accept == 1) begin
      for (int i = 0; i < K; i = i + 1) begin
        for (int j = 0; j < K - 1; j = j + 1) win[i][j] <= win[i][j+1];
      end

      win[K-1][K-1] <= INPUT_TDATA;

      for (int i = 0; i < K - 1; i = i + 1) win[i][K-1] <= lb[i][C-1];
    end
  end

//--------------------BLOCK 4: window-valid counters + match + stage-0 sideband-------------------------------//
  // match = the X just accepted is the bottom-right corner of a valid window
  // next_valid_col/row step by S, valid0/Q0/B0 start the sideband for that window
  logic [$clog2(C+MAXS) - 1:0] next_valid_col;    // col of the next window's bottom right corner
  logic [$clog2(R+MAXS) - 1:0] next_valid_row;    // row of the next window's bottom right corner
  logic match, valid0;   // window completes this edge/match registered
  logic [6:0] Q0;        // Q for that window
  
  logic signed [WIDTH -1:0] B0; // bias for that window

  assign match = x_accept && (c == next_valid_col) && (r == next_valid_row);

  always_ff @(posedge clk) begin
    if (reset == 1) begin
      next_valid_col <= 0;
      next_valid_row <= 0;
    end else if (sq_load == 1) begin
      next_valid_col <= K - 1;
      next_valid_row <= K - 1;
    end else if (x_accept == 1) begin
      if (c == C - 1) next_valid_col <= K - 1;
      else if (c == next_valid_col) next_valid_col <= next_valid_col + S_reg;

      if (c == C - 1) begin
        if (last_x == 1) next_valid_row <= K - 1;
        else if (r == next_valid_row) next_valid_row <= next_valid_row + S_reg;
      end
    end
  end

  always_ff @(posedge clk) begin
    if (reset == 1) begin
      valid0 <= 0;
      Q0 <= 0;
      B0 <= 0;
    end else begin
      valid0 <= match;
      if (match == 1) begin
        Q0 <= Q_reg;
        B0 <= B_reg;
      end
    end
  end

//--------------------BLOCK 8: pipeline sizes + sideband delay chain-------------------------------//
  // L = total pipeline depth: 1 (window) + 1 (input stage) + MULT_REGS + T (tree levels)
  // valid, Q and B are delayed through L - 1 stages so they line up with their windows sum
  localparam MULT_REGS = 3;     // DW02_mult_3_stage (2 internal regs) + output reg, or 3 retiming regs
  localparam USE_DW02 = 0;      // 1 = DesignWare pipelined multiplier, 0 = * with retiming (compile_ultra -retime)         
  localparam T = $clog2(K * K + 1); // adder tree levels (K*K products + bias)
  localparam L = 1 + 1 + MULT_REGS + T;

  logic valid_d[1:L - 1];   // valid delayed with its window
  logic [6:0] Q_d[1:L - 1]; // Q delayed with its window
  logic signed [WIDTH - 1:0] B_d[1:L - 1];  // bias delayed with its window

  always_ff @(posedge clk) begin
    if (reset == 1) begin
      for (int s = 1; s < L; s = s + 1) begin
        valid_d[s] <= 0;
        Q_d[s] <= 0;
        B_d[s] <= 0;
      end
    end else begin
      valid_d[1] <= valid0;
      Q_d[1] <= Q0;
      B_d[1] <= B0;

      for (int s = 2; s < L; s = s + 1) begin
        valid_d[s] <= valid_d[s-1];
        Q_d[s] <= Q_d[s-1];
        B_d[s] <= B_d[s-1];
      end
    end
  end

//-----------------------BLOCK 9: input stage (win_s, W_s)-----------------------------//
  // registers in front of the multiplier inputs
  logic signed [WIDTH - 1:0] win_s[K][K]; // registered window (multiplier input)
  logic signed [WIDTH - 1:0] W_s  [K][K]; // registered weights (multiplier input)

  generate
    if (USE_DW02 == 1) begin : dw02InputStage
      always_ff @(posedge clk) begin
        if (reset == 1) begin
          for (int i = 0; i < K; i = i + 1) begin
            for (int j = 0; j < K; j = j + 1) begin
              win_s[i][j] <= 0;
              W_s[i][j]   <= 0;
            end
          end
        end else begin
          for (int i = 0; i < K; i = i + 1) begin
            for (int j = 0; j < K; j = j + 1) begin
              win_s[i][j] <= win[i][j];
              W_s[i][j]   <= W[i][j];
            end
          end
        end
      end
    end else begin : retimingInputStage
      // retiming registers have no reset or enable
      always_ff @(posedge clk) begin
        for (int i = 0; i < K; i = i + 1) begin
          for (int j = 0; j < K; j = j + 1) begin
            win_s[i][j] <= win[i][j];
            W_s[i][j]   <= W[i][j];
          end
        end
      end
    end
  endgenerate

//--------------------BLOCK 10: K*K multipliers-------------------------------//
 // one multiplier per window position, so all the K*K products are made every cycle
  logic signed [2*WIDTH - 1:0] prod[K][K];    // K*K products, MULT_REGS cycles after win_s/W_s

  generate
    if (USE_DW02 == 1) begin : dw02Multipliers
      logic signed [2*WIDTH - 1:0] p_raw[K][K];  // DW02 outputs before the output register

      for (genvar i = 0; i < K; i = i + 1) begin : rows
        for (genvar j = 0; j < K; j = j + 1) begin : cols
          // 3 stages; 1'b1 = signed multiply
          DW02_mult_3_stage #(WIDTH, WIDTH) multInstance (
              win_s[i][j],
              W_s[i][j],
              1'b1,
              clk,
              p_raw[i][j]
          );
        end
      end

      always_ff @(posedge clk) begin
        if (reset == 1) begin
          for (int i = 0; i < K; i = i + 1) begin
            for (int j = 0; j < K; j = j + 1) prod[i][j] <= 0;
          end
        end else begin
          for (int i = 0; i < K; i = i + 1) begin
            for (int j = 0; j < K; j = j + 1) prod[i][j] <= p_raw[i][j];
          end
        end
      end
    end else begin : retimingMultipliers
      logic signed [2*WIDTH - 1:0] mr[MULT_REGS][K][K]; // product + retiming registers, moved by synthesis

      // retiming registers have no reset or enable
      always_ff @(posedge clk) begin
        for (int i = 0; i < K; i = i + 1) begin
          for (int j = 0; j < K; j = j + 1) begin
            mr[0][i][j] <= win_s[i][j] * W_s[i][j];

            for (int m = 1; m < MULT_REGS; m = m + 1) mr[m][i][j] <= mr[m-1][i][j];
          end
        end
      end
      for (genvar i = 0; i < K; i = i + 1) begin : rows
        for (genvar j = 0; j < K; j = j + 1) begin : cols
          assign prod[i][j] = mr[MULT_REGS-1][i][j];
        end
      end
    end
  endgenerate

//--------------------BLOCK 11: pipelined adder tree-----------------------------------//
  // the K*K product plus the bias are summed in the binary tree, one register per level (T levels)
  // unused leaves are 0; B_d[1+MULT_REGS] is the bias delayed to line up with its products
  localparam LEAVES = 1 << T;   // tree inputs rounded up to a power of 2

  logic signed [ACCW - 1:0] leaf[LEAVES];       // tree inputs: products, then bias, then zeros
  logic signed [ACCW - 1:0] tree[1:T][LEAVES];  // tree[l] = registers sums at level l

  always_comb begin
    for (int i = 0; i < K; i = i + 1) begin
      for (int j = 0; j < K; j = j + 1) leaf[i*K+j] = prod[i][j];
    end
    leaf[K*K] = B_d[1+MULT_REGS];

    for (int k = K * K + 1; k < LEAVES; k = k + 1) leaf[k] = 0;
  end

  always_ff @(posedge clk) begin
    if (reset == 1) begin
      for (int l = 1; l <= T; l = l + 1) begin
        for (int n = 0; n < LEAVES; n = n + 1) tree[l][n] <= 0;
      end
    end else begin
      for (int n = 0; n < (LEAVES >> 1); n = n + 1) tree[1][n] <= leaf[2*n] + leaf[2*n+1];
      for (int l = 2; l <= T; l = l + 1) begin
        for (int n = 0; n < (LEAVES >> 1); n = n + 1) begin
          if (n < (LEAVES >> l)) tree[l][n] <= tree[l-1][2*n] + tree[l-1][2*n+1];
        end
      end
    end
  end
//--------------------BLOCK 5: datapath (shift + saturate)-------------------------------//
  // shift the tree's sum right by Q, then saturate to WIDTH bits (same as the baseline)
  localparam signed [WIDTH - 1:0] MAXOUT = {1'b0, {(WIDTH - 1) {1'b1}}};  // largest WIDTH-bit value
  localparam signed [WIDTH - 1:0] MINOUT = {1'b1, {(WIDTH - 1) {1'b0}}};  // smallest WIDTH-bit value

  logic signed [ACCW - 1:0] sum, shifted; // final tree sum / sum >>> Q
  logic signed [WIDTH - 1:0] y;   // saturated output

  assign sum = tree[T][0];
  assign shifted = sum >>> Q_d[L-1];

  always_comb begin
    if (shifted > MAXOUT) y = MAXOUT;
    else if (shifted < MINOUT) y = MINOUT;
    else y = shifted;
  end

//--------------------BLOCK 6:output FIFO + INPUT_TREADY-----------------------------//
  // DEPTH = one output row (C-K+1) plus L results that can still be in the pipeline
  // fifo_out was edited to report free_slots
  // INPUT_TREADY drops when free slots <= L, so every result already in the pipeline has room
  localparam DEPTH = (C - K + 1) + L;

  logic [$clog2(DEPTH + 1) - 1:0] free_slots;   //empty FIFO slots (new fifo_out port)
  logic fifo_in_ready;                          // FIFO input ready (not needed: free_slots gating keeps room)

  fifo_out #(
      .WIDTH(WIDTH),
      .DEPTH(DEPTH)
  ) fifoInstance (
      .clk(clk),
      .reset(reset),
      .IN_AXIS_TDATA(y),
      .IN_AXIS_TVALID(valid_d[L-1]),
      .IN_AXIS_TREADY(fifo_in_ready),
      .OUT_AXIS_TDATA(OUTPUT_TDATA),
      .OUT_AXIS_TVALID(OUTPUT_TVALID),
      .OUT_AXIS_TREADY(OUTPUT_TREADY),
      .free_slots(free_slots)
  );

  assign INPUT_TREADY = (free_slots > L);

endmodule
