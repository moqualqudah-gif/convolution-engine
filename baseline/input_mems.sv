// Moqu Alqudah
// input_mems: stores X, W, B, S, Q from AXI-Stream for the convolution system
module input_mems #(
    parameter WIDTH = 24,
    parameter R = 9,
    parameter C = 8,
    parameter K = 4,
    localparam MAXS = ((R > C) ? R : C) - K + 1,
    localparam S_BITS = $clog2(MAXS + 1),
    localparam X_ADDR_BITS = $clog2(R * C),
    localparam W_ADDR_BITS = $clog2(K * K)
) (
    input clk, reset,
    input [WIDTH-1:0] AXIS_TDATA,
    input AXIS_TVALID,
    input [S_BITS+7:0] AXIS_TUSER,
    output logic AXIS_TREADY,
    output logic inputs_loaded,
    input compute_finished,
    output logic [S_BITS-1:0] S,
    output logic signed [WIDTH-1:0] B,
    output logic [6:0] Q,
    input [X_ADDR_BITS-1:0] X_read_addr,
    output logic signed [WIDTH-1:0] X_data,
    input [W_ADDR_BITS-1:0] W_read_addr,
    output logic signed [WIDTH-1:0] W_data
);
  // split TUSER into S, Q, and new_W
  logic [S_BITS-1:0] TUSER_S; // stride S from TUSER
  assign TUSER_S = AXIS_TUSER[S_BITS:1];

  logic [6:0] TUSER_Q; // shift amount Q from TUSER
  assign TUSER_Q = AXIS_TUSER[S_BITS+7:S_BITS+1];

  logic new_W; // 1 = new W/B/S/Q coming, 0 = reuse old ones 
  assign new_W = AXIS_TUSER[0];

  // data only moves when TVALID and TREADY are both 1
  logic transfer; // 1 when a word actually moves this cycle 
  assign transfer = AXIS_TVALID && AXIS_TREADY;

//-------------------------------FSM states-------------------------------//
  //load W, then B, then X (or straight to X if new_W = 0), then hold in LOADED
  enum logic [1:0] {
    LOAD_W, LOAD_B, LOAD_X, LOADED
  }
      state, next_state;

//-------------------------------counter signals-------------------------------//
  logic [W_ADDR_BITS-1:0] w_count; // W words recevied so far
  logic [X_ADDR_BITS-1:0] x_count; // X words received so far 

//-------------------------------skip W-------------------------------//
  //new_W = 0 on the first transfer means reuse the old W, B, S, Q
  // so this first word is really X[0][0]
  // write it to X memory and go straight to LOAD_X
  logic skip_W; // first transfer has new_W = 0
  assign skip_W = (state == LOAD_W) && transfer && (w_count == 0) && (new_W == 0);

//-------------------------------mem signals-------------------------------//
  logic [X_ADDR_BITS-1:0] x_addr; //address into X memory
  logic [W_ADDR_BITS-1:0] w_addr; //address into W memory
  logic x_wr_en; //write enable for X memory  
  logic w_wr_en; // write enable for W memory 

//-------------------------------mem-------------------------------//
  // X memory: R*C words, W memory: K*K words (row-major)
  memory #(
      .WIDTH(WIDTH),
      .SIZE (R * C)
  ) X_memory (
      .data_in(AXIS_TDATA),
      .data_out(X_data),
      .addr(x_addr),
      .clk(clk),
      .wr_en(x_wr_en)
  );

  memory #(
      .WIDTH(WIDTH),
      .SIZE (K * K)
  ) W_memory (
      .data_in(AXIS_TDATA),
      .data_out(W_data),
      .addr(w_addr),
      .clk(clk),
      .wr_en(w_wr_en)
  );

//-------------------------------state register---------------------------------//
  always_ff @(posedge clk) begin
    if (reset == 1) state <= LOAD_W;
    else state <= next_state;
  end

//-------------------------------- next-state logic-------------------------------//
  // skip_W is checked first so a reused-W set goes straight to LOAD_X
  // counters start at 0, so the last word is at K*K - 1 / R*C - 1
  always_comb begin
    next_state = state;

    if (skip_W) next_state = LOAD_X;
    else if (state == LOAD_W && transfer && w_count == K * K - 1) next_state = LOAD_B;
    else if (state == LOAD_B && transfer) next_state = LOAD_X;
    else if (state == LOAD_X && transfer && x_count == R * C - 1) next_state = LOADED;
    else if (state == LOADED && compute_finished == 1'b1) next_state = LOAD_W;
  end

//-------------------------------output logic------------------------------------//
  // TREADY is 1 while loading, 0 in LOADED
  // counters drive the addresses while loading, read ports take over in LOADED
  always_comb begin
    AXIS_TREADY = 1'b0;
    inputs_loaded = 1'b0;
    w_wr_en = 1'b0;
    x_wr_en = 1'b0;
    w_addr = w_count;
    x_addr = x_count;

    if (state == LOADED) begin
      inputs_loaded = 1'b1;
      w_addr = W_read_addr;
      x_addr = X_read_addr;
    end else begin
      AXIS_TREADY = 1'b1;
    end

    if (state == LOAD_W && transfer && !skip_W) begin
      w_wr_en = 1'b1;
    end

    if (state == LOAD_X && transfer || skip_W) begin
      x_wr_en = 1'b1;
    end
  end

//-------------------------------counters-------------------------------//
  // address counters: same condition as each memory's write enable
  // cleared on reset or compute_finished for the next input set
  always_ff @(posedge clk) begin
    if (reset || compute_finished) begin
      w_count <= '0;
      x_count <= '0;
    end else begin
      if (state == LOAD_W && transfer && !skip_W) begin
        w_count <= w_count + 1'b1;
      end

      if (state == LOAD_X && transfer || skip_W) begin
        x_count <= x_count + 1'b1;
      end
    end
  end

//-------------------------------B reg-------------------------------//
  //bias register: resets to 0, loads on the one transfer in LOAD_B
  always_ff @(posedge clk) begin
    if (reset) begin
      B<='0;
    end 
    else if (state == LOAD_B && transfer) begin
        B <= AXIS_TDATA;
    end
  end

//----------------------------S and Q reg --------------------------//
  // S and Q reset to 0, then only load with the first W word when new_W = 1
  always_ff @(posedge clk) begin
    if (reset) begin
      S <= '0;
      Q <= '0;
    end
    else if (state == LOAD_W && transfer && w_count == 0 && !skip_W) begin
      S <= TUSER_S;
      Q <= TUSER_Q;
    end
  end
endmodule













