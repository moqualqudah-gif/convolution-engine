// Moqu Alqudah
// Conv: top level convolution, connects input_mems, mac_pipe, and fifo_out with the control logic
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

  //-------------------------------------address widths-------------------------------------------//
  // X memory has R*C words, W memory has K*K words
  localparam X_ADDR_BITS = $clog2(R * C);
  localparam W_ADDR_BITS = $clog2(K * K);

  //-------------------------------------------signals-----------------------------------------------//
  logic [X_ADDR_BITS-1:0] X_read_addr, row_ptr, window_base, output_row_base;
  logic [X_ADDR_BITS-1:0] next_window, next_row_base, row_stride;
  logic [W_ADDR_BITS-1:0] W_read_addr, w_addr;
  logic [S_BITS-1:0] S, TUSER_S, stride_left;

  logic [$clog2(K)-1:0] col_offset;  // column inside the current level
  logic [$clog2(R-K+1)-1:0] win_row;  // top row of the current window
  logic [$clog2(C-K+1)-1:0] win_col;  //left column of the current window

  logic signed [WIDTH-1:0] B, X_data, W_data;
  logic [WIDTH-1:0] mac_out;
  logic [6:0] Q;

  logic inputs_loaded, compute_finished, init_acc, read_valid_d;
  logic fifo_in_valid, fifo_in_ready, issue_read, next_stamp, next_stamp_row;
  logic next_kernel_row, first_tap, last_tap, last_kernel_col, more_cols;
  logic more_rows, drain_done, new_W, first_transfer, start_stride;
  logic stride_busy, step_stride, first_word_seen;

  //---------------------------------------input memories------------------------------------------//
  //stores X, W, B, S, Q from the input stream
  input_mems #(
      .WIDTH(WIDTH),
      .R(R),
      .C(C),
      .K(K)
  ) inputMemsInstance (
      .clk(clk),
      .reset(reset),
      .AXIS_TDATA(INPUT_TDATA),
      .AXIS_TVALID(INPUT_TVALID),
      .AXIS_TUSER(INPUT_TUSER),
      .AXIS_TREADY(INPUT_TREADY),
      .inputs_loaded(inputs_loaded),
      .compute_finished(compute_finished),
      .S(S),
      .B(B),
      .Q(Q),
      .X_read_addr(X_read_addr),
      .X_data(X_data),
      .W_read_addr(W_read_addr),
      .W_data(W_data)
  );

  //-----------------------------------------MAC-------------------------------------------//
  // input_valid is read_valid_d, memory data comes back one cycle after the address.
  mac_pipe #(
      .WIDTH(WIDTH),
      .ACCW (ACCW)
  ) macInstance (
      .clk(clk),
      .reset(reset),
      .input0(X_data),
      .input1(W_data),
      .init_value(B),
      .Q(Q),
      .out(mac_out),
      .init_acc(init_acc),
      .input_valid(read_valid_d)
  );

  //-------------------------------------------output FIFO-------------------------------------------//
  // hold finsihed outputs while the output side stalls
  fifo_out #(
      .WIDTH(WIDTH),
      .DEPTH(C - K + 1)
  ) fifoInstance (
      .clk(clk),
      .reset(reset),
      .IN_AXIS_TDATA(mac_out),
      .IN_AXIS_TVALID(fifo_in_valid),
      .IN_AXIS_TREADY(fifo_in_ready),
      .OUT_AXIS_TDATA(OUTPUT_TDATA),
      .OUT_AXIS_TVALID(OUTPUT_TVALID),
      .OUT_AXIS_TREADY(OUTPUT_TREADY)
  );

  //-------------------------------------------FSM states-------------------------------------------//
  // WAIT_LOAD: wait for inputs
  // READ: K*K reads per output
  // DRAIN: last product goes through the MAC, WAIT_FIFO: push the output
  // DONE: pulse compute_finished so new inputs can load.
  enum logic [2:0] {
    WAIT_LOAD,
    READ,
    DRAIN,
    WAIT_FIFO,
    DONE
  }
      state, next_state;

  //-------------------------------------------state register-------------------------------------------//
  always_ff @(posedge clk) begin
    if (reset == 1) state <= WAIT_LOAD;
    else state <= next_state;
  end

  //-------------------------------------------next-state logic-------------------------------------------//
  // after each output, go to the next window if there is one, otherwise...DONE
  always_comb begin
    next_state = state;

    case (state)
      WAIT_LOAD: begin
        if (inputs_loaded) next_state = READ;
      end

      READ: begin
        if (last_tap) next_state = DRAIN;
      end

      DRAIN: begin
        if (drain_done) next_state = WAIT_FIFO;
      end

      WAIT_FIFO: begin
        if (fifo_in_ready) begin
          if (more_cols || more_rows) next_state = READ;
          else next_state = DONE;
        end
      end

      DONE: next_state = WAIT_LOAD;

      default: begin
      end
    endcase
  end

  //------------------------------------------output logic-------------------------------------------//
  // init_acc rides on the first tap's read, so there's no extra INIT cycle per output
  // next_stamp = slide right by S, next_stamp_row = move down S rows to next output row
  always_comb begin
    issue_read = 1'b0;
    init_acc = 1'b0;
    fifo_in_valid = 1'b0;
    next_stamp = 1'b0;
    next_stamp_row = 1'b0;
    compute_finished = 1'b0;

    case (state)
      READ: begin
        issue_read = 1'b1;
        init_acc   = first_tap;
      end

      WAIT_FIFO: begin
        fifo_in_valid = 1'b1;
        if (fifo_in_ready) begin
          if (more_cols) next_stamp = 1'b1;
          else if (more_rows) next_stamp_row = 1'b1;
        end
      end

      DONE: compute_finished = 1'b1;

      default: begin
      end
    endcase
  end

  //-----------------------------------------------state signals-------------------------------------------//
  // more_cols/more_rows: another window fits if moving S more stays within C - K / R - K (no division)
  // next_kernel_row: end of a kernel row (not the last tap), so row_ptr drops one image row
  assign first_tap = (w_addr == 0);
  assign last_tap = (w_addr == K * K - 1);
  assign last_kernel_col = (col_offset == K - 1);
  assign more_cols = (S <= (C - K) - win_col);
  assign more_rows = (S <= (R - K) - win_row);
  assign drain_done = !read_valid_d;
  assign next_kernel_row = issue_read && last_kernel_col && !last_tap;
  assign next_window = window_base + S;
  assign next_row_base = output_row_base + row_stride;
  assign X_read_addr = row_ptr + col_offset;
  assign W_read_addr = w_addr;

  //-------------------------------------------read counters-------------------------------------------//
  // read_valid_d = issue_read delayed one cycle to match the memory read
  // w_addr walks 0 to K*K-1, col_offset walks 0 to K - 1, both wrap
  always_ff @(posedge clk) begin
    if (reset) begin
      read_valid_d <= '0;
      w_addr <= '0;
      col_offset <= '0;
    end else begin
      read_valid_d <= issue_read;

      if (issue_read) begin
        w_addr <= last_tap ? '0 : w_addr + 1'b1;
        col_offset <= last_kernel_col ? '0 : col_offset + 1'b1;
      end
    end
  end

  //-------------------------------window base registers-------------------------------//
  //X address = row_ptr + col_offset
  // next_window / next_row_base are computed once and loaded into every base reg on the same edge.
  // (regs on the same edge only see eachother's old values), cleared after each convolution
  always_ff @(posedge clk) begin
    if (reset || compute_finished) begin
      output_row_base <= '0;
      window_base <= '0;
      row_ptr <= '0;
      win_row <= '0;
      win_col <= '0;
    end else if (next_stamp) begin
      window_base <= next_window;
      row_ptr <= next_window;
      win_col <= win_col + S;
    end else if (next_stamp_row) begin
      output_row_base <= next_row_base;
      window_base <= next_row_base;
      row_ptr <= next_row_base;
      win_row <= win_row + S;
      win_col <= '0;
    end else if (next_kernel_row) begin
      row_ptr <= row_ptr + C;
    end
  end

  //-------------------------------------------stride setup-------------------------------------------//
  // the first accepted word of each load carries new_W and S
  assign new_W = INPUT_TUSER[0];
  assign TUSER_S = INPUT_TUSER[S_BITS:1];
  assign first_transfer = !first_word_seen && INPUT_TVALID && INPUT_TREADY;
  assign start_stride = first_transfer && new_W;
  assign stride_busy = (stride_left != 0);
  assign step_stride = stride_busy;

  always_ff @(posedge clk) begin
    if (reset || compute_finished) first_word_seen <= 1'b0;
    else if (first_transfer) first_word_seen <= 1'b1;
  end

  //-------------------------------------------row stride-------------------------------------------//
  // row_stride = S*C with no multiplier, add C once per clock for S clocks while the inputs load
  // only restarts when new_W = 1, so new_W = 0 keeps the old stride
  always_ff @(posedge clk) begin
    if (reset) begin
      stride_left <= '0;
      row_stride  <= '0;
    end else if (start_stride) begin
      stride_left <= TUSER_S;
      row_stride  <= '0;
    end else if (step_stride) begin
      stride_left <= stride_left - 1'b1;
      row_stride  <= row_stride + C;
    end
  end
endmodule
