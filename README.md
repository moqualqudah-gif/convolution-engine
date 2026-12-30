# 2D Convolution Engine

A 2D convolution engine in SystemVerilog with AXI-Stream input and output. The data width, input size, and kernel size are parameters. The stride and output shift are set at run time.

I built two versions for ESE 507 (Advanced Digital System Design) at Stony Brook University:

- **`baseline/`**: one pipelined multiply-accumulate unit that computes each output one product at a time.
- **`parallel/`**: K × K multipliers and a pipelined adder tree that process a whole window at once.

## How the parallel version works

- **Line buffers** hold the last K − 1 rows, so it starts computing while the input is still loading.
- **Retiming** lets the synthesis tool move registers through the multipliers. This gave shorter clock periods than a three-stage DesignWare multiplier in all three configurations.
- **Stopping safely:** the retimed registers have no enable, so the pipeline cannot pause. The design stops taking input when the output FIFO only has room for results already in the pipeline.

## Results

Synthesized in Synopsys Design Compiler at the shortest clock period that met timing.

| Configuration | Baseline clock | Parallel clock | Baseline area | Parallel area |
|---|---|---|---|---|
| 12-bit, 9 × 8 input, 5 × 5 kernel | 1.15 ns | 0.65 ns | 11,286 µm² | 52,627 µm² |
| 18-bit, 9 × 8 input, 5 × 5 kernel | 1.40 ns | 0.85 ns | 17,356 µm² | 86,631 µm² |
| 24-bit, 16 × 17 input, 9 × 9 kernel | 1.65 ns | 1.45 ns | 66,897 µm² | 391,835 µm² |

- **Throughput:** about 5.2x the baseline in the 18-bit and 24-bit configurations, with data arriving every cycle.
- **Area:** 4.7x to 5.9x the baseline.
- **Energy:** the parallel version is not always better. With data every cycle, it used 22% less energy per convolution at 24 bits but 1.57x more at 18 bits.

Both versions passed simulation in QuestaSim with no errors, at 10,000 convolutions per test case, including slow and stalled streams.

## What is not included

The course provided the testbench, a `memory` module, and the output FIFO (`fifo_out`, which I changed to report its free slots). Those are not mine to publish, so this repository will not compile on its own.
