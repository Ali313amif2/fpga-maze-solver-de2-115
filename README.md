# Hardware Maze Solver Robot on FPGA (Altera DE2-115)

A pure-hardware RTL implementation of an autonomous **16×16 Maze Solver Robot** on the **Altera DE2-115 (Cyclone IV EP4CE115F29C7)** FPGA board. Built entirely in Verilog HDL—with no soft-core CPU (Nios II), OS, or host PC processing—the system computes the guaranteed shortest path using hardware **Breadth-First Search (BFS)** in under 21 µs and renders real-time robot navigation over **640×480 @ 60Hz VGA**.

## Key Features
- **Pure-Hardware BFS Engine:** 8-state FSM with hardware FIFO queue (`256×8-bit`), single-cycle clearable visited/path bitmaps, and parent-direction backtracking.
- **VGA 640×480 @ 60Hz Display:** Centered 480×480 playfield (`30×30 px` per cell) with color-coded walls (Black), open paths (White), Start (Green), Goal (Red), shortest path (Yellow/Blue), and a circular animated robot sprite.
- **4 Built-in Mazes:** Dual-port M9K ROM (`mazes.mif`) with instant switching via board switches.
- **Interactive Controls & Metrics:** Variable robot animation speed, pause/resume, manual single-step mode, and live decimal readouts on 7-segment displays (`HEX0..HEX5`).

## Board Controls (DE2-115)
| Control / Display | Function |
| :--- | :--- |
| `KEY[0]` | Active-low System Reset (auto-starts solving) |
| `KEY[1]` | Re-solve & Restart Robot Animation |
| `KEY[2]` | Pause / Resume Robot Movement |
| `KEY[3]` | Manual Single-Step (when paused) |
| `SW[1:0]` | Select Maze (`00`–`11`) — triggers instant re-solve |
| `SW[3:2]` | Robot Speed (`00`: 2 steps/s → `11`: 20 steps/s) |
| `SW[4]` | Path Color (`0`: Yellow, `1`: Blue) |
| `HEX2..HEX0` | Shortest Path Length (Decimal) |
| `HEX5..HEX3` | Total Visited Nodes (Decimal) |
| `LEDG[3:0]` | Status: Paused, Reached Goal, Path Found, Solve Done |

## Repository Structure
```text
├── 01_RTL_Verilog/             # Synthesizable Verilog modules (Top: top_maze_solver_de2_115.v)
├── 02_Memory_and_Constraints/  # mazes.mif & DE2_115_pin_assignments.qsf
├── 03_Simulation_ModelSim/     # Testbench (tb_maze_solver.v) & run_modelsim.do
└── 04_Report_and_Diagrams/     # Architecture diagrams, ModelSim waveform, VGA preview & report
```

## Simulation & Synthesis

### ModelSim-Altera
```tcl
do 03_Simulation_ModelSim/run_modelsim.do
```
*Verified results across all 4 ROM mazes (50 MHz clock):*
- **Maze 0:** Path = `30` steps | Visited = `109` cells | `19.50 µs`
- **Maze 1:** Path = `30` steps | Visited = `78` cells | `14.28 µs`
- **Maze 2:** Path = `96` steps | Visited = `103` cells | `20.14 µs`
- **Maze 3:** Path = `36` steps | Visited = `85` cells | `15.44 µs`

### Altera Quartus II / Prime
1. Create a project targeting **Cyclone IV E (`EP4CE115F29C7`)**.
2. Add all files in `01_RTL_Verilog/` and set `top_maze_solver_de2_115` as the Top-Level Entity.
3. Import pin assignments from `02_Memory_and_Constraints/DE2_115_pin_assignments.qsf`.
4. Compile and program the generated `.sof` file onto the DE2-115 board.

## Architecture & Simulation Preview
![Block Diagram](04_Report_and_Diagrams/images/block_diagram.png)
![FSM Diagram](04_Report_and_Diagrams/images/fsm_diagram.png)
![ModelSim Waveform](04_Report_and_Diagrams/images/modelsim_waveform.png)
![VGA Preview](04_Report_and_Diagrams/images/vga_simulation_preview.png)
