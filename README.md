# AXI4 Full-Duplex DMA Controller & AXI4 RAM RTL IP Cores

[![Language](https://img.shields.io/badge/Language-Verilog--2001-blue.svg)](https://en.wikipedia.org/wiki/Verilog)
[![Protocol](https://img.shields.io/badge/Protocol-AXI4%20%7C%20AXI4--Stream-orange.svg)](https://developer.arm.com/documentation/ihi0022/e)
[![Verification](https://img.shields.io/badge/UVM%201800.2-100%25%20Functional%20%7C%2097.13%25%20Block-brightgreen.svg)](https://github.com/akshansh-05/axi4_vip)
[![Synthesis](https://img.shields.io/badge/Cadence%20Genus-166.67%20MHz%20%7C%2054.61%20kGE-informational.svg)]()
[![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

## Overview

This repository provides the synthesizable **Verilog-2001 RTL implementation** of a **Full-Duplex AXI4 Direct Memory Access (DMA) Controller** (`axi_dma`) and an **AXI4 Memory-Mapped RAM Slave Core** (`axi_ram`). Acting as a protocol-translation bridge between 32-bit AMBA AXI4 Memory-Mapped interconnects and independent 32-bit ingress/egress AXI4-Stream channels, the DMA executes simultaneous Memory-to-Stream (MM2S) reads and Stream-to-Memory (S2MM) writes without shared-arbiter stalls or bus-turnaround bubbles.

Following an independent IEEE 1800.2 UVM 1800.2 verification audit and ASIC logic synthesis in Cadence Genus (companion verification repository: [`axi4_vip`](https://github.com/akshansh-05/axi4_vip)), this RTL includes the **Defect D1 rectification** in `axi_dma_rd.v`, eliminating premature completion status retirement under downstream stream backpressure.

### Credits
- **Author:** Akshansh Chaurasia
- **Supervisor:** Dr. Rakesh Palisetty
- **Affiliation:** Department of Electrical Engineering, Shiv Nadar University, Greater Noida, India

---

## Repository Structure

```text
axi4_rtl/
├── axi_master_rtl/
│   ├── axi_dma.v                              # Top-level full-duplex AXI4 DMA wrapper
│   ├── axi_dma_rd.v                           # MM2S Read Engine (dual FSMs, barrel shifter, Defect D1 fix)
│   └── axi_dma_wr.v                           # S2MM Write Engine (5-state FSM, 2-cycle skid FIFO, WSTRB gen)
├── axi_slave_rtl/
│   └── axi_ram.v                              # Synthesizable AXI4 RAM Slave (independent RD/WR FSMs)
├── docs/
│   ├── figures/
│   │   ├── fig1_dma_microarchitecture.png     # Top-level DMA subsystem microarchitecture
│   │   ├── fig6a_status_bug_waveform.png      # Defect D1 baseline premature status waveform
│   │   └── fig6b_status_fixed_waveform.png    # Defect D1 rectified stream-drain waveform
│   ├── dma_rtl_microarch_spec.md              # Microarchitectural specification & Defect D1 notes
│   ├── dma_uvm_env_spec.md                    # UVM environment & integration specification
│   ├── dma_scoreboard_doc.md                  # 5-stage algorithmic scoreboard specification
│   ├── axi_dma_synthesis_report.md            # Cadence Genus synthesis sign-off report
│   └── IHI0022H_amba_axi_protocol_spec.pdf    # ARM AMBA AXI4 Protocol Specification (Issue H)
├── view_netlist.tcl                           # Post-synthesis netlist inspection script
└── README.md
```

---

## System Microarchitecture

![Top-Level Full-Duplex AXI4 DMA Subsystem Microarchitecture](docs/figures/fig1_dma_microarchitecture.png)

### 1. `axi_dma.v` (Top-Level Full-Duplex DMA Wrapper)
`axi_dma` instantiates decoupled MM2S (`axi_dma_rd`) and S2MM (`axi_dma_wr`) engines with independent descriptor, status, and stream ports sharing the AXI4 Memory-Mapped master interface:
- **Zero-Bubble Full-Duplex Concurrency:** Read (`AR`/`R`) and write (`AW`/`W`/`B`) channels operate independently with separate tag namespaces and address calculation paths.
- **Global Controls:** Independent `read_enable`, `write_enable`, and emergency `write_abort` controls.

### 2. `axi_dma_rd.v` (MM2S Read Engine)
Fetches blocks from memory (`m_axi_ar*` / `m_axi_r*`) and streams them out on `m_axis_read_data_*`:
- **Read Command FSM:** Accepts `s_axis_read_desc_*` commands, splits transfers into bursts of at most `AXI_MAX_BURST_LEN` (16 beats), and clamps bursts at 4KB page boundaries.
- **Read Data FSM & Barrel Shifter:** Uses `addr[1:0]` to strip unused leading bytes on unaligned starts, packs valid bytes into contiguous 32-bit egress words, drives `TKEEP` byte masks, and asserts `TLAST` on the final beat.
- **Rectified Defect D1 (Stream-Drain Barrier):** Holds `m_axis_read_desc_status_valid` until the memory burst completes (`m_axi_rlast`), internal pipeline registers drain, and the final egress beat handshakes with `TLAST` and `TREADY`.

### 3. `axi_dma_wr.v` (S2MM Write Engine)
Consumes `s_axis_write_data_*` packets and commits them to memory (`m_axi_aw*` / `m_axi_w*` / `m_axi_b*`):
- **5-State Write FSM:** Transitions cleanly across `IDLE`, `ADDR`, `WRITE`, `RESP`, and `DONE`.
- **2-Cycle Skid Buffer:** Absorbs downstream memory stalls (`m_axi_wready = 0`) into a two-stage register buffer before deasserting `s_axis_write_data_tready`, guaranteeing zero dropped beats.
- **Dynamic `WSTRB` Masking:** Generates leading/trailing write-strobe masks for unaligned start/end offsets so adjacent memory bytes remain untouched.
- **Early Termination & Excess Drain:** Pads remaining committed beats with `WSTRB = 0` on premature `TLAST` (reporting actual transferred bytes) and drains excess stream beats beyond descriptor length without bus deadlock.

### 4. Hardware 4KB Page Boundary Clamping (ARM AXI4 Rule A3.4.1)
Both engines compute remaining bytes to the next 4KB physical boundary (`B_pg = 4096 - addr[11:0]`) and cap each burst length combinationaly:
```text
AxLEN = min(16, ceil(rem_len / 4), ceil(B_pg / 4)) - 1
```
Any transfer crossing a 4KB boundary is automatically split into one burst ending at the boundary and a subsequent burst starting on the next page.

### 5. `axi_ram.v` (Synthesizable AXI4 Slave Memory)
- Independent Read (`READ_STATE_IDLE`, `READ_STATE_BURST`) and Write (`WRITE_STATE_IDLE`, `WRITE_STATE_BURST`, `WRITE_STATE_RESP`) FSMs.
- Byte-granular `s_axi_wstrb` support and optional `PIPELINE_OUTPUT` register stage for high-frequency closure.

---

## Parameter & Interface Specifications

### Key Parameters

| Parameter | Default | Audited Config | Description |
|---|---|---|---|
| `AXI_DATA_WIDTH` | `32` | `32` | AXI4 Memory-Mapped data bus width (bits) |
| `AXI_ADDR_WIDTH` | `16` | `16` | AXI4 address bus width (bits) |
| `AXI_STRB_WIDTH` | `AXI_DATA_WIDTH/8` | `4` | Write-strobe byte-enable width (bytes) |
| `AXI_ID_WIDTH` | `8` | `8` | AXI4 transaction ID width (bits) |
| `AXI_MAX_BURST_LEN` | `16` | `16` | Maximum beats per AXI4 burst |
| `AXIS_DATA_WIDTH` | `AXI_DATA_WIDTH` | `32` | AXI4-Stream data bus width (bits) |
| `LEN_WIDTH` | `20` | `20` | Descriptor transfer length width (bits) |
| `TAG_WIDTH` | `8` | `8` | Descriptor tracking tag width (bits) |
| `ENABLE_UNALIGNED` | `0` | `1` | Enables unaligned barrel shifting and byte masking |
| `PIPELINE_OUTPUT` | `0` | `0` | (`axi_ram`) Adds pipeline register on RAM read output |

### Interface Groups

| Interface | Direction (DMA) | Key Signals | Function |
|---|---|---|---|
| **System & Control** | Input | `clk`, `rst`, `read_enable`, `write_enable`, `write_abort` | Synchronous active-high reset and channel enables |
| **Read Descriptor** | Input | `s_axis_read_desc_{addr,len,tag,valid,ready}` | MM2S transfer command handshake |
| **Read Status** | Output | `m_axis_read_desc_status_{tag,error,valid}` | MM2S completion tag and AXI response status |
| **Write Descriptor** | Input | `s_axis_write_desc_{addr,len,tag,valid,ready}` | S2MM transfer command handshake |
| **Write Status** | Output | `m_axis_write_desc_status_{len,tag,error,valid}` | S2MM completion byte count, tag, and error |
| **AXI4-Stream Egress** | Output | `m_axis_read_data_{tdata,tkeep,tvalid,tready,tlast}` | MM2S outgoing stream |
| **AXI4-Stream Ingress** | Input | `s_axis_write_data_{tdata,tkeep,tvalid,tready,tlast}` | S2MM incoming stream |
| **AXI4 MM Master** | Master | `m_axi_{ar*,r*,aw*,w*,b*}` | Shared 32-bit AXI4 memory-mapped interface |

---

## Defect D1 Audit & Rectification

Testing the baseline RTL under egress stream backpressure (`tready = 0`) exposed a critical protocol hazard in `axi_dma_rd.v`: completion (`s_valid`) pulsed immediately after `m_axi_rlast` even when downstream backpressure trapped the last 8 of 16 beats inside internal pipeline registers for 110 ns (18 clock cycles). In a real SoC, software observing premature completion could overwrite the source memory buffer before stream drain finished.

| Baseline Core (`t ≈ 1020 ns` premature `s_valid`) | Rectified Core (`t = 275 ns` synchronized drain) |
|---|---|
| ![Defect D1 Baseline Waveform](docs/figures/fig6a_status_bug_waveform.png) | ![Defect D1 Rectified Waveform](docs/figures/fig6b_status_fixed_waveform.png) |

Gating `axi_dma_rd.v` status retirement until the memory burst finishes, internal buffers drain, and the final `TLAST`/`TREADY` stream handshake completes eliminated the hazard.

---

## Verification & ASIC Synthesis Sign-Off

All verification collateral, UVM 1800.2 VIPs, coverage databases, and synthesis scripts live in the companion [`axi4_vip`](https://github.com/akshansh-05/axi4_vip) repository.

- **UVM 1800.2 Verification (Cadence Xcelium / IMC):**
  - **21-Scenario vPlan:** 6 MM2S Read + 11 S2MM Write + 4 Orthogonal Concurrency tests
  - **Coverage Closure:** **100.0%** Functional (`172/172` bins, 12 covergroups), **100.0%** FSM (`21/21`), **97.13%** Post-Waiver Block, **94.51%** Expression, **92.43%** Toggle (**97.35%** Overall Avg)
- **ASIC Logic Synthesis (Cadence Genus 20.11, `tech.lib`, 1.1 V, 25 °C):**
  - **Target Clock:** `166.67 MHz` (`Tclk = 6.000 ns`)
  - **Timing:** `+0.836 ns` WNS (`+836.1 ps`, 13.9% margin), `0.000 ns` TNS, `Fmax = 193.65 MHz` (`Tmin = 5.164 ns` critical path through S2MM skid buffer control, barrel shifter, and `WSTRB` logic)
  - **Area & Cells:** `54,612 um²` (`54.61 kGE`) / `30,749` cells
  - **Power (Peak Full-Duplex):** `150.86 mW` dynamic, `0.84 mW` leakage, `151.70 mW` total
  - **Cleanliness:** `0` DRVs, `0` unmapped latches

![Cadence Genus Synthesized Gate-Level Schematic (axi_dma)](docs/figures/genus_synthesized_schematic.png)

---

## License

Released under the **MIT License**.
