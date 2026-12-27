# AXI4 Full-Duplex DMA Controller & AXI4 RAM RTL IP Cores

[![Language](https://img.shields.io/badge/Language-Verilog--2001-blue)](https://en.wikipedia.org/wiki/Verilog)
[![Protocol](https://img.shields.io/badge/Protocol-AXI4%20%7C%20AXI4--Stream-orange.svg)](https://developer.arm.com/documentation/ihi0022/h)
[![Verification](https://img.shields.io/badge/UVM%201800.2-100%25%20Functional%20%7C%2097.13%25%20Block-brightgreen.svg)](https://github.com/akshansh-05/axi4_vip)
[![Synthesis](docs/badges/synthesis.svg)](#verification--pre-layout-synthesis-summary)
[![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

## Overview

This repository contains the synthesizable **Verilog-2001 RTL** for a **Full-Duplex AXI4 Direct Memory Access (DMA) Controller** (`axi_dma`) and an **AXI4 Memory-Mapped RAM Slave** (`axi_ram`), building upon Alex Forencich's MIT-licensed open-source [`verilog-axi`](https://github.com/alexforencich/verilog-axi) core. Acting as a protocol-translation bridge between a 32-bit AMBA AXI4 Memory-Mapped interconnect and independent 32-bit ingress/egress AXI4-Stream channels, the DMA executes concurrent Memory-Mapped-to-Stream (MM2S) reads and Stream-to-Memory-Mapped (S2MM) writes without shared-arbiter stalls.

Following an independent IEEE 1800.2 UVM verification audit and pre-layout logic synthesis in Cadence Genus (companion repository [`axi4_vip`](https://github.com/akshansh-05/axi4_vip)), this RTL incorporates two verification-driven modifications.
1. **Top-Level Sideband Pruning (`axi_dma.v`).** Pruned six unused AXI4 lock, cache, and protection sideband outputs (`AWLOCK`, `AWCACHE`, `AWPROT`, `ARLOCK`, `ARCACHE`, `ARPROT`).
2. **Defect D1 Stream-Drain Fix (`axi_dma_rd.v`).** Gated MM2S completion status retirement until internal pipeline buffers drain and the final `TLAST && TREADY` handshake completes.

### Project Snapshot

| Aspect | Summary |
|---|---|
| Design Language | Synthesizable Verilog-2001 (`2,438` lines across `4` RTL files) |
| Architecture | Full-duplex 32-bit AXI4 DMA (`MM2S` + `S2MM`) and AXI4 RAM slave |
| Key Compliance | ARM Rule A3.4.1 `4KB` clamping, unaligned barrel shifting, dynamic `WSTRB` |
| Verification Audit | IEEE 1800.2 UVM ([`axi4_vip`](https://github.com/akshansh-05/axi4_vip)), `21` tests (`55` sub-scenarios) |
| Defect Found & Fixed | Defect D1 premature `s_valid` completion under egress backpressure |
| Coverage Closure | `100.0%` Functional (`172/172`), `100.0%` FSM (`21/21`), `97.13%` Block |
| Pre-Layout Synthesis | Cadence Genus 20.11, `166.67 MHz`, `+836.1 ps` WNS, `0` DRVs |

### Credits
| Role | Details |
|---|---|
| Verification & Audit Author | Akshansh Chaurasia |
| Supervisor | Dr. Rakesh Palisetty |
| Affiliation | Department of Electrical Engineering, Shiv Nadar University, Greater Noida, India |

---

## Repository Structure

```text
axi4_rtl/
├── axi_master_rtl/
│   ├── axi_dma.v                              # Top-level full-duplex AXI4 DMA wrapper (sideband pruned)
│   ├── axi_dma_rd.v                           # MM2S Read Engine (dual FSMs, barrel shifter, Defect D1 fix)
│   └── axi_dma_wr.v                           # S2MM Write Engine (5-state FSM, skid FIFO, WSTRB gen)
├── axi_slave_rtl/
│   └── axi_ram.v                              # Synthesizable AXI4 RAM Slave (independent RD/WR FSMs)
├── docs/
│   ├── figures/
│   │   ├── fig1_dma_microarchitecture.png     # Top-level DMA subsystem microarchitecture
│   │   ├── fig6a_status_bug_waveform.png      # Defect D1 baseline premature status waveform
│   │   ├── fig6b_status_fixed_waveform.png    # Defect D1 rectified stream-drain waveform
│   │   └── genus_synthesized_schematic.png    # Cadence Genus synthesized schematic
│   ├── dma_rtl_microarch_spec.md              # Microarchitectural specification & Defect D1 notes
│   ├── dma_uvm_env_spec.md                    # UVM environment & integration specification
│   ├── dma_scoreboard_doc.md                  # 5-stage algorithmic scoreboard specification
│   ├── axi_dma_synthesis_report.md            # Cadence Genus pre-layout synthesis report
│   └── IHI0022H_amba_axi_protocol_spec.pdf    # ARM AMBA AXI4 Protocol Specification (Issue H)
├── view_netlist.tcl                           # Post-synthesis netlist inspection script
└── README.md
```

---

## System Microarchitecture

![Top-Level Full-Duplex AXI4 DMA Subsystem Microarchitecture](docs/figures/fig1_dma_microarchitecture.png)

### 1. `axi_dma.v` (Top-Level Full-Duplex Wrapper)
Instantiates decoupled MM2S (`axi_dma_rd`) and S2MM (`axi_dma_wr`) engines with independent descriptor, status, and AXI4-Stream ports sharing the AXI4 Memory-Mapped master interface.
- **Zero-Bubble Full-Duplex Concurrency.** Read (`AR`/`R`) and write (`AW`/`W`/`B`) paths operate independently with isolated tag namespaces and address-clamping logic.
- **Global Controls.** Independent `read_enable`, `write_enable`, and `write_abort` controls.

### 2. `axi_dma_rd.v` (MM2S Read Engine)
Fetches blocks from memory (`m_axi_ar*` / `m_axi_r*`) and streams them out on `m_axis_read_data_*`.
- **Read Command FSM (`AXI_STATE_IDLE`, `AXI_STATE_START`).** Accepts `s_axis_read_desc_*` commands, splits transfers into bursts of at most `AXI_MAX_BURST_LEN` (`16` beats), and clamps bursts at `4KB` page boundaries.
- **Read Data FSM & Barrel Shifter (`AXIS_STATE_IDLE`, `AXIS_STATE_READ`).** Uses `addr[1:0]` to strip unaligned leading bytes, packs valid bytes into contiguous 32-bit egress words, drives `TKEEP` byte masks on partial tail beats, and asserts `TLAST` on the final beat.
- **Output FIFO & Defect D1 Stream-Drain Fix.** A half-full throttled output FIFO absorbs downstream `TREADY` stalls with registered outputs, while `m_axis_read_desc_status_valid` is held until the final `TLAST && TREADY` handshake retires.

### 3. `axi_dma_wr.v` (S2MM Write Engine)
Consumes `s_axis_write_data_*` packets and commits them to memory (`m_axi_aw*` / `m_axi_w*` / `m_axi_b*`).
- **5-State Write FSM.** `STATE_IDLE`, `STATE_START`, `STATE_WRITE`, `STATE_FINISH_BURST` (pads remaining committed beats with `WSTRB = 4'b0000` on early `TLAST` truncation), and `STATE_DROP_DATA` (drains excess stream beats beyond descriptor length without hanging the source).
- **2-Stage Skid Pipeline & Output FIFO.** Absorbs downstream `m_axi_wready` stalls without dropping incoming stream beats.
- **Dynamic `WSTRB` Masking & 32-Entry Status FIFO.** Masks unaligned first/last byte lanes so neighboring memory words remain untouched, tracks up to 32 in-flight write bursts via an internal credit counter, and retires actual transferred byte count and tag upon `B` responses.

### 4. Hardware 4KB Page-Boundary Clamping (ARM Rule A3.4.1)
Both engines compute remaining bytes to the next `4KB` boundary (`B_pg = 4096 - addr[11:0]`) and clamp every burst as follows.
```text
n     = min(rem_len, B_pg, 64 - addr[1:0])
AxLEN = ceil((addr[1:0] + n) / 4) - 1
```
Any transfer crossing a `4KB` edge is automatically split into one burst ending at the boundary and a second starting on the next page.

### 5. `axi_ram.v` (Synthesizable AXI4 Slave Memory)
- Independent Read (`READ_STATE_IDLE`, `READ_STATE_BURST`) and Write (`WRITE_STATE_IDLE`, `WRITE_STATE_BURST`, `WRITE_STATE_RESP`) FSMs with byte-granular `s_axi_wstrb` support and optional `PIPELINE_OUTPUT` register stage.

---

## Key Parameters & Interfaces

| Parameter | Default | Audited Config | Description |
|---|---|---|---|
| `AXI_DATA_WIDTH` | `32` | `32` | AXI4 Memory-Mapped data bus width (bits) |
| `AXI_ADDR_WIDTH` | `16` | `16` | AXI4 address bus width (bits) |
| `AXI_STRB_WIDTH` | `AXI_DATA_WIDTH/8` | `4` | Write-strobe byte-enable width (bytes) |
| `AXI_ID_WIDTH` | `8` | `8` | AXI4 transaction ID width (`ARID`/`AWID` tied to `0`) |
| `AXI_MAX_BURST_LEN` | `16` | `16` | Maximum beats per AXI4 burst (`64` B max span) |
| `AXIS_DATA_WIDTH` | `AXI_DATA_WIDTH` | `32` | AXI4-Stream data bus width (bits) |
| `LEN_WIDTH` | `20` | `20` | Descriptor transfer length width (bits) |
| `TAG_WIDTH` | `8` | `8` | Descriptor tracking tag width (bits) |
| `ENABLE_UNALIGNED` | `0` | `1` | Enables unaligned barrel shifting and byte masking |
| `PIPELINE_OUTPUT` | `0` | `0` | (`axi_ram`) Adds pipeline register on RAM read output |

| Interface | Direction (DMA) | Key Signals | Function |
|---|---|---|---|
| **System & Control** | Input | `clk`, `rst`, `read_enable`, `write_enable`, `write_abort` | Synchronous active-high reset and channel enables |
| **Read Descriptor / Status** | In / Out | `s_axis_read_desc_{addr,len,tag,valid,ready}`, `m_axis_read_desc_status_{tag,error,valid}` | MM2S command handshake and completion tag/error |
| **Write Descriptor / Status** | In / Out | `s_axis_write_desc_{addr,len,tag,valid,ready}`, `m_axis_write_desc_status_{len,tag,error,valid}` | S2MM command handshake and actual written byte count |
| **AXI4-Stream Egress / Ingress** | Out / In | `m_axis_read_data_{tdata,tkeep,tvalid,tready,tlast}`, `s_axis_write_data_{tdata,tkeep,tvalid,tready,tlast}` | Decoupled 32-bit streaming datapaths |
| **AXI4 MM Master** | Master | `m_axi_{ar*,r*,aw*,w*,b*}` | Shared 32-bit AXI4 memory-mapped interface |

---

## Defect D1 Discovery & Rectification

Testing the baseline RTL under downstream egress backpressure (`tready = 0`) exposed a protocol hazard in `axi_dma_rd.v`, where completion (`s_valid`) pulsed immediately after `m_axi_rlast` at `t = 1035 ns`, while `9 of 16` stream beats remained buffered across the stall. That was `110 ns` (`11` clock cycles at `100 MHz`) before `_tlast` asserted at `t = 1145 ns` and `120 ns` (`12` clock cycles) before the final handshake retired at `t = 1155 ns`. Software observing that premature pulse could treat the transfer as delivered while beats were still buffered inside the DMA.

| Baseline Core (`t = 1035 ns` premature `s_valid`) | Rectified Core (`t = 275 ns` synchronized drain) |
|---|---|
| ![Defect D1 Baseline Waveform](docs/figures/fig6a_status_bug_waveform.png) | ![Defect D1 Rectified Waveform](docs/figures/fig6b_status_fixed_waveform.png) |

Gating `axi_dma_rd.v` status retirement until the burst finishes, output buffers empty, and the final `TLAST && TREADY` handshake completes eliminated the hazard.

---

## Verification & Pre-Layout Synthesis Summary

All UVM 1800.2 VIPs, regression scripts, coverage databases, and synthesis reports live in the companion [`axi4_vip`](https://github.com/akshansh-05/axi4_vip) repository.

- **UVM 1800.2 Verification (Cadence Xcelium / IMC).**
  - **21-Scenario vPlan (`55` sub-scenarios).** 6 MM2S Read + 11 S2MM Write + 4 Orthogonal Concurrency tests.
  - **Coverage Closure.** **100.0%** Functional (`172/172` bins, 12 covergroups), **100.0%** FSM (`21/21` states + arcs), **97.13%** Post-Waiver Block (`203/209`), **94.51%** Expression (`86/91`), **92.43%** Toggle (`1490/1612`), **94.69%** Code Avg, **97.35%** Overall Avg.
- **Pre-Layout Logic Synthesis (Cadence Genus 20.11, `tutorial.lib`, `AL_LARGE` wireload, unspecified node, vectorless).**
  - **Target Clock.** `166.67 MHz` (`Tclk = 6.000 ns`, `100 ps` uncertainty, `1.200 ns` I/O delays).
  - **Timing.** `+0.836 ns` WNS (`+836.1 ps`, 13.9% margin), `0.000 ns` TNS, `Fmax = 193.65 MHz` (`Tmin = 5.164 ns`, 32-stage critical path `4.964 ns` from ingress stream byte-enable to status FIFO length register).
  - **Library-Specific Estimates.** `54,612.0 um²` total cell area (`63.45%` S2MM, `36.55%` MM2S, and `51.1%` sequential area), `30,749` cells (`4,652` sequential = `15.1%`, `26,097` combinational), `150.86 mW` vectorless dynamic switching power (`0` DRVs, `0` unmapped latches).

![Cadence Genus Synthesized Gate-Level Schematic (axi_dma)](docs/figures/genus_synthesized_schematic.png)

---

## Documentation Index

| Document | Contents |
|---|---|
| [`docs/dma_rtl_microarch_spec.md`](docs/dma_rtl_microarch_spec.md) | Detailed MM2S, S2MM, and Defect D1 microarchitectural specification |
| [`docs/dma_uvm_env_spec.md`](docs/dma_uvm_env_spec.md) | UVM environment integration and verification topology overview |
| [`docs/dma_scoreboard_doc.md`](docs/dma_scoreboard_doc.md) | Five-stage autonomous scoreboard design and protocol invariants |
| [`docs/axi_dma_synthesis_report.md`](docs/axi_dma_synthesis_report.md) | Cadence Genus 20.11 pre-layout timing, area, and power report |
| [`axi4_vip`](https://github.com/akshansh-05/axi4_vip) | Companion UVM verification suite, VIP packages, vPlan, and waivers |

---

## License

Released under the **MIT License**.
