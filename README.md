# AXI4 Full-Duplex DMA Controller & AXI4 RAM RTL IP Cores

[![Language](https://img.shields.io/badge/Language-Verilog--2001-blue.svg)](https://en.wikipedia.org/wiki/Verilog)
[![Protocol](https://img.shields.io/badge/Protocol-AXI4%20%7C%20AXI4--Stream-orange.svg)](https://developer.arm.com/documentation/ihi0022/e)
[![Verification](https://img.shields.io/badge/UVM%201800.2-100%25%20Functional%20%7C%2097.13%25%20Block-brightgreen.svg)]()
[![Synthesis](https://img.shields.io/badge/Cadence%20Genus-166.67%20MHz%20%7C%2054.61%20kGE-informational.svg)]()

## Overview

This repository contains the synthesizable Verilog-2001 RTL implementation of a **full-duplex AXI4 Direct Memory Access (DMA) Controller** (`axi_dma`) and an **AXI4 Memory-Mapped RAM Slave Core** (`axi_ram`). The DMA subsystem bridges 32-bit AMBA AXI4 Memory-Mapped interconnects with independent 32-bit ingress and egress AXI4-Stream channels, supporting simultaneous read (MM2S) and write (S2MM) transfers without bus-turnaround bubbles.

Following an independent IEEE 1800.2 UVM verification audit and ASIC logic synthesis in Cadence Genus (companion repository: `axi4_vip`), this RTL incorporates the **Defect D1 rectification** in `axi_dma_rd.v`, eliminating premature status retirement under downstream stream backpressure.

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
│   ├── dma_rtl_microarch_spec.md              # Microarchitectural specification & Defect D1 notes
│   ├── dma_uvm_env_spec.md                    # UVM environment & integration specification
│   ├── dma_scoreboard_doc.md                  # 5-stage algorithmic scoreboard specification
│   ├── axi_dma_synthesis_report.md            # Cadence Genus synthesis sign-off report
│   └── IHI0022H_amba_axi_protocol_spec.pdf    # ARM AMBA AXI4 Protocol Specification (Issue H)
└── view_netlist.tcl                           # Post-synthesis netlist inspection script
```

---

## Microarchitecture

```text
                       +---------------------------------------------------+
                       |              axi_dma.v (Full-Duplex)              |
                       |                                                   |
  desc_rd_if --------->|  +------------------+     +--------------------+  |---------> m_axis_if (Egress)
                       |  |   axi_dma_rd     |     |    axi_dma_wr      |  |
  desc_wr_if --------->|  |  MM2S Read Eng.  |     |  S2MM Write Eng.   |  |<--------- s_axis_if (Ingress)
                       |  |  - Dual Read FSM |     |  - 5-State WR FSM  |  |
                       |  |  - Barrel Shift  |     |  - 2-Cycle Skid    |  |
                       |  |  - 4KB Clamp     |     |  - WSTRB + 4KB     |  |
                       |  +--------+---------+     +---------+----------+  |
                       +-----------|-------------------------|-------------+
                                   | AXI4 AR/R               | AXI4 AW/W/B
                                   v                         v
                       +---------------------------------------------------+
                       |        Shared AXI4 Interconnect / axi_ram.v       |
                       +---------------------------------------------------+
```

### Key RTL Modules

1. **`axi_dma.v` (Top-Level Full-Duplex DMA)**
   - Instantiates decoupled MM2S (`axi_dma_rd`) and S2MM (`axi_dma_wr`) datapaths with independent descriptor, status, and AXI4-Stream ports.
   - Supports simultaneous concurrent read and write transactions without shared-arbiter stalls.

2. **`axi_dma_rd.v` (MM2S Read Engine)**
   - **Dual Loosely Coupled FSMs:** Read Command FSM issues bursts up to 16 beats; Read Data FSM aligns memory words via a combinational barrel shifter (`addr[1:0]`) and generates `TKEEP` and `TLAST`.
   - **ARM AXI4 Rule A3.4.1 Compliance:** Combinational 4KB page-boundary clamping splits any crossing transfer into legal bursts.
   - **Rectified Defect D1 (Status Drain Barrier):** Transfer completion (`m_axis_read_desc_status_valid`) is held until the memory read burst finishes, internal pipeline registers drain, and the final stream beat handshakes with `TLAST` and `TREADY`.

3. **`axi_dma_wr.v` (S2MM Write Engine)**
   - **5-State Write FSM:** Manages `IDLE`, `ADDR`, `WRITE`, `RESP`, and `DONE` phases.
   - **2-Cycle Skid Buffer:** Absorbs downstream memory stalls (`m_axi_wready = 0`) without dropping incoming AXI4-Stream beats.
   - **Dynamic `WSTRB` Masking & Corner Cases:** Masks leading/trailing byte lanes on unaligned transfers, handles early stream termination (`TLAST` before descriptor length), and drains excess stream beats cleanly.

4. **`axi_ram.v` (AXI4 Slave Memory)**
   - Independent Read and Write FSMs with byte-granular `s_axi_wstrb` writes and optional `PIPELINE_OUTPUT` register stage.

---

## Key Parameters

| Parameter | Default | Description |
|---|---|---|
| `AXI_DATA_WIDTH` | `32` | AXI4 Memory-Mapped data bus width (bits) |
| `AXI_ADDR_WIDTH` | `16` | AXI4 address bus width (bits) |
| `AXI_STRB_WIDTH` | `AXI_DATA_WIDTH/8` | Byte-enable strobe width (bytes) |
| `AXI_ID_WIDTH` | `8` | AXI4 transaction ID width (bits) |
| `AXI_MAX_BURST_LEN` | `16` | Maximum beats per AXI4 burst |
| `AXIS_DATA_WIDTH` | `AXI_DATA_WIDTH` | AXI4-Stream data bus width (bits) |
| `LEN_WIDTH` | `20` | Descriptor transfer length width (bits) |
| `TAG_WIDTH` | `8` | Descriptor tracking tag width (bits) |
| `ENABLE_UNALIGNED` | `1` (audited config) | Enables unaligned barrel shifting and byte masking |
| `PIPELINE_OUTPUT` | `0` | (`axi_ram`) Adds output pipeline register on read data |

---

## Verification & ASIC Synthesis Sign-Off

Full verification and synthesis scripts are maintained in the companion `axi4_vip` repository:

- **UVM 1800.2 Verification (Cadence Xcelium / IMC):**
  - **21-Scenario vPlan** (6 MM2S Read, 11 S2MM Write, 4 Orthogonal Concurrency)
  - **100.0%** Functional Coverage (`172/172` bins across 12 covergroups)
  - **100.0%** FSM Coverage (`21/21` state+arc)
  - **97.13%** Post-Waiver Block, **94.51%** Expression, **92.43%** Toggle (**97.35%** Overall Avg)
- **ASIC Logic Synthesis (Cadence Genus 20.11, `tech.lib`, 1.1 V, 25 °C):**
  - **Target Frequency:** `166.67 MHz` (`Tclk = 6.000 ns`)
  - **WNS / TNS:** `+0.836 ns` (`+836.1 ps`, 13.9% margin) / `0.000 ns` (`Fmax = 193.65 MHz`)
  - **Area / Cells:** `54,612 um²` (`54.61 kGE`) / `30,749` cells
  - **Power (Peak Full-Duplex):** `150.86 mW` dynamic, `0.84 mW` leakage, `151.70 mW` total
  - **DRVs / Unmapped Latches:** `0 / 0`
