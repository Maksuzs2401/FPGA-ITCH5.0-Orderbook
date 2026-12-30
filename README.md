# FPGA NASDAQ TotalView-ITCH 5.0 Feed Handler & Hardware Level-1 Order Book

A deterministic, synthesizable SystemVerilog **NASDAQ TotalView-ITCH 5.0 market-data feed handler and Level-1 Best Bid / Best Offer (BBO) accelerator** running on a **Terasic DE10-Nano (Intel Cyclone V SoC FPGA: `5CSEBA6U23I7`)**, driven live over an 8-bit source-synchronous parallel GPIO bus by a **Raspberry Pi 4B** exchange simulator.

Every single book update across **200,000 real `AAPL` orders** (`6,247,743` framed ITCH 5.0 bytes from `12302019.NASDAQ_ITCH50`) is verified on both RTL simulation (`iverilog`/`vvp`) and **live Cyclone V silicon** with **`0` mismatches**.

---

## Headline Results (Verified on Physical DE10-Nano Silicon)

| Metric | Measured Result |
| :--- | :--- |
| **Target FPGA** | Intel Cyclone V `5CSEBA6U23I7` (Terasic DE10-Nano) |
| **Core Clock (`core_clk`)** | **`133.33 MHz`** (`7.500 ns` period, Cyclone V PLL from `50 MHz` `PIN_V11`) |
| **Worst-Case Setup Slack (`133.33 MHz`)** | **`+0.309 ns`** across all 4 timing corners (**`0.000 ns` TNS**) |
| **CDC Metastability Safety** | **Worst-Case MTBF > 1 Billion Years** (Quartus Timing Analyzer) |
| **Physical Wire-to-Wire Latency** *(RPi → FPGA → RPi)* | **Min `133 ns`** · **p50 `207 ns`** · **p90/p99 `226 ns`** (`19 ns` jitter) · **Mean `282.0 ns`** |
| **Hardware Accuracy** | **`200,000 / 200,000`** AAPL events verified (**`0` mismatches**) |
| **On-Chip Resource Usage** | **`5,327 / 41,910` ALMs (`13%`)** · **`3,751,936` BRAM bits (`66%`)** · **`0 / 112` DSPs (`0%`)** |

---

## System Architecture

![System Architecture](docs/itchdiagram.drawio.png)

### End-to-End Hardware Dataflow
1. **Exchange Simulator (`Raspberry Pi 4B` — `python/rpi_itch_fast.c`):** Preloads raw framed NASDAQ TotalView-ITCH 5.0 packets into RAM and streams bytes over an 8-bit source-synchronous GPIO bus (`w_data[7:0]`, `w_en`, `wclk`) using direct `/dev/gpiomem` register writes while honoring FPGA backpressure (`w_almost_full`).
2. **Clock-Domain Crossing (`async_fifo.sv`):** 512 × 8-bit M10K BRAM asynchronous FIFO with Gray-coded 2-FF pointer synchronizers and First-Word Fall-Through (FWFT) output (`ALMOST_FULL_MARGIN = 16`), safely crossing from the Raspberry Pi's `wclk` into the FPGA's `133.33 MHz` `core_clk`.
3. **Line-Rate Protocol Parser (`itch_parser.sv` & `itch_pkg.sv`):** Reads 1 byte per clock tick through a 3-state FSM (`S_LEN_HI` → `S_LEN_LO` → `S_PAYLOAD`), strips the 2-byte big-endian framing header, filters in hardware for `TARGET_LOCATE = 16'd13` (`AAPL`), decodes book-modifying messages (`A`, `F`, `E`, `C`, `X`, `D`, `U`), skips non-book messages (`R`, `S`, `H`, `P`, etc.), and emits a normalized 195-bit `itch_event_t` struct.
4. **Modular Level-1 Order Book (`layer_1.sv`):** Coordinates three reusable M10K/register submodules (`order_table.sv`, `price_table.sv ×2`, `top_k_ladder.sv ×2`) to track all open AAPL orders and aggregated price levels, maintaining the live Best Bid (`bid_px`, `bid_qty`) and Best Offer (`ask_px`, `ask_qty`) after every event.
5. **Output Mux, 1-Cycle Trigger & Telemetry (`itch_bbo_top.sv`):** Latches the 128-bit BBO snapshot (`{ask_qty, ask_px, bid_qty, bid_px}`), exposes it to the Pi over a `16:1` byte mux (`bbo_sel[3:0]` → `bbo_byte[7:0]`), pulses a 1-cycle `bbo_strobe` and tight-spread `trade_trigger` (`ask_px - bid_px <= $0.0200`), and drives all 8 onboard `LED[7:0]`.

> **Design Decision — Why Raspberry Pi 4B over the Onboard Cyclone V ARM Linux (HPS)?**
> While the DE10-Nano has an onboard dual-core ARM Cortex-A9 (HPS) that can run Linux, configuring the HPS-to-FPGA Qsys/AXI bridge and embedded Linux environment carries a steep setup learning curve. Because I already had hands-on experience with the **Raspberry Pi 4B**, using it as the external ITCH streamer let me reach the exact same end-to-end streaming goal much faster over `/dev/gpiomem` — with the added benefit of exercising a true physical off-chip clock-domain crossing (`wclk` → `133.33 MHz` `core_clk`) and direct wire-to-wire latency measurement.

> **Design Scope Note:** This project focuses strictly on deterministic market-data ingestion, CDC, hardware protocol parsing, and cycle-accurate Level-1 BBO maintenance (plus a 1-cycle tight-spread hardware trigger for wire-to-wire latency benchmarking). a downstream Stage-3 signal/math engine (e.g., microprice, order-book imbalance, or EMA crossover) directly onto `layer_1`'s BBO ports can be built in further development.

---

## Hardware Module Breakdown

### 1. Shared Bus Package (`data/rtl/itch_pkg.sv`)
Defines the `itch_op_e` enum (`OP_ADD`, `OP_REDUCE`, `OP_DELETE`, `OP_REPLACE`) and the 195-bit `typedef struct packed` bus (`itch_event_t`) connecting `itch_parser` to `layer_1` with **zero extra muxes or latency**:

| Field | Bit Range | Width | Description |
| :--- | :---: | :---: | :--- |
| `op` | `[194:193]` | 2 bits | `OP_ADD=00` (`A,F`), `OP_REDUCE=01` (`E,C,X`), `OP_DELETE=10` (`D`), `OP_REPLACE=11` (`U`) |
| `side` | `[192]` | 1 bit | `0` = Buy (`'B'`), `1` = Sell (`'S'`) |
| `order_ref` | `[191:128]` | 64 bits | Primary Order ID (or Old Order ID on `OP_REPLACE`) |
| `new_order_ref` | `[127:64]` | 64 bits | Replacement Order ID (`OP_REPLACE` `'U'` only) |
| `shares` | `[63:32]` | 32 bits | Share quantity |
| `price` | `[31:0]` | 32 bits | Fixed-point price in `$0.0001` units (e.g. `2865500` = `$286.5500`) |

---

### 2. Stage 1: CDC FIFO + ITCH 5.0 Parser (`fifo_parser_top.sv`, `async_fifo.sv`, `itch_parser.sv`)
- **`async_fifo.sv`:** Infers Cyclone V M10K BRAM (no async reset on RAM array), uses direct Gray-to-Gray empty/full detection with 2-FF synchronizers (`wclk` ↔ `core_clk`), and provides FWFT output so `fifo_parser_top.sv` connects directly via `s_valid = ~r_empty` and `r_en = ~r_empty & s_ready`.
- **`itch_parser.sv`:**
  - **`S_LEN_HI` / `S_LEN_LO`:** Reads the 2-byte big-endian length prefix (`msg_len`) in front of each ITCH frame and clears working registers.
  - **`S_PAYLOAD`:** Counts `byte_idx` from `0` to `msg_len - 1`, verifies exact ITCH 5.0 length per message type on Byte `0`, filters `Stock Locate == 13` (`AAPL`) on Bytes `1..2`, and shifts big-endian fields (`order_ref`, `side`, `shares`, `price`, `new_order_ref`) on the fly at 1 byte/clock.
  - **Backpressure logic** `assign s_ready = !ev_valid || ev_ready;` stalls upstream reads only when holding an unconsumed event while `layer_1` is busy.

---

### 3. Stage 2: Modular Level-1 Order Book (`layer_1.sv`)

#### Dataset & BRAM Sizing Math
Before choosing table sizes, all 200,000 `AAPL` events in `data/filtered_stimulus.itch` were profiled to measure worst-case simultaneous concurrency and fit comfortably inside the Cyclone V's `553` M10K blocks:

| Table / Module | Peak Live Concurrency | Allocated Table Size | Row Format & Width | Peak Load Factor |
| :--- | :---: | :---: | :--- | :---: |
| **`order_table.sv`** (`ord_mem`) | `22,288` live orders | `32,768` (`2^15`) | `{valid(1), side(1), tag(32), px(32), sh(24)}` = **90b** | `68.0%` |
| **`price_table.sv`** (`u_bid_table`) | `3,694` bid levels | `8,192` (`2^13`) | `{valid(1), px(32), total_qty(32)}` = **65b** | `45.1%` |
| **`price_table.sv`** (`u_ask_table`) | `1,160` ask levels | `4,096` (`2^12`) | `{valid(1), px(32), total_qty(32)}` = **65b** | `28.3%` |
| **`top_k_ladder.sv`** (`×2`) | Top-16 per side | `16` Bid + `16` Ask FFs | Sorted `{px(32), qty(32)}` + `uncached_bound(32)` | — |

> **`ord_mem` is 90 bits instead of 195 bits because:** Once an order is live in the book, `op` (2b) and `new_order_ref` (64b) are no longer needed, `order_ref` is folded 64b → 32b (`ref[31:0] ^ ref[63:32]`, peak ref = `29.5M` < `2^25`), and `shares` is safely clamped to 24b (up to `16.7M` shares/order vs peak `52,653`). 

#### Key Hardware Algorithms Inside `layer_1`
1. **XOR-Shift Hashing:** `hash_ord` and `hash_px` scramble bits using only bit-shifts and XOR (`^`), running in 1 LUT stage.
2. **2-Stage Pipelined M10K Reads (`ram_q` → `rdata`):** Every BRAM read registers `ram_q` inside the M10K hard output register and pipelines it into a fabric FF (`rdata`) next to the FSM while pre-computing `r_home_r` 1 cycle early, breaking cross-die routing paths for `133.33 MHz` closure.
3. **Tombstone-Free Deletion (Knuth Algorithm R):** Deleting an order or emptied price level shifts displaced hash neighbors backward into the hole (`d_home >= d_hole`) instead of leaving tombstones, keeping probe chains short across all 200,000 events.
4. **Parallel Dual-Bank Launch (`OP_ADD` & `OP_REPLACE` Phase-B):** `layer_1.sv` fires `u_order_table` and the active `price_table` simultaneously on the same clock edge.
5. **Top-16 Sorted Register Ladder + Exactness Bound (`top_k_ladder.sv`):**
   - Pipelined into **Stage 1 (`PREP`)** (16 parallel 32-bit comparators → 1-bit flag FFs) and **Stage 2 (`APPLY`)** (1-bit boolean shift mux).
   - Tracks `max_uncached_bid` (highest bid evicted below slot 15) and `min_uncached_ask`. Whenever slot `0` drops to `<= max_uncached_bid` (or `>= min_uncached_ask`), `price_table` automatically streams a BRAM refill scan into `top_k_ladder` — occurring only **76 times (Bids)** and **51 times (Asks)** across 200,000 events (< `0.06%`) while guaranteeing **0 mismatches**.

---

## Quartus Synthesis, Resource Utilization & Timing Closure

### 1. Quartus Prime Flow Summary

| Resource | Usage | Available | Utilization |
| :--- | :---: | :---: | :---: |
| **Logic Utilization (ALMs)** | `5,327` | `41,910` | **`13%`** |
| **Total Registers** | `5,829` | — | — |
| **Total Pins** | `36` | `314` | **`11%`** |
| **Total Block Memory Bits** | `3,751,936` | `5,662,720` | **`66%`** |
| **Total DSP Blocks** | `0` | `112` | **`0%`** |
| **Total PLLs** | `1` | `6` | **`17%`** |

### 2. Multicorner Timing Analysis Summary (All 4 Temperature/Voltage Corners)

| Clock Domain | Target Period | Setup Slack | Hold Slack | Recovery | Removal | Min Pulse Width | TNS |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`core_clk` (`133.33 MHz` PLL)** | `7.500 ns` | **`+0.309 ns`** | **`+0.122 ns`** | **`+0.596 ns`** | **`+1.279 ns`** | **`+2.281 ns`** | **`0.000 ns`** |
| **`wclk` (`40.0 MHz` constraint)** | `25.000 ns` | **`+18.835 ns`** | **`+0.188 ns`** | **`+19.432 ns`** | **`+0.586 ns`** | **`+10.712 ns`** | **`0.000 ns`** |
| **Design-Wide Worst / Total** | — | **`+0.309 ns`** | **`+0.122 ns`** | **`+0.596 ns`** | **`+0.586 ns`** | **`+1.250 ns`** | **`0.000 ns`** |

### 3. Timing & Metastability Visual Proof

#### `133.33 MHz` Core Clock Setup Slack Histogram (100% Positive / All-Blue)
![133.33 MHz Setup Slack Histogram](docs/clock_histogram.png)

#### CDC Synchronizer Metastability Analysis (Worst-Case MTBF > 1 Billion Years)
![CDC MTBF Report](docs/mtbf.png)

#### Cyclone V Chip Planner Placement & Routing Heatmap
![Cyclone V Chip Planner Heatmap](docs/heatmap.png)

---

## Silicon Optimization Progression (4 Generations on Physical Hardware)

Every optimization below was measured end-to-end across **25,000 live AAPL orders** (`3,443` timed BBO transitions, `0` mismatches, `0` timeouts) from Raspberry Pi GPIO out → jumper wires → DE10-Nano FPGA → Raspberry Pi GPIO in:

| Generation | FPGA Clock & Architecture | Min | p50 (Median) | p90 | p99 | Mean | Core Fast Path |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Gen 1** | `50 MHz` board clock, 11-clk serial | `226 ns` | `411 ns` | `485 ns` | `614 ns` | `669.9 ns` | `220.0 ns` |
| **Gen 2** | `100 MHz` PLL, 11-clk serial (`+0.680 ns` slack) | `133 ns` | `263 ns` | `282 ns` | `337 ns` | `384.7 ns` | `110.0 ns` |
| **Gen 3** | `120 MHz` PLL, 8-clk parallel (`+0.025 ns` slack) | `160 ns` | `215 ns` | `216 ns` | `290 ns` | `309.8 ns` | `66.7 ns` |
| **Gen 4** | **`133.33 MHz` PLL**, parallel + fast-bypass emit | **`133 ns`** | **`207 ns`** | **`226 ns`** | **`226 ns`** | **`282.0 ns`** | **`52.5 ns`** |

---

## Live Hardware Verification & Demo Outputs

### 1. Physical Wire-to-Wire Latency Profiler (`--latency`)
![Wire-to-Wire Latency Profiler](docs/Screenshot%202026-12-26%20021502.png)

### 2. Event-by-Event Hardware Silicon Verification (`--verify`)
![Hardware Silicon Verification](docs/Screenshot%202026-12-26%20021818%20-%20Copy.png)

### 3. Live Dollar Ticker & Tight-Spread Hardware Trigger (`--live-bbo`)
![Live Dollar Ticker with Hardware Trigger](docs/Screenshot%202026-12-26%20023235%20-%20Copy.png)

---

## Hardware Wiring (DE10-Nano `JP1` ↔ Raspberry Pi 4B)

![DE10-Nano and Raspberry Pi 4B Hardware Bench Setup](docs/setup_image.jpeg)

All I/O pins are configured as **`3.3-V LVTTL`** in [`data/rtl/de10_nano_pins.tcl`](data/rtl/de10_nano_pins.tcl). Connect **GND** (`JP1` Pins `12` & `30`) to Raspberry Pi `GND` before powering up.

| Signal | Direction | DE10-Nano `JP1` Pin | Cyclone V Pin | RPi 4B BCM | Description |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `gpio_w_data[0..7]` | Pi → FPGA | `JP1` Pins `1..8` | `V12, E8, W12, D11, D8, AH13, AF7, AH14` | `BCM 4..11` | 8-bit ITCH 5.0 data bus |
| `gpio_w_en` | Pi → FPGA | `JP1` Pin `9` | `PIN_AF4` | `BCM 12` | Byte write enable |
| `gpio_w_almost_full` | FPGA → Pi | `JP1` Pin `10` | `PIN_AH3` | `BCM 13` | CDC FIFO backpressure pause |
| `gpio_w_full` | FPGA → Pi | `JP1` Pin `13` | `PIN_AD5` | `BCM 19` | CDC FIFO full status |
| `wclk` | Pi → FPGA | `JP1` Pin `14` | `PIN_AG14` | `BCM 18` | Source-synchronous write clock |
| `bbo_strobe` | FPGA → Pi | `JP1` Pin `15` | `PIN_AE23` | `BCM 16` | 1-cycle pulse on every BBO update |
| `trade_trigger` | FPGA → Pi | `JP1` Pin `16` | `PIN_AE6` | `BCM 17` | 1-cycle pulse when spread `<= $0.02` |
| `bbo_sel[0..3]` | Pi → FPGA | `JP1` Pins `17..20` | `AD23, AE24, D12, AD20` | `BCM 2, 3, 14, 15` | Selects byte `0..15` of 128-bit BBO |
| `bbo_byte[0..7]` | FPGA → Pi | `JP1` Pins `21..28` | `C12, AD17, AC23, AC22, Y19, AB23, AA19, W11` | `BCM 20..27` | Selected BBO readout byte |
| `GND` | Common | `JP1` Pins `12, 30` | `GND` | `GND` | Common ground reference |

### DE10-Nano Onboard Status LEDs & Reset (`KEY[0]`)
- **Reset (`KEY[0]` / `PIN_AH17`):** Press and release `KEY[0]` between runs to trigger the ~`0.25 ms` (`32,768`-cycle) hardware M10K clear sweep.
- **`LED[0]`** (`PIN_W15`): Solid ON once `133.33 MHz` PLL locks and all 3 BRAM tables finish clearing (`init_done`).
- **`LED[1]` / `LED[2]`** (`PIN_AA24`, `PIN_V16`): Live Bid / Ask present in book (`bid_valid`, `ask_valid`).
- **`LED[3]` / `LED[4]`** (`PIN_V15`, `PIN_AF26`): Synced `w_almost_full` / `w_full` indicators.
- **`LED[5]`** (`PIN_AE26`): Sticky latch — turns ON once `trade_trigger` (`spread <= $0.0200`) fires.
- **`LED[7:6]`** (`PIN_AA23`, `PIN_Y16`): 2-bit live BBO update counter (toggles on every AAPL update; both OFF after `200,000` events since `200,000 mod 4 == 0`).

---

## How to Run & Reproduce

### 1. RTL Simulation (Icarus Verilog 12.0)
Run from the repository root:

```powershell
# Unit test: Async CDC FIFO (clock ratios, Gray invariant, FWFT, backpressure)
iverilog -g2012 -o sim_fifo.vvp data/rtl/async_fifo.sv data/rtl/tb_async_fifo.sv
vvp sim_fifo.vvp

# Stage 1 integration: Async FIFO + ITCH 5.0 Parser
iverilog -g2012 -o sim_fp.vvp data/rtl/itch_pkg.sv data/rtl/async_fifo.sv data/rtl/itch_parser.sv data/rtl/fifo_parser_top.sv data/rtl/tb_fifo_parser.sv
vvp sim_fp.vvp

# Full End-to-End Pipeline (200,000 AAPL events vs data/golden_bbo.csv -> 0 mismatches)
iverilog -g2012 -o sim_full.vvp data/rtl/itch_pkg.sv data/rtl/async_fifo.sv data/rtl/itch_parser.sv data/rtl/fifo_parser_top.sv data/rtl/order_table.sv data/rtl/price_table.sv data/rtl/top_k_ladder.sv data/rtl/layer_1.sv data/rtl/tb_full_pipeline.sv
vvp sim_full.vvp
```

### 2. FPGA Synthesis (Intel Quartus Prime Lite — DE10-Nano)
1. Create a project targeting **`5CSEBA6U23I7`** with top-level entity **`itch_bbo_top`**.
2. Add RTL & timing files in this order:
   - `data/rtl/itch_pkg.sv`
   - `data/rtl/async_fifo.sv`, `data/rtl/itch_parser.sv`, `data/rtl/fifo_parser_top.sv`
   - `data/rtl/order_table.sv`, `data/rtl/price_table.sv`, `data/rtl/top_k_ladder.sv`, `data/rtl/layer_1.sv`
   - `data/rtl/itch_bbo_top.sv`, `data/rtl/itch_bbo_top.sdc`
3. In the Quartus Tcl Console, apply all 36 pin assignments and Physical Synthesis settings:
   ```tcl
   source data/rtl/de10_nano_pins.tcl
   ```
4. Run **Full Compilation** and program the `.sof` bitstream onto the DE10-Nano via USB-Blaster.

### 3. Raspberry Pi 4B Hardware Runner
`python/rpi_itch_streamer.py` automatically compiles `python/rpi_itch_fast.c` (`gcc -O3`, zero third-party libraries) on first run:

```bash
# 1. Verify all 26 GPIO jumper wires against Event #1
python3 python/rpi_itch_streamer.py --pincheck

# 2. Full-speed 200,000-event RAM burst & final hardware BBO check
python3 python/rpi_itch_streamer.py --burst

# 3. Event-by-event silicon verification against data/golden_bbo.csv
python3 python/rpi_itch_streamer.py --verify --max-events 20000

# 4. Live formatted dollar ticker with << TRIGGER! alerts
python3 python/rpi_itch_streamer.py --live-bbo --pace-ms 5

# 5. Physical wire-to-wire Tick-to-BBO latency benchmark (min/p50/p90/p99/mean)
python3 python/rpi_itch_streamer.py --latency
```

---

## Project Structure

```text
.
├── data/
│   ├── filtered_stimulus.itch      # 6.25 MB framed NASDAQ ITCH 5.0 AAPL capture (200k book events)
│   ├── golden_bbo.csv              # Ground-truth Level-1 BBO reference for all 200k events
│   └── rtl/
│       ├── itch_pkg.sv             # Shared 195-bit itch_event_t packed struct & opcodes
│       ├── async_fifo.sv           # 512x8 M10K Gray-coded 2-FF FWFT CDC FIFO
│       ├── itch_parser.sv          # 3-state ITCH 5.0 hardware parser & AAPL locate filter
│       ├── fifo_parser_top.sv      # Stage 1 wrapper (async_fifo -> itch_parser)
│       ├── order_table.sv          # 32K x 90b M10K open-order hash table + Knuth-R delete
│       ├── price_table.sv          # Reusable Bid (8K) / Ask (4K) M10K price-level hash table
│       ├── top_k_ladder.sv         # Reusable Top-16 sorted register cache + exact refill bound
│       ├── layer_1.sv              # Modular Level-1 Order Book & BBO coordinator
│       ├── itch_bbo_top.sv         # DE10-Nano top-level (133.33 MHz PLL, BBO mux, trigger, LEDs)
│       ├── itch_bbo_top.sdc        # TimeQuest SDC clock & false-path constraints
│       ├── de10_nano_pins.tcl      # 36-pin DE10-Nano JP1/LED/KEY0 assignments + Physical Synthesis
│       ├── tb_async_fifo.sv        # Async FIFO stress testbench
│       ├── tb_fifo_parser.sv       # Stage 1 integration testbench
│       └── tb_full_pipeline.sv     # Full 200,000-event end-to-end BBO verification testbench
├── python/
│   ├── rpi_itch_streamer.py        # Raspberry Pi 4B CLI wrapper & pure-Python fallback
│   ├── rpi_itch_fast.c             # Native /dev/gpiomem C driver, verifier & latency profiler
│   └── itch_golden.py              # Reference Python ITCH 5.0 parser & golden BBO generator
├── docs/                           # Architecture diagrams, Quartus reports & silicon screenshots
├── LICENSE                         # MIT License
└── README.md
```

---

## References & Resources
- **[NASDAQ TotalView-ITCH 5.0 Specification (Official PDF)](https://www.nasdaqtrader.com/content/technicalsupport/specifications/dataproducts/NQTVITCHSpecification.pdf):** Official message formats, byte offsets, and fixed-point price encoding (`$0.0001` units) for `A`, `F`, `E`, `C`, `X`, `D`, and `U` messages, verified against the `12302019.NASDAQ_ITCH50` sample capture.
- **Clifford E. Cummings (SNUG 2002):** *Simulation and Synthesis Techniques for Asynchronous FIFO Design* — Gray-coded pointer clock-domain crossing and 2-FF metastability synchronization used in `async_fifo.sv`.
- **Donald E. Knuth — *The Art of Computer Programming, Vol. 3* (Algorithm R):** Tombstone-free backward-shift deletion for open-addressing linear-probing hash tables used in `order_table.sv` and `price_table.sv`.
- **Intel Cyclone V Device Handbook & Terasic DE10-Nano User Manual:** `5CSEBA6U23I7` M10K BRAM inference guidelines, `altera_pll` configuration, and `GPIO_0` (`JP1`) pin assignments.
- **Broadcom BCM2711 ARM Peripherals Datasheet:** Direct `/dev/gpiomem` `GPFSEL` / `GPSET` / `GPCLR` / `GPLEV` register access used in `python/rpi_itch_fast.c`.

### Recommended Video References
- [Inside a Real High-Frequency Trading System | HFT Architecture](https://youtu.be/iwRaNYa8yTw) — End-to-end HFT feed handler, order book, and FPGA tick-to-trade architecture overview.
- [Understand the Orderbook Like a Quant](https://youtu.be/C24m5WEYWxE) — Breakdown of Level-1 (BBO), Level-2 (Market by Price), and Level-3 (Market by Order) order books.
- [Learn Hash Tables in 13 Minutes](https://youtu.be/FsfRsGFHuv4) — Core hash-table indexing and collision-handling concepts behind `order_table.sv` and `price_table.sv`.

---

## License
This project is licensed under the [MIT License](LICENSE).
