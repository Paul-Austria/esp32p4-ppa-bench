# ESP32-P4 PPA Break-Even Microbenchmark Suite (`esp32p4-ppa-bench`)

ESP-IDF v5.4.1 microbenchmark firmware, raw hardware measurements, parsed CSV traces, and analysis scripts accompanying the paper:

> **"Break-Even Analysis of 2D Hardware Offloading for Vector-Rasterization Primitives on the ESP32-P4"**
> Paul Engelhardt, University of Applied Sciences Upper Austria (Hagenberg, Austria)

## Repository Structure

```text
esp32p4-ppa-bench/
├── CMakeLists.txt               # Top-level ESP-IDF project file
├── sdkconfig.defaults           # Reproducible ESP32-P4 clock, cache, PSRAM & compiler defaults
├── main/
│   ├── CMakeLists.txt
│   ├── bench_config.h           # Evaluated geometry matrix (105 geometries), formats & iteration counts
│   ├── cpu_ops.h / cpu_ops.c    # Portable C baselines (64-bit unrolled fills, 32-bit SWAR A8 blends)
│   ├── ppa_bench.h / ppa_bench.c# Non-blocking PPA driver harness, IRAM ISR timer & cache-state setup
│   └── main.c                   # Benchmark runner and CSV serial logger
├── results/
│   └── results_esp32p4_v2.log   # Raw ESP32-P4 serial capture (420 configs × 4 cache states)
├── data/                        # 24 per-series CSV files generated from results_esp32p4_v2.log
└── scripts/
    └── analyze_results.py       # Reproduces break-even tables, linear model calibration & CSVs
```

## Hardware & Toolchain Configuration (Reproducibility)

* **SoC / Silicon Revision:** Espressif ESP32-P4 (`chip revision v1.3`, dual-core 32-bit RISC-V `RV32IMAFC` at `360 MHz`, PPA + 2D-DMA on `SYS_CLK = 180 MHz`, `128 B` DMA burst length).
* **Cache Configuration:** `64 kB` write-back L1D (`64 B` cache lines), `128 kB` shared L2 cache (`CONFIG_CACHE_L2_CACHE_128KB=y`, `64 B` lines).
* **External Memory:** `32 MB` AP Memory 16-bit HEX-SPI PSRAM at `200 MHz` DDR (`CONFIG_SPIRAM_MODE_HEX=y`, `CONFIG_SPIRAM_SPEED_200M=y`), ECC disabled, XIP-from-PSRAM disabled.
* **SDK & Compiler:** ESP-IDF `v5.4.1`, `riscv32-esp-elf-gcc 14.2.0` (`esp-14.2.0_20241119`), `CONFIG_COMPILER_OPTIMIZATION_PERF=y` (`-O2`).
* **Measurement Protocol:** Pinned to Core 0 (Core 1 and display scanout idle), `10` warm-up runs followed by `n = 100` measured iterations (`N <= 32,768`) or `n = 30` (`N > 32,768`), timed via RISC-V `mcycle` and an `IRAM` DMA-completion ISR.

## Evaluated Design Matrix (`420` Configurations × `4` Cache States)

The captured dataset (`results/results_esp32p4_v2.log`) evaluates **105 geometries × 2 formats (`RGB565`, `ARGB8888`) × 2 operations (`fill`, `blend_a8`) = 420 configurations**:

* **External PSRAM (`60` geometries × `4` = `240` configurations):**
  * `span_wx1` (`14` sizes): Horizontal `w × 1` spans (`S = 800` px), `w` in `[16, 800]` (`R = 1`) and repeated `800 × 1` batches `R` in `[2, 128]` up to `102,400` px.
  * `block_2d` (`23` sizes): Strided `w × h` blocks (`S = 800` px) from `4 × 4` (`16` px) up to full WVGA `800 × 480` (`384,000` px).
  * `tile_tight` (`23` sizes): Tightly packed `w × h` tiles (`S = w`) across the same 23 dimensions.
* **Internal SRAM (`45` geometries × `4` = `180` configurations, within `539 kB` free DMA SRAM):**
  * `span_wx1` (`13` sizes, `R <= 64` up to `51,200` px), `block_2d` (`13` sizes inside an `800 × 64` band up to `128 × 64`), and `tile_tight` (`19` sizes, `S = w` up to `256 × 256 = 65,536` px).
* **Portable C Baselines (`main/cpu_ops.c`):** 64-bit 4×-unrolled burst stores (`32 B/iter`, matching Newlib `memset()` within `0.01%`) for solid fills; 32-bit SWAR parallel-channel arithmetic (`0x07E0F81F` for `RGB565`, `0x00FF00FF` for `ARGB8888`) for `A8` alpha blending.
* **Four Cache States (`main/ppa_bench.c`):** Warm-cache CPU, Cold-cache CPU (region invalidated beforehand), Clean-buffer PPA, and CPU-dirtied-buffer PPA (every `64 B` line of destination block and `A8` mask written prior to dispatch), plus isolated `esp_cache_msync()` timing (`cache_sync_med_us`).

## Reproducing the Analysis (No Hardware Required)

Requires Python 3.8+ (standard library only):

```bash
python scripts/analyze_results.py results/results_esp32p4_v2.log --outdir data
```

This prints the empirical/interpolated break-even table, the linear cost-model calibration (`S = w`, `16 <= N <= 16,384`) with in-sample and out-of-sample (`S = 800`) validation errors, and regenerates all 24 CSV series in `data/`.

## Building and Flashing on an ESP32-P4

With the ESP-IDF `v5.4.1` environment sourced (`export.sh` on Linux/macOS or `export.ps1` on Windows):

```bash
idf.py set-target esp32p4
idf.py build
idf.py -p <SERIAL_PORT> flash monitor
```

Save the serial monitor output (starting from `CSV_HEADER,...`) to a log file and pass it to `scripts/analyze_results.py`.
