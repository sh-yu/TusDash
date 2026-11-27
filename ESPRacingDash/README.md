# TusDash: ESP32-S3 Based Racecar Digital Dashboard Emulator (Tuscani GK CAN Integration)

**TusDash** is a motorsport-oriented digital instrument cluster emulator created by integrating Waveshare ESP32-S3-Touch-LCD-5 (5-inch ST7701 RGB Display) and a WS2812B 8-LED Neopixel strip. 

It features a speed-RPM synchronized virtual driving simulator based on the unique gear ratios and tire specifications of the **Tuscani (GK) 2.0 5-speed manual transmission model** (a classic South Korean sports coupe), as well as real-time CAN bus data integration using the `GK.dbc` database.

---

## 🛠️ 1. Hardware Specifications & Bill of Materials

| Component | Role | Specifications |
| :--- | :--- | :--- |
| **Main MCU & LCD** | Core control and UI display | Waveshare ESP32-S3-Touch-LCD-5B (16MB Flash, 8MB Octal PSRAM) |
| **LED Indicator** | Tachometer shift-up lights | WS2812B 8-LED RGB Strip (Neopixel) |
| **Cables** | Power supply & flashing | USB Type-C data cable (5V / 1A minimum recommended) |
| **Jumper Wires** | Electrical connections | Female-to-female jumper wires |

---

## 🔌 2. Hardware Wiring Guide & Cautions (Must Read!)

There is a critical hardware constraint that you **must understand** before connecting the signal line of the WS2812B LED strip.

```
                  [WS2812B 8-LED Strip]
                 +----------------------+
                 |  VCC  GND   DI (Data)|
                 +---+----+-----+-------+
                     |    |     |
                     |    |     +-------+
                     |    |             | (GPIO 6 - Sensor IO Header)
            +--------+    +-------+     |
            | (5V)                | (GND) |
       +----+-----+------------+--+-------+-+
       |   VCC   GND   ...    ...   GPIO 6   |
       |                                         |
       |      Waveshare ESP32-S3-Touch-LCD-5     |
       +-----------------------------------------+
```

### ⚠️ Critical Caution: Why GPIO 35 must NEVER be used!
* **Symptom**: On the Waveshare official wiki, GPIO 35 is not listed as mapped to the LCD or Touch controller, which might make it seem available. However, this board adopts a large **8MB Octal PSRAM**, which occupies **GPIO 33, 34, 35, 36, and 37 as a high-speed 8-bit internal memory bus** by the ESP32-S3 architecture.
* **Root Cause of Crash**: Attaching an external WS2812B signal line to GPIO 35 corrupts the memory bus integrity, throwing the board into an **infinite boot loop (bootloop)** right at startup.
* **The Correct Solution**: Connect the WS2812B data input (DI) to **`GPIO 6 (Sensor pin)`**, which is a free GPIO pin that doesn't conflict with any internal peripherals.
* **Power Management**: Setting the LEDs to 100% brightness (channel value 255) can overload the USB interface current limits and shut down the board. To prevent this, the software brightness slider is scaled to limit the maximum current output to **`127`** (50% of the raw maximum value).

---

## 💻 3. Software Features & Algorithm Design

### 🚘 A. Tuscani 5-Speed Manual Gear Ratio & Automatic Gear Estimator
Estimates the current transmission gear based on real-time vehicle speed (km/h) and RPM fetched via CAN or simulation.
* **Tuscani 2.0 5-Speed Gearbox Ratios**:
  * 1st: `3.462`, 2nd: `2.053`, 3rd: `1.393`, 4th: `1.061`, 5th: `0.837`, Final Drive: `4.056`
  * Tire Circumference: `2.0046m` (calibrated for top speed 248 km/h @ 7000 RPM)
* **Estimation Logic**:
  * If stopped (speed < 3 km/h) or RPM is below 500, the gear is forced to **N (Neutral)**.
  * During driving, the ratio `ratio = (speed * 1000.0f / rpm)` is compared against the threshold boundaries of the Tuscani manual gear ratios to output the corresponding gear. An invalid ratio falls back to **N**.

### 🔌 B. GK.dbc CAN Bus Integration (Listen Only)
To ensure the MCU doesn't inject faulty packets or affect the vehicle's electrical CAN bus network, the ESP32-S3 TWAI driver is configured strictly to **Listen Only** mode.

Below is the signal decoding matrix mapped from `GK.dbc`:

| Message ID | Source (ECU) | Signal Name | Decoding Formula & Mapped UI Component |
| :--- | :--- | :--- | :--- |
| **0x316** (DME1) | Engine | **`RPM`** | Intel 16-bit (Bytes 2~3), Factor: 0.25 <br>➡️ RPM Bar, RPM Label, Neopixel Shift Light |
| | | **`Speed`** | Motorola 8-bit (Byte 6), Factor: 1.0 <br>➡️ Speed Indicator & Gear Estimation |
| | | **`AC_Comp`** | Motorola 1-bit (Byte 0, Bit 6) <br>➡️ Snowflake Icon (1: Cyan active, 0: Dark grey) |
| | | **`Key_Stat`** | Motorola 1-bit (Byte 0, Bit 0) <br>➡️ Key Status Warning Icon (1: Yellow, 0: Dark grey) |
| **0x329** (DME2) | Engine | **`Gas_Pedal_Position`** | Motorola 8-bit (Byte 5), Factor: 0.390625 <br>➡️ Throttle Position (TPS %) Label and Progress Bar |
| | | **`Coolant_TEMP`** | Motorola 8-bit (Byte 1), Factor: 0.75, Offset: -48.0 <br>➡️ Coolant Temp Label (placed safely left of TPS label) |
| | | **`ENG_Stop_stat`** | Motorola 8-bit (Byte 4), Factor: 0.390625 <br>➡️ Engine On Status Indicator (0: Green active, otherwise: Dark grey) |
| **0x545** (DME4) | Engine | **`ENG_check_lamp`** | Motorola 1-bit (Byte 0, Bit 1) <br>➡️ Malfunction Indicator (1: Orange warning, 0: Dark grey) |
| | | **`Battery_V`** | Motorola 8-bit (Byte 3), Factor: 0.1 <br>➡️ Battery voltage logging |

### 🎛️ C. Manual Simulator Mode & Zero Division Avoidance
* **Activation**: By default, the system listens for CAN packets. Tapping the Speed Indicator panel (`ui_panel3` / `uic_speed_indic`) **5 times quickly within 1 second** toggles simulator mode.
* **Crash Prevention**: Toggling simulator mode when the gear is at Neutral (`0`) could trigger a Zero Division crash in the shift-up gear calculations. To prevent this, the simulator forces a starting condition of 1st gear, 800 RPM, and 0 km/h when triggered.

### ⚡ D. 30fps+ Frame Rate & Memory Stability Optimizations
We resolved screen lagging (which was dropping frames to 9fps on large displays) via both compiler and memory layout adjustments:
* **Internal SRAM Buffering**: High-overhead double buffering (`Avoid Tearing`) is disabled. Instead, a single rendering buffer sized at `1024 * 100` pixels (approx 204KB) is allocated in the fast **Internal SRAM** (`MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT`), then flushed using DMA.
* **Performance Optimizations**: Enabled release compiler optimizations (**`-O2` / `CONFIG_COMPILER_OPTIMIZATION_PERF=y`**).
* **Stack Sizing & Dynamic PSRAM Buffers**: To handle the memory footprint of the enlarged `56x56` indicator canvases, the main task stack was expanded to `8KB` and the LVGL timer task stack to `16KB`. The 5 canvas buffers are allocated dynamically in external PSRAM (`heap_caps_malloc`) to free up SRAM, preventing memory allocation failures at boot time.

---

## 📂 4. Directory & Source File Architecture

```
ESPRacingDash/
├── CMakeLists.txt              # Project level CMake script
├── sdkconfig.defaults          # 🌟 Default settings (stack sizes, optimizations, partitions)
├── build.ps1                   # 🌟 Interactive one-click build/flash helper script
├── README.md                   # This English documentation (default)
├── README.ko.md                # Korean translation documentation
│
├── components/                 # Project dependencies
│   └── espressif__led_strip/   # Neopixel WS2812B RMT driver
│
├── main/                       # Main application source code
│   ├── CMakeLists.txt          # main component build script
│   ├── main.c                  # 🌟 App entry, CAN task, simulation timer, and NVS bindings
│   ├── lvgl_port.c             # 🌟 High speed display flushing configuration
│   ├── waveshare_rgb_lcd_port.c # Waveshare 5" RGB LCD driver port
│   └── ...
│
└── src/                        # GUI UI code generated by SquareLine Studio
    ├── ui.c                    # UI initialization entry
    ├── ui.h                    # UI global pointers mapping header
    └── ...
```

---

## 🤖 5. Code Handover Specification (For Other AI Developers)

For subsequent developers or AI agents, here is the architectural blueprint:

### 📌 A. Global State Variables
* **`is_sim_mode_forced`** (bool): Toggles between the virtual simulator (`true`) and real CAN bus operations (`false`).
* **`can_decoded_...`** (static volatile): Bit-parsed values parsed by `can_rx_task` (`can_decoded_rpm`, `can_decoded_speed`, `can_decoded_tps`, etc.).
* **`opt_...`** (static): Values synchronized with NVS flash storage (Shift limit RPMs, LED configuration).

### 📌 B. Background CAN Task
* Configures the ESP32-S3 TWAI driver to **Listen Only** mode.
* The `can_rx_task` runs inside Core 1 at priority 5 to prevent it from blocking graphic rendering tasks (which run on Core 0).

### 📌 C. UI Thread Safety
* LVGL is not thread-safe. When updating widgets or calling LVGL APIs from background tasks, **always** wrap code in the locking mutex block:
  ```c
  if (lvgl_port_lock(-1)) {
      // LVGL updates go here
      lvgl_port_unlock();
  }
  ```
* Slider changes commit to NVS only on the **Close button callback** to avoid wearing out the flash memory during real-time dragging.

---

## 🚀 6. How to Build & Flash (Guide for Others)

### ⚠️ Essential Tip: Delete Existing Cache before Building
If a `sdkconfig` file is already present, the ESP-IDF build system might bypass changes in `sdkconfig.defaults`.
* **Fix**: **Delete the `sdkconfig` file in the project root** before triggering your first compilation to ensure release optimizations and stack size parameters are loaded.

---

### Method A: Using the Automated PowerShell Script (Recommended)

Open a Windows PowerShell terminal, navigate to the project directory, and run the helper script:

```powershell
# Bypass execution policy and run script
Set-ExecutionPolicy Bypass -Scope Process -Force
.\build.ps1
```

* **Steps**:
  1. The script auto-locates your `PowerShell_profile.ps1` under `C:\Espressif` and loads the ESP-IDF variables.
  2. Select your choice:
     * `1` : Compile only (Build)
     * `2` : Compile and upload (Build & Flash)
     * `3` : Open terminal monitor (Monitor Only)

---

### Method B: No-install Chrome Web Flasher (Easiest Flashing)

Flash the precompiled binaries directly from your web browser without installing any compilers:

1. **Locate Built Binaries**:
   - `build/bootloader/bootloader.bin`
   - `build/partition_table/partition-table.bin`
   - `build/DashLVGL.bin`
2. **Access Web Flash Tool**:
   - Open Chrome and navigate to: **[Espressif Web Flash Tool](https://espressif.github.io/esptool-js/)**
3. **Map Binary Addresses & Program**:
   - Connect the board via USB, choose **ESP32-S3**, and map the files to the addresses below:
     * **`0x0000`** ➡️ `bootloader.bin`
     * **`0x8000`** ➡️ `partition-table.bin`
     * **`0x10000`** ➡️ `DashLVGL.bin`

---

## 💡 7. Troubleshooting

#### Q1. The board keeps resetting/bootlooping immediately after booting up.
* **A1**: Check if the WS2812B Neopixel strip is wired to **GPIO 35**. GPIO 35 is tied to the internal 8MB Octal PSRAM bus. Connecting data lines to it interrupts memory operations. Relocate the data wire to **GPIO 6 (Sensor port)**.

#### Q2. The simulator is active, but speed and gauges are frozen.
* **A2**: If the gear is neutral (`0`), division by zero stops the simulator's speed scaling. Tapping the speed indicator 5 times resets the simulation to 1st gear / 800 RPM. Make sure to tap firmly.

#### Q3. Screen refresh rates are sluggish and stuttering.
* **A3**: Delete the `sdkconfig` file in the project root and rebuild the application. The system is likely running a cached debug profile instead of the release optimizations. Rebuilding from defaults compiles a optimized binary.
