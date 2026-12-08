# STM32 ECG & Heart Rate Monitoring System

Full-stack embedded biomedical monitoring system designed as a Computer Engineering Capstone project at **Hanoi University of Industry (HaUI)**. Combines a custom **Altium Designer** PCB integrating the **STM32F103C8T6** (ARM Cortex-M3) and **AD8232** ECG analog front-end, bare-metal/HAL C firmware with real-time **250 Hz DSP** and SPI LCD waveform rendering, and a companion **Python PC UART telemetry logger**.

---

## Key Features

- **Custom Altium Designer Hardware (`PROJECT TB DO NHIP TIM.PrjPcb`)**: Schematic (`SO DO NGUYEN LY.SchDoc`), PCB layout (`PCB4.PcbDoc`), DRC outputs, 5 V power regulation, AD8232 ECG front-end, SWD debug header, and 4-pin UART connector.
- **250 Hz Real-Time ECG Acquisition & DSP (`firmware/stm32_dacn/Core/Src/main.c`)**:
  - Single-pole IIR low-pass smoothing (`alpha = 0.4`) and baseline-wander tracking (`alpha = 0.002`).
  - Adaptive envelope follower (`env`) with hysteresis R-peak detection (`thr = 0.55 * env`, `300 ms` refractory period) and 4-beat moving-average **BPM** calculation.
  - Debounced (`200 ms`) hardware lead-off detection (`LO+` / `LO-`), flat-signal detection, and dual-cadence buzzer alarms (`150 ms` abnormal BPM, `500 ms` lead-off) with 10 s mute on reset.
  - Supports both real hardware ADC (`SIM_ECG = 0`) and embedded 2,500-sample Proteus test waveform (`SIM_ECG = 1`).
- **Dual-Mode SPI LCD Plotting (~33 FPS)**: Renders continuous **Analog** ECG waveforms or hysteresis-filtered **Digital** QRS pulses alongside live BPM, mode (`ANA`/`DIG`), and status (`OK`/`LOW`/`HI`/`OFF`/`SRI`) indicators.
- **Checksummed Binary UART Telemetry & Python PC Logger (`python/ecg_pc_logger.py`)**: Streams 10-second (`2,500`-sample) frames over `USART1` (`115200 8N1`) to a `pyserial` + `matplotlib` desktop script that validates checksums and exports timestamped PNG plots and CSV sample logs.

---

## Repository Structure

```text
.
├── PROJECT TB DO NHIP TIM.PrjPcb      # Altium Designer PCB project
├── SO DO NGUYEN LY.SchDoc             # Schematic capture (STM32F103 + AD8232 + power + headers)
├── PCB4.PcbDoc & PCB4.PcbDoc.htm      # PCB layout & exported design report
├── Project Outputs for .../           # Design Rule Check (DRC) outputs
├── firmware/stm32_dacn/               # STM32CubeMX + Keil MDK-ARM V5 C firmware
│   ├── dacn.ioc                       # STM32CubeMX pinout & peripheral configuration
│   ├── Core/Src/main.c                # ADC, DSP, SPI LCD driver, FSM, UART packetizer
│   ├── Drivers/                       # STM32F1xx HAL & CMSIS drivers
│   └── MDK-ARM/                       # Keil uVision5 project files
├── python/
│   ├── ecg_pc_logger.py               # UART binary receiver -> PNG waveform & CSV logger
│   └── requirements.txt
└── docs/
    └── ecg_waveform_sample.png        # Captured 10 s / 250 Hz UART telemetry plot
```

---

## STM32F103C8T6 Pinout

| Peripheral / Function | STM32 Pin | Direction / Notes |
|---|---|---|
| **AD8232 ECG Output** | `PA0` | `ADC1_IN0` (250 Hz sampling, 12-bit) |
| **AD8232 Lead-Off (`LO+` / `LO-`)** | `PB0`, `PB1` | Digital Input (Pull-Down, 200 ms debounce) |
| **AD8232 Shutdown (`SDN`)** | `PB10` | Digital Output (`HIGH` active) |
| **Alarm Buzzer** | `PB11` | Digital Output (150 ms / 500 ms alert cadence) |
| **SPI1 LCD (`SCK` / `MOSI`)** | `PA5`, `PA7` | `SPI1` Master (`PCLK/8`) |
| **SPI1 LCD Control (`BL`/`CS`/`DC`/`RST`)** | `PA1`, `PA2`, `PA3`, `PA4` | Digital Outputs (PCD8544 / Nokia 5110) |
| **Mode / Reset Buttons** | `PA6` (Mode), `PA8` (Reset) | Digital Inputs (30 ms software debounce) |
| **UART Telemetry (`USART1`)** | `PA9` (`TX`), `PA10` (`RX`) | `115200 bps`, 8N1 (USB-TTL to PC; do **not** connect 3.3V) |

---

## Binary UART Packet Protocol

Every `10 s` (`2,500` samples @ `250 Hz`), the STM32 transmits a little-endian `EcgPacket`:

```text
+--------+--------+--------+--------+--------+----------------------+--------+
| 0xAA   | 0x55   | fs u16 | n u16  | bpm u16| flags u16 | data[n]  | chk u8 |
+--------+--------+--------+--------+--------+----------------------+--------+
  2 B sync         8 B header (summed)        n * 2 B ADC samples    8-bit sum
```

- `flags` bit 0: Lead-off (`LO+`/`LO-`) active (`ROI DIEN CUC`)
- `flags` bit 1: Alarm active (`CANH BAO`)
- `chk`: `sum(header_bytes + payload_bytes) & 0xFF`

### Example Captured Telemetry Plot (from `ecg_pc_logger.py`)

![Captured 10s ECG UART Telemetry Plot](docs/ecg_waveform_sample.png)

*(Sample 10 s / 250 Hz capture exported by `ecg_pc_logger.py` demonstrating UART packet sync, checksum validation, voltage scaling, and lead-off alarm flag reporting.)*

---

## Build & Run

### 1. Firmware (STM32F103C8T6)
1. Open `firmware/stm32_dacn/MDK-ARM/dacn.uvprojx` in **Keil MDK-ARM V5** (or regenerate from `firmware/stm32_dacn/dacn.ioc` in **STM32CubeMX**).
2. Set `#define SIM_ECG 0` in `Core/Src/main.c` and uncomment `HAL_ADCEx_Calibration_Start(&hadc1);` when flashing to physical hardware (keep `SIM_ECG 1` for Proteus simulation).
3. Build and flash via **SWD** (`ST-Link V2`).

### 2. Python PC Logger
```bash
pip install -r python/requirements.txt
python python/ecg_pc_logger.py COM5 -b 115200 -o ecg_images
```
Each 10-second packet automatically saves a `.png` waveform plot and `.csv` raw/voltage trace inside `ecg_images/`.
