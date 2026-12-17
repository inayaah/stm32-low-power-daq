# Low-Power Multi-Sensor Data Acquisition Terminal (STM32L476 + FreeRTOS)

A low-power environmental sensing terminal built on an **STM32L476RG** microcontroller and **FreeRTOS**. It measures temperature, humidity, pressure and light, sends the readings to a host PC as CRC-checked binary frames over USB-UART, and lets the host change the sampling period while it runs.

*Course project, Embedded Real-Time Systems, Nanchang University (2026), with help from [@Hades-Highness](https://github.com/Hades-Highness) on the hardware schematic and firmware.*

📄 **[Full design report (PDF, 38 pages)](docs/report.pdf)**: requirements, circuit calculations, software design, protocol, power analysis and test results.

<p align="center"><img src="docs/images/task-architecture.png" alt="Task architecture" width="620" /></p>

## Highlights

- **Two I2C sensors on one bus:** a Bosch BME280 (temperature, humidity, pressure) and a ROHM BH1750 (light), with drivers written from the datasheets using integer-only compensation.
- **Four decoupled RTOS tasks** (communication, command, acquisition and processing). The tasks share no global variables and talk only through queues, a binary semaphore, mutexes, an event group and a queue set.
- **Custom binary frame protocol** with header, length and CRC-8, and a byte-by-byte receiver state machine that resynchronises after noise or corrupted frames.
- **Low-power design:** tickless idle, the HAL tick is suspended during sleep, a P-MOSFET switches the sensors off between samples, and the sensors run in one-shot modes.
- **Complete hardware schematic in KiCad:** MCU minimum system, USB-C power with a 3.3 V LDO, a CH340G USB-to-UART bridge and the sensor interfaces.
- **Small footprint:** 25.5 KB Flash and 20.3 KB RAM. The project builds with **0 errors and 0 warnings** in Keil MDK, and also builds cleanly with GCC using `-Wall -Wextra -Wconversion`.

## System overview

| Part | Device | Notes |
|---|---|---|
| MCU | STM32L476RGT6 (Cortex-M4F) | MSI 16 MHz, no PLL, for low run current |
| Environment sensor | Bosch BME280 | I2C address 0x76, forced mode |
| Light sensor | ROHM BH1750FVI | I2C address 0x23, one-time H-resolution mode |
| Host link | WCH CH340G | USB to UART, 115200 8N1 |
| Power | USB-C → AP2112K-3.3 LDO | Jumper J3 lets an ammeter measure the board current |
| Sensor power switch | AO3401A P-MOSFET on PB0 | Sensors and I2C pull-ups are unpowered between samples |

### Tasks and RTOS objects

| Task | Priority | Trigger | Job |
|---|---|---|---|
| CommTask | 4 | queue set | UART RX parsing, sends data frames |
| CmdTask | 3 | `xCmdQueue` | executes host commands, sends ACKs |
| CollectTask | 2 | period / event | powers sensors, reads BME280 + BH1750, powers off |
| ProcessTask | 2 | `xDataQueue` | filtering, calibration, framing |
| IDLE | 0 | automatic | tickless idle → CPU sleeps (WFI) |

## Serial frame protocol

| HEAD1 | HEAD2 | CMD | LEN | PAYLOAD | CRC8 |
|---|---|---|---|---|---|
| `0xAA` | `0x55` | command / type | 0–16 | data | CRC-8 (poly 0x07) over CMD, LEN, PAYLOAD |

| CMD | Direction | Meaning |
|---|---|---|
| `0x10` SET_PERIOD | host → terminal | set the sampling period, 1–60 s |
| `0x11` GET_PERIOD | host → terminal | read the current period |
| `0x12` SAMPLE_NOW | host → terminal | take one sample immediately |
| `0x01` DATA | terminal → host | seq, temperature (0.01 °C), humidity (0.01 %RH), pressure (Pa), light (lx), status |
| `0x80` ACK | terminal → host | command, result code, value |

Example: `AA 55 10 01 05 AC` sets the period to 5 s, and the terminal answers `AA 55 80 03 10 00 05 14`.

<img src="docs/images/protocol-state-machine.png" alt="Receiver state machine" width="420" />

## Hardware

The full schematic was drawn in KiCad ([`hardware/`](hardware)).

![Complete schematic](docs/images/schematic-overview.png)

| Sensor interface | USB-C, LDO and CH340G |
|---|---|
| ![Sensor interface](docs/images/sensor-interface.png) | ![USB, power and UART](docs/images/usb-power-uart.png) |

More figures: [full schematic](docs/images/schematic-full.png), [MCU minimum system](docs/images/mcu-minimum-system.png), [BH1750 interface](docs/images/bh1750-interface.png).

## Testing and current status

| Check | Result |
|---|---|
| Keil MDK build (ARM Compiler 5) | 0 errors, 0 warnings ([screenshot](docs/images/keil-build.png)) |
| GCC build, `-Wall -Wextra -Wconversion` | no warnings |
| Host-side unit tests ([`firmware/tests/test_host.c`](firmware/tests/test_host.c)) | **10 / 10 passed**: BME280 compensation, BH1750 lux conversion, frame building, parser with noise, corrupted payload and invalid length |
| Hardware bring-up and current measurement | **Not done yet.** The board has not been assembled, so the power figures in the report are datasheet-based estimates. |

![Host test output](docs/images/host-tests.png)

To run the host tests on a PC (any GCC):

```bash
cd firmware
gcc -O2 -Itests/stub -IAPP tests/test_host.c APP/protocol.c APP/bh1750.c -o test_host
./test_host
```

## Repository layout

```
firmware/
  APP/          application code: tasks, BME280 and BH1750 drivers, frame protocol
  Core/         CubeMX-generated startup, clock and peripheral init (+ FreeRTOS config)
  Drivers/      STM32L4 HAL and CMSIS (ST)
  Middlewares/  FreeRTOS kernel
  MDK-ARM/      Keil µVision project
  tests/        host-side unit tests with a HAL stub
  LowPower_DAQ_L476.ioc   STM32CubeMX configuration
hardware/       KiCad project: schematic and PCB layout
docs/images/    figures from the project report
```

## Build

1. Open `firmware/MDK-ARM/LowPower_DAQ_L476.uvprojx` in Keil µVision 5 with the STM32L4xx device pack installed.
2. Build, then flash with an ST-LINK over SWD.
3. Open a serial terminal on the CH340 COM port at 115200 8N1 in hex mode. With the default 2 s period, a DATA frame should arrive every 2 s.

Tools: STM32CubeMX 6.19.0 (FW_L4 V1.18.2), Keil MDK (ARM Compiler 5), FreeRTOS V10.3.1 with CMSIS-RTOS v2, KiCad.

## Next steps

- Assemble the board, run the hardware test procedure and measure the current at J3.
- Use Stop 2 mode with LPTIM1 as the RTOS tick and LPUART1 for wake-up, to bring the MCU current down to the microampere range.

## Acknowledgements

Thanks to [Hades-Highness](https://github.com/Hades-Highness) (Moussaoui Mohamed Charif) for his help with the hardware schematic and the firmware.

## License

My own code, hardware design and documentation are released under the [MIT License](LICENSE), **except the design report** (`docs/report.pdf`).

The report is © 2026 Pinky Jannatul Ferdous, all rights reserved. It is shared for reading only and may not be copied, republished or submitted as someone else's work.

### Third-party code

`firmware/Drivers` contains the STM32Cube HAL and CMSIS from STMicroelectronics and Arm. `firmware/Middlewares` contains FreeRTOS. Each keeps its own licence file in its folder.
