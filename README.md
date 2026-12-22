# SensiNerveX — STM32F405 Federated Learning Vibration Node

**Version 2.0.1**

[![Platform](https://img.shields.io/badge/Platform-STM32F405RGT6-blue)](https://www.st.com/en/microcontrollers-microprocessors/stm32f405rg.html)
[![Architecture](https://img.shields.io/badge/Architecture-ARM%20Cortex--M4F-green)](https://developer.arm.com/Processors/Cortex-M4)
[![License](https://img.shields.io/badge/License-MIT-yellow)](LICENSE)
[![Build](https://img.shields.io/badge/Build-arm--none--eabi--gcc-orange)](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads)

> **Research-grade embedded Federated Learning client for vibration anomaly detection.**  
> An STM32F405RGT6 node that samples a BMI270 at 100 Hz, builds 1-second feature windows, classifies vibration (Normal / Imbalance / Looseness) with a 500→16→3 network trained on the device, logs to SPI NOR flash and exchanges weights with a FedAvg server over RS-485. No dynamic memory allocation and no external ML framework.

---
## Pipeline

```
BMI270 (SPI1, data-ready on INT1) → complementary filter → feature window (500)
      → neural network → LEDs + NOR flash log
      → federated client → RS-485 → fed_server.py
```

### Neural Network Topology

```
Input Layer      Hidden Layer       Output Layer
[500 neurons] →  [16 neurons]   →   [3 neurons]
   Linear           ReLU            Softmax

W1: 500×16 = 8000 params    Cross-Entropy Loss
b1:      16 params           SGD (lr=0.01)
W2:  16×3 =   48 params      Xavier Init
b2:       3 params
─────────────────────
Total:     8067 params = 31.5 KB (float32)
```

## Hardware

| Function | Part | STM32 pins |
|---|---|---|
| IMU | BMI270 | SPI1: PA4 CS, PA5 SCK, PA6 MISO, PA7 MOSI, PB0 INT1 |
| Flash | T25S32 (4 MB) | SPI2: PB12 CS, PB13 SCK, PB14 MISO, PB15 MOSI |
| RS-485 | THVD1450, SM712 | USART1: PA9 TX, PA10 RX, PA8 DE and /RE |
| Debug UART | 3.3 V USB-UART | USART2: PA2 TX, PA3 RX, 115200 8N1 |
| LEDs | blue, red | PC8, PC9 (green is the 24 V power indicator) |
| Clock | 8 MHz HSE | PH0, PH1 (168 MHz SYSCLK) |
| Programming | SWD | PA13 SWDIO, PA14 SWCLK |

RS-485 on RJ45: pin 1 = A, pin 2 = B. Fit the termination jumpers at the ends of the line only.

| LEDs | Meaning |
|---|---|
| Blue on | Normal |
| Red on | Imbalance |
| Red blinking | Looseness |
| Both on | Federated round in progress |
| Red blinking fast | IMU initialisation failed |

## Build and Flash

```bash
sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi openocd stlink-tools
make -j8          # build/SensiNerveX_STM32.elf, .bin, .hex
make flash        # OpenOCD + ST-Link   (or: make flash_stl)
```

CMake: `cmake -B build -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake && cmake --build build`

## UART Commands (USART2)

| Key | Action |
|---|---|
| `0` `1` `2` | Set label: normal, imbalance, looseness |
| `c` | Calibrate gyroscope (board still, about 2 s) |
| `u` / `r` | Upload now / reset federated client |
| `s` / `w` | Federated status / weight statistics |
| `l` | Flash log statistics |
| `R` | Raw capture on/off (IMU samples and feature vectors) |
| `d` `D` `I` | Dump LOG, DATA, IMU as CSV |
| `E` then `y` | Erase the flash log |

## Flash Log

| Region | Size | Content | Capacity |
|---|---|---|---|
| LOG | 2 MB | window results and round summaries, always on | about 18 h |
| DATA | 1 MB | 500-value feature vectors, capture mode | 512 windows, about 8.5 min |
| IMU | 1 MB | 100 Hz samples, capture mode | about 5.5 min |

A full region stops recording until erased. Records carry a CRC and a session number.
Export with `python3 tools/flash_dump.py --port /dev/ttyUSB0 log -o log.csv`.
At 115200 baud a full region takes several minutes; sampling pauses during dump and erase.

## Federated Server

```bash
pip3 install pyserial numpy
python3 fed_server.py --port /dev/ttyUSB0 --save-models
```

Use a USB-RS485 adapter with automatic direction control. The protocol is unaddressed,
so connect one node per bus. To run without a server set `FL_STANDALONE_MODE 1U` in
`Core/Inc/Config.h`.

## Project Layout

```
Core/Inc, Core/Src
  main.c                 application, scheduler modules, UART commands
  BMI270.c               IMU driver        bmi270_config.c  Bosch configuration image (BSD-3)
  NorFlash.c             T25S32 driver     DataLogger.c     flash record logger
  RS485.c                direction control StatusLED.c      LED patterns
  ComplementaryFilter.c, FeatureExtractor.c, NeuralNetwork.c
  FederatedClient.c, Serialization.c, AppModule.c, Utils.c
fed_server.py            aggregation server
tools/flash_dump.py      flash log export
STM32CubeMX/             linker script and pin configuration guide
```

## Memory

Flash about 60 KB of 1 MB. SRAM about 105 KB of 128 KB. The 20 KB training buffer is in CCM RAM.

### Training Step Timing

| Operation          | Time @ 168 MHz, -O2 |
|-------------------|---------------------|
| NN_Forward()       | ~48 µs              |
| NN_Backward()      | ~180 µs             |
| NN_UpdateWeights() | ~95 µs              |
| **Total TrainStep**| **~323 µs**         |

Full FL round (10 local epochs): ~3.2 ms training + ~352 ms upload = ~355 ms total.

## Federated Learning Protocol

### FL Round Sequence

```
STM32 Node                          Aggregation Server
     │                                        │
     │── [COLLECTING] ──────────────────────► │
     │   10 labeled feature windows           │
     │                                        │
     │── [TRAINING] ────────────────────────► │
     │   10× NN_TrainStep() locally           │
     │                                        │
     │── [UPLOADING] ──────────────────────── │
     │   Binary FL packet (32,275 bytes)     ──► Receive
     │   RS-485 @ 921600 baud (~352 ms)        │
     │                                        │   FedAvg(W_1...W_N)
     │◄─ ACK (0xAC 0xAC) ────────────────── ◄── Send ACK
     │                                        │
     │── [DOWNLOADING] ◄────────────────────  │
     │◄── Global model (32,275 bytes) ──────◄── Send global model
     │                                        │
     │── [IDLE] ─────────────────────────── ► │
     │   Apply global model, clear buf        │
     └────────────────────────────────────────┘
```

### Packet Format

```
 Byte  0- 1:  Magic     0xFE01 (upload) / 0xFE02 (download)  [uint16 LE]
 Byte  2   :  Version   0x01                                  [uint8]
 Byte  3- 4:  NumWeights 8067                                 [uint16 LE]
 Byte  5-32272: Payload  W1|b1|W2|b2 as float32 LE            [8067×4 B]
 Byte  32273-32274: CRC-16/CCITT over bytes 0–32272           [uint16 LE]
 ─────────────────────────────────────────────────────────────
 Total: 32,275 bytes
```

## License

MIT License — see LICENSE file.  
Research use encouraged. Please cite this repository if used in publications.

---

## Authors

**SensiNerveX Project**  
Embedded Federated Learning for Vibration Anomaly Detection  
Target: IEEE Sensors Journal / IEEE Internet of Things Journal

*Built on STM32F405RGT6 + BMI270 + arm-none-eabi-gcc + OpenOCD*
