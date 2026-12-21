# 4WD Autonomous Indoor Delivery Robot — Firmware

Complete multi-MCU firmware for the 4WD indoor autonomous delivery robot:

- **STM32 Nucleo-F446RE** (`stm32_rover_fw/`): Real-time FreeRTOS + micro-ROS Jazzy node (`180 MHz`, `TIM1` HAL timebase, 20 kHz BTS7960 motor PWM capped at `<= 65%`, 4x optical encoders, 3x HC-SR04 round-robin ultrasonic sensors, MPU6050 100 Hz -> 50 Hz IMU with 2.0 s bias calibration & ZUPT, HDLC + CRC-16-CCITT over `USART1` @ `460800` baud).
- **ESP32 DevKit** (`uart_udp_bridge/`): Deterministic `4096`-byte HDLC <-> UDP4 `:8888` micro-ROS transport bridge (`Serial2` `GPIO16`/`GPIO17` @ `460800` baud to dynamic `WiFi.gatewayIP()`, 5 s task WDT, no HTTP server).
- **ESP32-CAM** (`esp32_cam_dock/`): AI-Thinker wireless rear/docking MJPEG stream (`http://rover-cam.local/stream`, `/capture`, `/health`), `5 V + Star GND` only.
- **Host Verification Suite** (`tests/`): Pure-C unit tests exercising production `hdlc.c` & `motor_safety.c`, `arm-none-eabi-gcc` HAL/FreeRTOS cross-compile check (`make -C stm32_rover_fw check-compile`), and `pytest` spec/pinout/security compliance tests.

> **Repository Policy:** Zero wrapper `.sh` scripts are used or committed anywhere in this repository, and real Wi-Fi credentials (`config.h`) are strictly excluded via `.gitignore`.

---

## 1. Repository Architecture

```text
delivery_bot_frimware/
├── .gitignore
├── README.md
├── stm32_rover_fw/                 # STM32CubeIDE + CubeMX project (STM32F446RETx)
│   ├── .project / .cproject        # STM32CubeIDE project metadata
│   ├── stm32_rover_fw.ioc          # CubeMX pin/clock/DMA/FreeRTOS configuration
│   ├── STM32F446RETX_FLASH.ld      # 512 KB Flash / 128 KB SRAM linker script
│   ├── colcon.meta                 # micro-ROS Jazzy static entity memory limits
│   ├── Makefile                    # Offline arm-none-eabi-gcc check-compile target
│   └── Core/
│       ├── Startup/                # startup_stm32f446retx.s
│       ├── Inc/                    # HAL, FreeRTOS, driver & micro-ROS headers
│       └── Src/                    # main.c, freertos.c, hdlc.c, motor_safety.c,
│                                   # motor_ctrl.c, encoders.c, mpu6050.c,
│                                   # ultrasonic.c, cubemx_transport.c, uros_app.c
├── uart_udp_bridge/                # ESP32 DevKit UART2 <-> UDP4 :8888 bridge
│   ├── uart_udp_bridge.ino
│   └── config.example.h            # Copy to config.h (gitignored) before flashing
├── esp32_cam_dock/                 # AI-Thinker ESP32-CAM docking MJPEG server
│   ├── esp32_cam_dock.ino
│   └── config.example.h            # Copy to config.h (gitignored) before flashing
└── tests/                          # Host verification & offline stub headers
    ├── test_firmware.c             # Tests production hdlc.c + motor_safety.c
    ├── test_spec_compliance.py     # Pinout, .ioc, colcon.meta, security & parity checks
    └── microros_stub_inc/          # Compile-check stubs ONLY (not linked on target)
```

---

## 2. STM32 Nucleo-F446RE Pinout & Complete Wiring Table (`#1`–`#36`)

### 2.1 MCU & Peripheral Pinout Summary

| Peripheral | Signal | STM32 Pin | Nucleo Label | `.ioc` Mode / Parameters | Connected Target |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `USART1` | `TX` | `PA9` (`FT`) | `D8 / CN10-21` | `460800` 8N1, `DMA2_Stream7` Ch4 Normal | ESP32 `GPIO16` (`RX2`) |
| `USART1` | `RX` | `PA10` (`FT`) | `D2 / CN9-3` | `460800` 8N1, `DMA2_Stream2` Ch4 Circular | ESP32 `GPIO17` (`TX2`) |
| `USART2` | `TX` | `PA2` | `D1 / CN9-2` | `115200` 8N1 debug console | ST-LINK VCP |
| `USART2` | `RX` | `PA3` | `D0 / CN9-1` | `115200` 8N1 debug console | ST-LINK VCP |
| `I2C1` | `SCL` | `PB8` (`FTf`) | `D15 / CN5-10` | Fast Mode `400 kHz`, NoPull (ext pull-up) | MPU6050 `SCL` (`0x68`) |
| `I2C1` | `SDA` | `PB9` (`FTf`) | `D14 / CN5-9` | Fast Mode `400 kHz`, NoPull (ext pull-up) | MPU6050 `SDA` (`AD0->GND`) |
| `TIM2` | `CH2` | `PB3` | `D3 / CN9-4` | PWM Gen CH2 (`AF1`), `PSC=0, ARR=4499` (`20 kHz`) | Left BTS7960 `RPWM` |
| `TIM2` | `CH3` | `PB10` | `D6 / CN9-7` | PWM Gen CH3 (`AF1`), `PSC=0, ARR=4499` (`20 kHz`) | Left BTS7960 `LPWM` |
| `TIM3` | `CH1` | `PB4` | `D5 / CN9-6` | PWM Gen CH1 (`AF2`), `PSC=0, ARR=4499` (`20 kHz`) | Right BTS7960 `RPWM` |
| `TIM3` | `CH2` | `PC7` | `D9 / CN10-19` | PWM Gen CH2 (`AF2`), `PSC=0, ARR=4499` (`20 kHz`) | Right BTS7960 `LPWM` |
| `GPIO_Out` | `MOTOR_EN` | `PB5` | `D4 / CN9-5` | Output PP, Init `LOW` (`RESET`), NoPull | Both BTS7960 `R_EN + L_EN` |
| `GPIO_Out` | `US_FRONT_TRIG` | `PA8` | `D7 / CN9-8` | Output PP, Init `LOW`, NoPull | Front HC-SR04 `TRIG` |
| `GPIO_EXTI6` | `US_FRONT_ECHO` | `PB6` (`FT`) | `D10 / CN10-17` | `RISING_FALLING`, `EXTI9_5_IRQn`, NoPull | Front HC-SR04 `ECHO` |
| `GPIO_Out` | `US_LEFT_TRIG` | `PA6` | `D12 / CN10-13` | Output PP, Init `LOW`, NoPull | Left HC-SR04 `TRIG` |
| `GPIO_EXTI7` | `US_LEFT_ECHO` | `PA7` (`FT`) | `D11 / CN10-15` | `RISING_FALLING`, `EXTI9_5_IRQn`, NoPull | Left HC-SR04 `ECHO` |
| `GPIO_Out` | `US_RIGHT_TRIG` | `PC6` | `CN10-4` | Output PP, Init `LOW`, NoPull | Right HC-SR04 `TRIG` |
| `GPIO_EXTI8` | `US_RIGHT_ECHO` | `PC8` (`FT`) | `CN10-2` | `RISING_FALLING`, `EXTI9_5_IRQn`, NoPull | Right HC-SR04 `ECHO` |
| `GPIO_EXTI12` | `ENC_FL` | `PB12` (`FT`) | `CN10-16` | `RISING_FALLING`, `EXTI15_10_IRQn`, NoPull | FL LM393 `DO` |
| `GPIO_EXTI13` | `ENC_FR` | `PB13` (`FT`) | `CN10-30` | `RISING_FALLING`, `EXTI15_10_IRQn`, NoPull | FR LM393 `DO` |
| `GPIO_EXTI14` | `ENC_RL` | `PB14` (`FT`) | `CN10-28` | `RISING_FALLING`, `EXTI15_10_IRQn`, NoPull | RL LM393 `DO` |
| `GPIO_EXTI15` | `ENC_RR` | `PB15` (`FT`) | `CN10-26` | `RISING_FALLING`, `EXTI15_10_IRQn`, NoPull | RR LM393 `DO` |
| `RCC` | `OSC_IN/OUT` | `PH0`, `PH1` | — | `HSE = 8 MHz` (`RCC_HSE_BYPASS` -> `180 MHz`) | ST-LINK MCO |
| `SYS` | `SWD` | `PA13`, `PA14` | — | `SYS_JTMS-SWDIO`, `SYS_JTCK-SWCLK` | ST-LINK Debugger |
| **UNASSIGNED** | **SAFETY FREE** | `PA4`, `PA5`, `PA0`, `PA1`, `PB0`, `PC0`, `PC1` | `D13/LD2`, `A0–A5` | **Strictly unassigned in `.ioc` & `MX_GPIO_Init`** | Kept free (NOT 5 V tolerant) |

> **Resource Invariants:**
> - **`TIM3` is dedicated exclusively to Right BTS7960 PWM (`PB4`/`PC7`).** HC-SR04 echo measurement uses `EXTI9_5_IRQn` + `DWT->CYCCNT` (`180 MHz` cycle counter) — never `TIM3`.
> - **`TIM1` is the HAL `SYS` timebase** (`SysTick` is reserved exclusively for FreeRTOS CMSIS_V2).
> - **`R_IS` and `L_IS`** on both BTS7960 (IBT-2) drivers remain **unconnected (NC)**.

### 2.2 Complete Numbered Point-to-Point Wire List (`#1`–`#36`)

| Wire # | Source Module & Pin | Destination Module & Pin | Rail / Signal Class | Notes |
| :---: | :--- | :--- | :--- | :--- |
| **1** | STM32 `PA9` (`D8 / CN10-21`, `FT`) | ESP32 DevKit `GPIO16` (`RX2`) | UART1 TX -> RX | `460800` baud HDLC |
| **2** | ESP32 DevKit `GPIO17` (`TX2`) | STM32 `PA10` (`D2 / CN9-3`, `FT`) | UART1 RX <- TX | `460800` baud HDLC |
| **3** | STM32 `PB8` (`D15 / CN5-10`, `FTf`) | MPU6050 `SCL` | I2C1 `400 kHz` | External pull-ups on GY-521 |
| **4** | STM32 `PB9` (`D14 / CN5-9`, `FTf`) | MPU6050 `SDA` | I2C1 `400 kHz` | `AD0 -> GND` (`0x68`) |
| **5** | STM32 `PA8` (`D7 / CN9-8`) | Front HC-SR04 `TRIG` | `3.3 V` Trigger | `10 us` pulse every `90 ms` |
| **6** | Front HC-SR04 `ECHO` (`5 V`) | STM32 `PB6` (`D10 / CN10-17`, `FT`) | `5 V` Echo (`FT`) | `EXTI6` + `DWT->CYCCNT` |
| **7** | STM32 `PA6` (`D12 / CN10-13`) | Left HC-SR04 `TRIG` | `3.3 V` Trigger | `10 us` pulse staggered `+30 ms` |
| **8** | Left HC-SR04 `ECHO` (`5 V`) | STM32 `PA7` (`D11 / CN10-15`, `FT`) | `5 V` Echo (`FT`) | `EXTI7` + `DWT->CYCCNT` |
| **9** | STM32 `PC6` (`CN10-4`) | Right HC-SR04 `TRIG` | `3.3 V` Trigger | `10 us` pulse staggered `+60 ms` |
| **10** | Right HC-SR04 `ECHO` (`5 V`) | STM32 `PC8` (`CN10-2`, `FT`) | `5 V` Echo (`FT`) | `EXTI8` + `DWT->CYCCNT` |
| **11** | STM32 `PB3` (`D3 / CN9-4`) | Left BTS7960 `RPWM` | `TIM2_CH2` `20 kHz` | Mutually exclusive with `LPWM` |
| **12** | STM32 `PB10` (`D6 / CN9-7`) | Left BTS7960 `LPWM` | `TIM2_CH3` `20 kHz` | Mutually exclusive with `RPWM` |
| **13** | STM32 `PB4` (`D5 / CN9-6`) | Right BTS7960 `RPWM` | `TIM3_CH1` `20 kHz` | Mutually exclusive with `LPWM` |
| **14** | STM32 `PC7` (`D9 / CN10-19`) | Right BTS7960 `LPWM` | `TIM3_CH2` `20 kHz` | Mutually exclusive with `RPWM` |
| **15** | STM32 `PB5` (`D4 / CN9-5`) | Left BTS7960 `R_EN + L_EN` | Shared E-Stop Enable | Defaults `LOW` on boot/fault |
| **16** | STM32 `PB5` (`D4 / CN9-5`) | Right BTS7960 `R_EN + L_EN` | Shared E-Stop Enable | `500 ms` `/cmd_vel` watchdog |
| **17** | FL LM393 Encoder `DO` | STM32 `PB12` (`CN10-16`, `FT`) | `EXTI12` | `40 ticks/rev`, `2 ms` DWT filter |
| **18** | FR LM393 Encoder `DO` | STM32 `PB13` (`CN10-30`, `FT`) | `EXTI13` | `40 ticks/rev`, `2 ms` DWT filter |
| **19** | RL LM393 Encoder `DO` | STM32 `PB14` (`CN10-28`, `FT`) | `EXTI14` | `40 ticks/rev`, `2 ms` DWT filter |
| **20** | RR LM393 Encoder `DO` | STM32 `PB15` (`CN10-26`, `FT`) | `EXTI15` | `40 ticks/rev`, `2 ms` DWT filter |
| **21** | Left BTS7960 `M+` | Left TT Motors (`FL + RL` parallel) `+` | Motor Power `+` | `<= 65%` PWM cap |
| **22** | Left BTS7960 `M-` | Left TT Motors (`FL + RL` parallel) `-` | Motor Power `-` | `<= 65%` PWM cap |
| **23** | Right BTS7960 `M+` | Right TT Motors (`FR + RR` parallel) `+` | Motor Power `+` | `<= 65%` PWM cap |
| **24** | Right BTS7960 `M-` | Right TT Motors (`FR + RR` parallel) `-` | Motor Power `-` | `<= 65%` PWM cap |
| **25** | STM32 `3V3` (`CN6-4`) | MPU6050 `VCC` | `+3.3 V` Logic | Clean onboard LDO |
| **26** | STM32 `3V3` (`CN6-4`) | Left BTS7960 `VCC` | **`+3.3 V` Logic!** | **NEVER `5 V`!** (`74HC244` fix) |
| **27** | STM32 `3V3` (`CN6-4`) | Right BTS7960 `VCC` | **`+3.3 V` Logic!** | **NEVER `5 V`!** (`74HC244` fix) |
| **28** | STM32 `3V3` (`CN6-4`) | All 4x LM393 Encoders `VCC` | **`+3.3 V` Logic!** | `3.3 V` digital output safety |
| **29** | Regulated `+5 V` Rail | ESP32 DevKit `VIN / 5V` | `+5 V` Power | From 5 V buck / powerbank |
| **30** | Regulated `+5 V` Rail | STM32 Nucleo `5V` (`CN6-5`) | `+5 V` Power | **Disconnect during ST-LINK USB flash!** |
| **31** | Regulated `+5 V` Rail | All 3x HC-SR04 `VCC` | `+5 V` Power | Ultrasonic sensor supply |
| **32** | Regulated `+5 V` Rail | ESP32-CAM `5V` | `+5 V` Power | Dedicated feed from 5 V rail |
| **33** | `2S` Li-ion Battery `+` (`7.4–8.4 V`) | Left BTS7960 `B+` | `+7.4 V` Motor Bus | Via main power switch/fuse |
| **34** | `2S` Li-ion Battery `+` (`7.4–8.4 V`) | Right BTS7960 `B+` | `+7.4 V` Motor Bus | Via main power switch/fuse |
| **35** | **Star Common `GND` Bus** | STM32 `GND` (`CN6-6`), ESP32 `GND`, MPU6050 `GND`, 3x HC-SR04 `GND`, ESP32-CAM `GND` | **Star GND** | Single common reference node |
| **36** | **Star Common `GND` Bus** | `2S` Battery `-`, Left & Right BTS7960 `B-` & `GND`, 4x LM393 Encoders `GND` | **Star GND** | Eliminates ground loops |

---

## 3. ROS 2 Jazzy & Transport Contract

### 3.1 `colcon.meta` & RTOS Resources
- **Clock:** `180 MHz` HSE PLL (`8 MHz` `RCC_HSE_BYPASS`, OverDrive enabled, `APB1 = 45 MHz` / Timers `90 MHz`, `APB2 = 90 MHz` / Timers `180 MHz`).
- **FreeRTOS (`CMSIS_V2`):** `configTOTAL_HEAP_SIZE = 49152` bytes (`48 KB`), `micro_ros_task` (`3000` words), `sensor_ctrl_task` (`1024` words @ `100 Hz` `vTaskDelayUntil`).
- **`stm32_rover_fw/colcon.meta`:**
  - `RMW_UXRCE_MAX_NODES=1`
  - `RMW_UXRCE_MAX_PUBLISHERS=8`
  - `RMW_UXRCE_MAX_SUBSCRIPTIONS=4`
  - `RMW_UXRCE_MAX_SERVICES=1`
  - `RMW_UXRCE_MAX_HISTORY=4`
- **Transport Framing (`cubemx_transport.c` <-> `uart_udp_bridge.ino`):**
  - `USART1` (`460800` baud, Circular RX DMA + Normal TX DMA) uses custom micro-ROS framing (`framing = false` passed to `rmw_uros_set_custom_transport`, HDLC `0x7E`/`0x7D` xor `0x20` + MSB-first CRC-16-CCITT `0x1021` init `0xFFFF` implemented in `hdlc.c`).
  - `ESP32` `Serial2` (`4096`-byte RX buffer) de-frames each HDLC packet and emits **one raw unframed XRCE-DDS packet per UDP4 datagram** to `WiFi.gatewayIP():8888`.

### 3.2 ROS 2 Topics (RELIABLE QoS)

| Topic | Type | Dir | Rate | Details |
| :--- | :--- | :---: | :---: | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Sub | Async | Clamped `v ∈ [-0.55, 0.55] m/s`, `w ∈ [-1.35, 1.35] rad/s`; `500 ms` watchdog |
| `/robot/estop` | `std_msgs/msg/Bool` | Sub | Async | `true` latches `PB5=LOW` & zeroes PWM; `false` clears latch without replaying stale velocity |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | Pub | `50 Hz` | `100 Hz` read -> 2:1 averaged, `frame_id="imu_link"`, `2.0 s` boot bias cal + ZUPT |
| `/wheel_ticks` | `std_msgs/msg/Int32MultiArray` | Pub | `50 Hz` | Signed `[FL, FR, RL, RR]` (`40 ticks/rev`, `2 ms` DWT blanking, `200 ms` coast-sign window) |
| `/motors/pwm_feedback` | `std_msgs/msg/Int16MultiArray` | Pub | `50 Hz` | `[pwm_L, pwm_R]` scaled `1000`, hard-capped `[-650, +650]` |
| `/range/front` | `sensor_msgs/msg/Range` | Pub | `~11.1 Hz` | `min=0.02 m`, `max=3.50 m`, `fov=0.26 rad`, `>18000 us -> +Inf`, `frame_id="us_front_link"` |
| `/range/left` | `sensor_msgs/msg/Range` | Pub | `~11.1 Hz` | Staggered `+30 ms` round-robin, `frame_id="us_left_link"` |
| `/range/right` | `sensor_msgs/msg/Range` | Pub | `~11.1 Hz` | Staggered `+60 ms` round-robin, `frame_id="us_right_link"` |

---

## 4. Electrical Safety & Pre-Power Multimeter Checklist

Perform every check below **with battery and 5 V power OFF** before first power-on:

- [ ] **BTS7960 Logic `VCC = 3.3 V` (NOT `5 V`):** Verify continuity from Left & Right BTS7960 `VCC` (Wires `#26`, `#27`) to Nucleo `3V3` (`CN6-4`), and confirm **zero** connection to the `+5 V` rail. Wiring `VCC` to `5 V` shifts the `74HC244` input buffer thresholds above `3.3 V` STM32 drive levels.
- [ ] **`R_IS` and `L_IS` Unconnected (NC):** Visually and ohmically verify that `R_IS` and `L_IS` pins on both BTS7960 modules are floating (**NC**) with no jumper wires attached.
- [ ] **HC-SR04 `ECHO` on `FT` Pins Only:** Verify Front/Left/Right `ECHO` wires (`#6`, `#8`, `#10`) terminate strictly on `PB6`, `PA7`, `PC8` (all `5 V`-tolerant `FT` pins). Confirm **`PA4`, `PA5 (D13/LD2)`, and `A0–A5` (`PA0, PA1, PA4, PB0, PC1, PC0`) have nothing connected.**
- [ ] **LM393 Optical Encoders `VCC = 3.3 V`:** Verify all 4 encoder `VCC` pins (Wire `#28`) connect to Nucleo `3V3` (`CN6-4`), NOT `+5 V`.
- [ ] **Star GND Continuity:** Measure `< 0.5 Ω` continuity between the central **Star GND** point and: 2S Battery `-`, Left & Right BTS7960 `B-` and logic `GND`, Nucleo `GND` (`CN6-6`), ESP32 `GND`, ESP32-CAM `GND`, MPU6050 `GND`, 3x HC-SR04 `GND`, and 4x LM393 `GND`.
- [ ] **No Rail-to-Rail Shorts:** Verify high resistance (`> 1 kΩ` / no beep) between: `+7.4 V` (`B+`) <-> `GND`, `+5 V` <-> `GND`, `+3.3 V` <-> `GND`, and `+5 V` <-> `+3.3 V`.
- [ ] **Disconnect Nucleo `5 V` (`CN6-5`) During ST-LINK USB Flashing:** Always unplug Wire `#30` (Nucleo `CN6-5` external `+5 V`) and switch OFF the 2S Li-ion battery before connecting the Nucleo ST-LINK USB cable to your PC.
- [ ] **Power-On Voltage Sanity (2S Motor Battery still OFF):** Power the `+5 V` rail only -> measure **`5.00 V ± 0.25 V`** on `VIN/5V` pins and **`3.30 V ± 0.10 V`** on Nucleo `CN6-4` before enabling the 2S Li-ion (`7.4–8.4 V`) motor supply.
- [ ] **2S Li-ion `<= 65%` PWM Cap Verified:** Confirm firmware keeps `motor_safety` output capped at `[-650, +650]` (`65%`) so `3–6 V` TT motors never experience full `8.4 V` continuous stall voltage.

---

## 5. Morning Upload Instructions

### 5.1 STM32 Nucleo-F446RE (`stm32_rover_fw/`)

1. **Build `libmicroros.a` (micro-ROS `jazzy` branch) using `colcon.meta`:**
   Use `micro_ros_stm32cubemx_utils` (`jazzy` branch) on Linux, WSL2, or Docker so `libmicroros.a` matches `stm32_rover_fw/colcon.meta` (`MAX_NODES=1, MAX_PUBLISHERS=8, MAX_SUBSCRIPTIONS=4, MAX_SERVICES=1, MAX_HISTORY=4`):
   ```bash
   git clone -b jazzy https://github.com/micro-ROS/micro_ros_stm32cubemx_utils.git stm32_rover_fw/micro_ros_stm32cubemx_utils
   ```
   Copy `stm32_rover_fw/colcon.meta` into the `micro_ros_stm32cubemx_utils/microros_static_library/library_generation/colcon.meta` path (or pass it to the builder container):
   ```powershell
   docker run --rm -v "${PWD}\stm32_rover_fw:/project" --env MICROROS_LIBRARY_FOLDER=micro_ros_stm32cubemx_utils/microros_static_library microros/micro_ros_static_library_builder:jazzy
   ```
   *(If running via STM32CubeIDE pre-build step on Windows with Docker Desktop, ensure `micro_ros_stm32cubemx_utils/microros_static_library_ide/libmicroros/include` is in the C include path and `-lmicroros` is in the linker library search path.)*

2. **Open & Configure in STM32CubeIDE (`2.2.0`+):**
   - Import `stm32_rover_fw/` via **File -> Open Projects from File System...**
   - **CubeMX `.ioc` Regeneration Note:** `stm32_rover_fw/stm32_rover_fw.ioc` already encodes the exact pinout, `180 MHz` HSE bypass clock, `TIM1` HAL timebase, `TIM2`/`TIM3` 20 kHz PWM, `DMA2` streams, NVIC priorities, and FreeRTOS `49152`-byte heap. If you ever regenerate from `.ioc` in CubeMX:
     - Never modify `/* USER CODE BEGIN */` / `/* USER CODE END */` sections in `Core/Src/*.c` or `Core/Inc/*.h`.
     - Confirm `TIM1` remains `SYS Timebase Source`, `TIM3` remains Right PWM only (`PB4`/`PC7`), `PA4`/`PA5`/`A0–A5` remain unassigned, and `configTOTAL_HEAP_SIZE` remains `49152`.

3. **Flash the Nucleo-F446RE:**
   - **Disconnect Wire `#30` (`CN6-5` external `+5 V`) and switch OFF the 2S Li-ion battery.**
   - Connect the Nucleo ST-LINK Mini/Micro-USB cable to your PC.
   - Build (`Project -> Build All`) and flash (`Run -> Run` or `STM32_Programmer_CLI -c port=SWD -w Debug/stm32_rover_fw.elf -v -rst`).

### 5.2 ESP32 DevKit (`uart_udp_bridge/`)

1. Copy the template config (never commit `config.h`):
   ```powershell
   Copy-Item uart_udp_bridge\config.example.h uart_udp_bridge\config.h
   ```
2. Edit `uart_udp_bridge\config.h` with your phone's Wi-Fi hotspot credentials:
   ```c
   #define WIFI_SSID      "YOUR_ACTUAL_HOTSPOT_SSID"
   #define WIFI_PASSWORD  "YOUR_ACTUAL_HOTSPOT_PASSWORD"
   #define AGENT_UDP_PORT 8888
   #define UART_BAUD      460800
   ```
3. In Arduino IDE (or `arduino-cli`):
   - Board: **`ESP32 Dev Module`** (`--fqbn esp32:esp32:esp32`)
   - Flash `uart_udp_bridge/uart_udp_bridge.ino` over USB.
4. Verify `UART2` cross-wiring:
   - ESP32 `GPIO16` (`RX2`) <- STM32 `PA9` (`USART1_TX`, Wire `#1`)
   - ESP32 `GPIO17` (`TX2`) -> STM32 `PA10` (`USART1_RX`, Wire `#2`)
   - Common Star `GND` (`#35`) and `+5 V` on `VIN/5V` (`#29`).

### 5.3 ESP32-CAM (`esp32_cam_dock/`)

1. Copy the template config (never commit `config.h`):
   ```powershell
   Copy-Item esp32_cam_dock\config.example.h esp32_cam_dock\config.h
   ```
2. Edit `esp32_cam_dock\config.h` with the same phone hotspot credentials (`CAM_MDNS_HOST` = `"rover-cam"`).
3. In Arduino IDE (or `arduino-cli`):
   - Board: **`AI Thinker ESP32-CAM`** (`--fqbn esp32:esp32:esp32cam`)
   - Connect via ESP32-CAM-MB USB dock (or pull `IO0 -> GND` with FTDI `5 V`), upload `esp32_cam_dock/esp32_cam_dock.ino`, remove `IO0 -> GND`, and press `RST`.
4. Mount on the rover and connect **only `5 V` (Wire `#32`, dedicated feed from `+5 V` rail) + Star `GND` (Wire `#35`)**.
5. Once connected to the phone hotspot, verify endpoints:
   - `http://rover-cam.local/health` -> JSON status (`ok`, `ip`, `rssi`, `psram`)
   - `http://rover-cam.local/capture` -> single JPEG frame (works non-blocking even while `/stream` is open)
   - `http://rover-cam.local/stream` -> live `10–15 fps` MJPEG stream

---

## 6. Bench-Test Checklist (**WHEELS LIFTED OFF GROUND!**)

> **MANDATORY SAFETY WARNING:** Before energizing the 2S Li-ion motor rail, **elevate the chassis on a bench stand or block** so all 4 wheels hang freely in mid-air and cannot drive off the desk.

### 6.1 Expected `USART2` (`115200` baud ST-LINK VCP) Boot & Runtime Logs

Open a `115200` 8N1 serial monitor on the ST-LINK Virtual COM Port (`PA2`/`PA3`) and press the black **RESET** (`B2`) button on the Nucleo while holding the rover completely still for the first `2.0 s`:

1. **Boot & Safety Init:**
   - Firmware prints boot banner (`180 MHz`, `PB5 MOTOR_EN=LOW`, PWM cap `650/1000`).
2. **MPU6050 Calibration (`2.0 s`):**
   - Prints calibration start (`200` valid samples @ `100 Hz`), then calibration completion with zeroed `ax/ay/gz` biases.
   - *(Keep the robot motionless during these `2.0 s`; if MPU6050 is unplugged, bounded `<= 5 ms` I2C timeouts prevent blocking and report I2C error recovery.)*
3. **micro-ROS Agent Handshake:**
   - Prints `WAITING_AGENT` while pinging `WiFi.gatewayIP():8888` through the ESP32 bridge.
   - Once `micro_ros_agent` is running on the phone, transitions `WAITING_AGENT` -> `AGENT_AVAILABLE` -> `AGENT_CONNECTED`.
   - If the phone hotspot or agent drops, transitions to `AGENT_DISCONNECTED`, immediately drops `PB5 = LOW`, stops motors, and re-enters `WAITING_AGENT`.
4. **E-Stop & Watchdog Logs:**
   - Publishing `true` to `/robot/estop` logs E-stop latch and immediately pulls `PB5 = LOW`.
   - Publishing `false` to `/robot/estop` logs E-stop clear (never replays stale `/cmd_vel`).
   - Stopping `/cmd_vel` publications for `> 500 ms` logs the `500 ms` watchdog trip and pulls `PB5 = LOW`.

### 6.2 Phone Termux (`proot-distro` Ubuntu 24.04) ROS 2 Jazzy Verification

1. Enable the Android **Wi-Fi Hotspot** (matching `config.h`) and enter Termux `proot-distro` Ubuntu 24.04:
   ```bash
   proot-distro login ubuntu
   source /opt/ros/jazzy/setup.bash
   ```
2. Start the micro-ROS UDP4 agent on port `8888`:
   ```bash
   ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
   ```
3. In a second Termux session (`proot-distro login ubuntu`), verify topics and publish rates:
   ```bash
   ros2 topic list
   ros2 topic hz /imu/data_raw /wheel_ticks /motors/pwm_feedback /range/front /range/left /range/right
   ```
   Expected rates:
   - `/imu/data_raw`: `~50 Hz`
   - `/wheel_ticks`: `~50 Hz`
   - `/motors/pwm_feedback`: `~50 Hz`
   - `/range/front`, `/range/left`, `/range/right`: `~11.1 Hz` each
4. Test E-stop latch/clear and `/cmd_vel` motor response (**wheels lifted off ground**):
   ```bash
   # Latch E-stop -> PB5=LOW, pwm_feedback=[0, 0]
   ros2 topic pub --once /robot/estop std_msgs/msg/Bool "{data: true}"
   # Clear E-stop (motors stay stopped until fresh /cmd_vel)
   ros2 topic pub --once /robot/estop std_msgs/msg/Bool "{data: false}"
   # Low-speed forward spin (press Ctrl-C after 2-3 s -> watchdog stops motors within 500 ms!)
   ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.20}, angular: {z: 0.0}}"
   ```
   Confirm `/motors/pwm_feedback` stays strictly within `[-650, +650]` and drops to `[0, 0]` within `500 ms` of stopping `/cmd_vel`.

### 6.3 Optical Encoder Bench-Test Note (`200 ms` Coast-Sign Window)

- Each optical encoder disk has 20 slots; with `GPIO_MODE_IT_RISING_FALLING` on `PB12..PB15` (`EXTI15_10_IRQn`) and a `2 ms` DWT blanking filter (`>= 360000` cycles @ `180 MHz`), each wheel produces **`40 ticks/rev`**.
- **Important (`200 ms` `last_nonzero_dir` window):** Because LM393 sensors are single-channel, firmware infers tick sign (`+1`/`-1`) from active motor PWM direction and preserves `last_nonzero_dir` for **`200 ms`** after PWM returns to `0` to capture wheel coasting; after `200 ms` idle, `motor_safety_encoder_dir()` returns **`0`** to reject stationary EMI vibration.
- **Therefore, bench encoder tests MUST spin the wheels via low `/cmd_vel` PWM** (e.g. `linear.x: 0.18` forward, then `-0.18` reverse) rather than spinning wheels by hand while disarmed:
  1. Mark one spoke on each of the 4 wheels (`FL`, `FR`, `RL`, `RR`).
  2. Stream `ros2 topic echo /wheel_ticks` while commanding slow forward `/cmd_vel` for 1 full wheel revolution -> verify each wheel increments by **`+40` ticks/rev**.
  3. Command slow reverse `/cmd_vel` -> verify each wheel decrements by **`-40` ticks/rev**.

### 6.4 Ultrasonic & Camera Bench Check

- Hold a flat target ~`0.30 m` in front of Front, Left, and Right HC-SR04 sensors sequentially while echoing `/range/front`, `/range/left`, and `/range/right` -> confirm `~0.30 m` readings without cross-talk, and `+inf` when aimed at open space (`> 18000 us` echo timeout).
- Open `http://rover-cam.local/stream` and `http://rover-cam.local/capture` simultaneously from your phone browser -> verify smooth `10–15 fps` MJPEG video and instant JPEG capture.

---

## 7. Host Verification Commands (Windows PowerShell 5.1)

Run all host checks from the repository root (`C:\Users\admin\teamwork_projects\delivery_bot_frimware`):

1. **Host C Unit Tests (compiles production `hdlc.c` + `motor_safety.c`):**
   ```powershell
   gcc -std=c11 -Wall -Wextra -Werror -Istm32_rover_fw/Core/Inc tests/test_firmware.c stm32_rover_fw/Core/Src/hdlc.c stm32_rover_fw/Core/Src/motor_safety.c -o tests/test_firmware.exe; .\tests\test_firmware.exe
   ```
2. **Offline STM32 Cross-Compile Check (`arm-none-eabi-gcc` + `STM32Cube_FW_F4_V1.28.3`):**
   ```powershell
   & "C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.200.202604021615\tools\bin\make.exe" -C stm32_rover_fw check-compile
   ```
3. **Spec, Pinout, Security & Parity Test Suite:**
   ```powershell
   pytest -v tests/test_spec_compliance.py
   ```
4. **ESP32 Arduino CLI Compile Check (with ESP32 core installed):**
   ```powershell
   arduino-cli compile --fqbn esp32:esp32:esp32 uart_udp_bridge
   arduino-cli compile --fqbn esp32:esp32:esp32cam esp32_cam_dock
   ```

---

## 8. Git Push Instructions

If `origin` credentials are not yet authenticated on the machine, commit locally and push `main` manually after authenticating with GitHub CLI (`gh auth login`) or a GitHub Personal Access Token:

```powershell
git remote -v
# origin  https://github.com/yashasraj2324/delivery-bot-frimware.git (fetch/push)

git status
git push -u origin main
```
