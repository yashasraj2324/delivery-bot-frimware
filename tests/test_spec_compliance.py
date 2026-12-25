from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
STM32_DIR = REPO_ROOT / "stm32_rover_fw"
IOC_PATH = STM32_DIR / "stm32_rover_fw.ioc"
COLCON_META_PATH = STM32_DIR / "colcon.meta"
BRIDGE_DIR = REPO_ROOT / "uart_udp_bridge"
CAM_DIR = REPO_ROOT / "esp32_cam_dock"
README_PATH = REPO_ROOT / "README.md"
GITIGNORE_PATH = REPO_ROOT / ".gitignore"

CUBEIDE_MAKE = Path(
    r"C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins"
    r"\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.200.202604021615"
    r"\tools\bin\make.exe"
)


def parse_ioc(path: Path) -> dict[str, str]:
    assert path.exists(), f"Missing .ioc file: {path}"
    data: dict[str, str] = {}
    for raw_line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        if "=" in line:
            k, v = line.split("=", 1)
            data[k.strip()] = v.strip()
    return data


def _pin_signals(ioc: dict[str, str]) -> dict[str, str]:
    """Map normalized pin name (e.g. 'PB3') -> Signal value."""
    signals: dict[str, str] = {}
    for key, val in ioc.items():
        if key.endswith(".Signal"):
            pin_raw = key[: -len(".Signal")]
            # Handle escaped CubeMX pin names like 'PB3\\ (JTDO/TRACESWO)' or 'PA13\\ (JTMS-SWDIO)'
            pin_norm = pin_raw.split("\\")[0].split(" ")[0].strip()
            signals[pin_norm] = val
    return signals


def test_ioc_mcu_clocks_and_sys_timebase() -> None:
    ioc = parse_ioc(IOC_PATH)

    mcu = ioc.get("Mcu.UserName") or ioc.get("Mcu.Name") or ""
    assert "STM32F446RE" in mcu, f"Unexpected MCU in .ioc: {mcu}"

    # SYS timebase MUST be TIM1 (not SysTick, which is reserved for FreeRTOS)
    sys_vals = {k: v for k, v in ioc.items() if k.startswith("SYS.")}
    assert any("TIM1" in v for v in sys_vals.values()), (
        f"SYS timebase must use TIM1 in .ioc, found: {sys_vals}"
    )

    # 180 MHz system clock from 8 MHz HSE
    hse_val = ioc.get("RCC.HSE_VALUE")
    assert hse_val == "8000000", f"Expected RCC.HSE_VALUE=8000000, got {hse_val}"

    sysclk = (
        ioc.get("RCC.SYSCLKFreq_VALUE")
        or ioc.get("RCC.HCLKFreq_Value")
        or ioc.get("RCC.PLLCLKFreq_Value")
    )
    assert sysclk == "180000000", f"Expected 180 MHz system clock in .ioc, got {sysclk}"


def test_ioc_exact_pinout_and_forbidden_pins() -> None:
    ioc = parse_ioc(IOC_PATH)
    sigs = _pin_signals(ioc)

    expected_patterns = {
        "PA9": r"^USART1_TX$",
        "PA10": r"^USART1_RX$",
        "PA2": r"^USART2_TX$",
        "PA3": r"^USART2_RX$",
        "PB8": r"^I2C1_SCL$",
        "PB9": r"^I2C1_SDA$",
        "PB3": r"^(?:S_)?TIM2_CH2$",
        "PB10": r"^(?:S_)?TIM2_CH3$",
        "PB4": r"^(?:S_)?TIM3_CH1$",
        "PC7": r"^(?:S_)?TIM3_CH2$",
        "PB5": r"^GPIO_Output$",
        "PA8": r"^GPIO_Output$",
        "PB6": r"^(?:GPIO_EXTI|GPXTI)6$",
        "PA6": r"^GPIO_Output$",
        "PA7": r"^(?:GPIO_EXTI|GPXTI)7$",
        "PC6": r"^GPIO_Output$",
        "PC8": r"^(?:GPIO_EXTI|GPXTI)8$",
        "PB12": r"^(?:GPIO_EXTI|GPXTI)12$",
        "PB13": r"^(?:GPIO_EXTI|GPXTI)13$",
        "PB14": r"^(?:GPIO_EXTI|GPXTI)14$",
        "PB15": r"^(?:GPIO_EXTI|GPXTI)15$",
    }

    for pin, pattern in expected_patterns.items():
        actual = sigs.get(pin)
        assert actual is not None and re.match(pattern, actual), (
            f"Pin {pin}: expected signal matching {pattern}, got {actual!r}"
        )

    for exti_pin in ["PB6", "PA7", "PC8", "PB12", "PB13", "PB14", "PB15"]:
        assert ioc.get(f"{exti_pin}.GPIO_Mode") == "GPIO_MODE_IT_RISING_FALLING", (
            f"EXTI pin {exti_pin} must use GPIO_MODE_IT_RISING_FALLING"
        )

    # PA4, PA5 (D13/LD2), and A0-A5 (PA0, PA1, PA4, PB0, PC1, PC0) MUST be unassigned
    forbidden_pins = ["PA0", "PA1", "PA4", "PA5", "PB0", "PC0", "PC1"]
    for fpin in forbidden_pins:
        assert fpin not in sigs, f"Forbidden pin {fpin} must remain unassigned, got {sigs[fpin]}"
        matching_keys = [
            k for k in ioc
            if re.match(rf"^{fpin}(?:[.\s\\]|$)", k)
        ]
        assert not matching_keys, f"Forbidden pin {fpin} has .ioc entries: {matching_keys}"

    # TIM3 must NOT be assigned to HC-SR04 (only CH1/CH2 PWM on PB4/PC7)
    tim3_keys = {k: v for k, v in ioc.items() if k.startswith("TIM3.")}
    for k, v in tim3_keys.items():
        assert "Input" not in v and "Echo" not in v and "Capture" not in k, (
            f"TIM3 must not be used for HC-SR04 echo capture: {k}={v}"
        )
    for pin, sig in sigs.items():
        if "TIM3" in sig:
            assert pin in {"PB4", "PC7"}, f"Unexpected TIM3 pin assignment: {pin}={sig}"


def test_ioc_peripherals_dma_and_freertos() -> None:
    ioc = parse_ioc(IOC_PATH)

    # USART1 460800 + Circular RX DMA + Normal TX DMA
    assert ioc.get("USART1.BaudRate") == "460800", (
        f"USART1 baud must be 460800, got {ioc.get('USART1.BaudRate')}"
    )
    dma_text = "\n".join(f"{k}={v}" for k, v in ioc.items() if "Dma" in k or "DMA" in k)
    assert "USART1_RX" in dma_text and "DMA_CIRCULAR" in dma_text, (
        "USART1_RX must use DMA_CIRCULAR in .ioc"
    )
    assert "USART1_TX" in dma_text and "DMA_NORMAL" in dma_text, (
        "USART1_TX must use DMA_NORMAL in .ioc"
    )
    assert "DMA2_Stream2" in dma_text and "DMA2_Stream7" in dma_text, (
        "USART1 DMA must use DMA2_Stream2 (RX) and DMA2_Stream7 (TX)"
    )

    # USART2 115200
    assert ioc.get("USART2.BaudRate") == "115200", (
        f"USART2 baud must be 115200, got {ioc.get('USART2.BaudRate')}"
    )

    # I2C1 400 kHz
    i2c_speed = ioc.get("I2C1.ClockSpeed") or ioc.get("I2C1.I2C_Speed")
    assert i2c_speed == "400000", f"I2C1 speed must be 400000, got {i2c_speed}"

    # FreeRTOS heap >= 49152 and tasks
    heap_str = ioc.get("FREERTOS.TOTAL_HEAP_SIZE") or ioc.get("FREERTOS.configTOTAL_HEAP_SIZE")
    assert heap_str is not None and int(heap_str) >= 49152, (
        f"FREERTOS TOTAL_HEAP_SIZE must be >= 49152, got {heap_str}"
    )

    freertos_tasks_val = " ".join(
        v for k, v in ioc.items() if k.startswith("FREERTOS.Tasks")
    )
    assert "micro_ros_task" in freertos_tasks_val and "3000" in freertos_tasks_val, (
        f"micro_ros_task with stack 3000 missing in .ioc FREERTOS.Tasks: {freertos_tasks_val}"
    )
    assert "sensor_ctrl_task" in freertos_tasks_val and "1024" in freertos_tasks_val, (
        f"sensor_ctrl_task with stack 1024 missing in .ioc FREERTOS.Tasks: {freertos_tasks_val}"
    )


def test_stm32_source_contracts() -> None:
    freertos_cfg = (STM32_DIR / "Core" / "Inc" / "FreeRTOSConfig.h").read_text(encoding="utf-8")
    assert re.search(r"configTOTAL_HEAP_SIZE\s+.*49152", freertos_cfg), (
        "FreeRTOSConfig.h must set configTOTAL_HEAP_SIZE >= 49152"
    )
    assert re.search(r"configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY\s+5\b", freertos_cfg)

    main_c = (STM32_DIR / "Core" / "Src" / "main.c").read_text(encoding="utf-8")
    assert "HAL_PWREx_EnableOverDrive" in main_c
    assert "460800" in main_c
    assert "115200" in main_c
    assert "400000" in main_c
    assert "4499" in main_c

    # Verify forbidden pins are never touched in main.c / gpio init
    for fpin_pair in [
        ("GPIOA", "GPIO_PIN_0"),
        ("GPIOA", "GPIO_PIN_1"),
        ("GPIOA", "GPIO_PIN_4"),
        ("GPIOA", "GPIO_PIN_5"),
        ("GPIOB", "GPIO_PIN_0"),
        ("GPIOC", "GPIO_PIN_0"),
        ("GPIOC", "GPIO_PIN_1"),
    ]:
        # Check no GPIO init or write targets these pins on those ports
        assert not re.search(
            rf"{fpin_pair[0]}[^;]{{0,120}}\b{fpin_pair[1]}\b", main_c, re.DOTALL
        ), f"Forbidden pin {fpin_pair} referenced in main.c"

    uros_app_c = (STM32_DIR / "Core" / "Src" / "uros_app.c").read_text(encoding="utf-8")
    for topic in [
        "/cmd_vel",
        "/robot/estop",
        "/imu/data_raw",
        "/wheel_ticks",
        "/motors/pwm_feedback",
        "/range/front",
        "/range/left",
        "/range/right",
    ]:
        assert topic in uros_app_c, f"Topic {topic} missing in uros_app.c"
    # Telemetry publishers and cmd_vel use best-effort QoS (lossy Wi-Fi link);
    # estop stays reliable via the default init.
    assert "rclc_publisher_init_best_effort" in uros_app_c
    assert "rclc_subscription_init_best_effort" in uros_app_c
    assert "rclc_subscription_init_default" in uros_app_c

    transport_c = (STM32_DIR / "Core" / "Src" / "cubemx_transport.c").read_text(encoding="utf-8")
    assert re.search(
        r"rmw_uros_set_custom_transport\s*\(\s*false\s*,",
        uros_app_c + "\n" + transport_c,
    ), "micro-ROS app/transport must register rmw_uros_set_custom_transport(false, ...)"

    # Gate-2 regression 1: freertos.c passes calibrated && healthy to motor_ctrl_step_10ms
    freertos_c = (STM32_DIR / "Core" / "Src" / "freertos.c").read_text(encoding="utf-8")
    assert re.search(
        r"motor_ctrl_step_10ms\s*\([^;]*mpu6050_is_calibrated\s*\(\s*\)\s*&&\s*mpu6050_is_healthy\s*\(\s*\)\s*\)",
        freertos_c,
    ), "freertos.c must gate gyro_ready on mpu6050_is_calibrated() && mpu6050_is_healthy()"

    # Gate-2 regression 2: cubemx_transport.c ISR-to-task reset flag, 2x tx_dma_buf, timeout >= 100 ms
    assert "rx_err_reset_pending" in transport_c, (
        "cubemx_transport.c must use ISR-to-task rx_err_reset_pending flag"
    )
    err_cb_match = re.search(
        r"void\s+HAL_UART_ErrorCallback\s*\([^)]*\)\s*\{(?P<body>.*?)\n\}",
        transport_c,
        re.DOTALL,
    )
    assert err_cb_match is not None, "HAL_UART_ErrorCallback missing in cubemx_transport.c"
    err_cb_body = err_cb_match.group("body")
    assert "rx_err_reset_pending" in err_cb_body, (
        "HAL_UART_ErrorCallback must signal rx_err_reset_pending"
    )
    assert "hdlc_decoder_init" not in err_cb_body, (
        "HAL_UART_ErrorCallback must NOT mutate rx_dec directly inside ISR"
    )
    assert re.search(
        r"tx_dma_buf\s*\[\s*HDLC_MAX_FRAME_BYTES\s*\*\s*([2-9]|\d{2,})U?\b",
        transport_c,
    ), "tx_dma_buf must be sized >= HDLC_MAX_FRAME_BYTES * 2 for worst-case HDLC stuffing"
    tx_to_match = re.search(r"#define\s+TX_DMA_TIMEOUT_MS\s+(\d+)U?\b", transport_c)
    assert tx_to_match is not None and int(tx_to_match.group(1)) >= 100, (
        "TX_DMA_TIMEOUT_MS must be >= 100 ms"
    )


def test_colcon_meta_exact_limits() -> None:
    assert COLCON_META_PATH.exists(), f"Missing {COLCON_META_PATH}"
    raw_text = COLCON_META_PATH.read_text(encoding="utf-8")
    meta = json.loads(raw_text)

    expected = {
        "RMW_UXRCE_MAX_NODES": "1",
        "RMW_UXRCE_MAX_PUBLISHERS": "8",
        "RMW_UXRCE_MAX_SUBSCRIPTIONS": "4",
        "RMW_UXRCE_MAX_SERVICES": "1",
        "RMW_UXRCE_MAX_HISTORY": "4",
    }

    # Check both structured cmake-args and exact key=value tokens
    flattened = json.dumps(meta)
    for k, v in expected.items():
        assert re.search(rf"-D{k}={v}\b", flattened), (
            f"colcon.meta missing -D{k}={v}: {meta}"
        )


def test_esp32_sketches_and_security() -> None:
    # .gitignore rules
    assert GITIGNORE_PATH.exists(), "Missing .gitignore"
    gi = GITIGNORE_PATH.read_text(encoding="utf-8")
    assert "config.h" in gi, ".gitignore must ignore config.h"
    assert any(line.strip() == "build_check/" for line in gi.splitlines()), (
        ".gitignore must explicitly ignore build_check/"
    )

    # No committed config.h with real secrets
    # A local, gitignored config.h is fine; it just must not be tracked by git.
    for cfg in (BRIDGE_DIR / "config.h", CAM_DIR / "config.h"):
        tracked = subprocess.run(
            ["git", "ls-files", "--error-unmatch", str(cfg.relative_to(REPO_ROOT))],
            cwd=REPO_ROOT, capture_output=True,
        ).returncode == 0
        assert not tracked, f"{cfg.relative_to(REPO_ROOT)} must not be committed"

    # No unnecessary .sh wrapper scripts anywhere
    # (tracked files only; untracked vendored trees are not part of the repo)
    tracked = subprocess.run(
        ["git", "ls-files", "*.sh"], cwd=REPO_ROOT, capture_output=True, text=True
    ).stdout.split()
    sh_files = [f for f in tracked if f]
    assert not sh_files, f"Unnecessary shell wrapper scripts found: {sh_files}"

    # uart_udp_bridge
    bridge_ino = BRIDGE_DIR / "uart_udp_bridge.ino"
    bridge_cfg = BRIDGE_DIR / "config.example.h"
    assert bridge_ino.exists(), "Missing uart_udp_bridge/uart_udp_bridge.ino"
    assert bridge_cfg.exists(), "Missing uart_udp_bridge/config.example.h"

    cfg_txt = bridge_cfg.read_text(encoding="utf-8")
    assert "YOUR_HOTSPOT_SSID" in cfg_txt
    assert "YOUR_HOTSPOT_PASSWORD" in cfg_txt
    assert "8888" in cfg_txt
    assert "460800" in cfg_txt

    b_src = bridge_ino.read_text(encoding="utf-8")
    b_src_no_comments = re.sub(r"//.*?$|/\*.*?\*/", "", b_src, flags=re.MULTILINE | re.DOTALL)
    assert "WiFi.gatewayIP()" in b_src_no_comments, "uart_udp_bridge.ino must use WiFi.gatewayIP()"
    assert "192.168.43.1" not in b_src, "uart_udp_bridge.ino must NOT hardcode 192.168.43.1"
    assert "460800" in b_src_no_comments or "UART_BAUD" in b_src_no_comments
    assert "4096" in b_src_no_comments
    assert "0x7E" in b_src_no_comments and "0x7D" in b_src_no_comments
    assert "0x1021" in b_src_no_comments
    assert "esp_task_wdt" in b_src_no_comments
    for forbidden_http in ["WebServer", "AsyncWebServer", "WiFiServer", "esp_http_server"]:
        assert forbidden_http not in b_src_no_comments, (
            f"uart_udp_bridge.ino must have NO HTTP server (found {forbidden_http})"
        )

    # esp32_cam_dock
    cam_ino = CAM_DIR / "esp32_cam_dock.ino"
    cam_cfg = CAM_DIR / "config.example.h"
    assert cam_ino.exists(), "Missing esp32_cam_dock/esp32_cam_dock.ino"
    assert cam_cfg.exists(), "Missing esp32_cam_dock/config.example.h"

    cam_cfg_txt = cam_cfg.read_text(encoding="utf-8")
    assert "YOUR_HOTSPOT_SSID" in cam_cfg_txt
    assert "YOUR_HOTSPOT_PASSWORD" in cam_cfg_txt
    assert "rover-cam" in cam_cfg_txt

    c_src = cam_ino.read_text(encoding="utf-8")
    assert "WIFI_STA" in c_src
    assert "WIFI_PS_NONE" in c_src
    assert "MDNS.begin" in c_src and ("rover-cam" in c_src or "CAM_MDNS_HOST" in c_src)
    assert "/stream" in c_src
    assert "/capture" in c_src
    assert "CAMERA_GRAB_LATEST" in c_src
    assert "fb_count" in c_src
    assert re.search(
        r"if\s*\(\s*streamTaskHandle\s*==\s*xTaskGetCurrentTaskHandle\s*\(\s*\)\s*\)\s*\{\s*streamTaskHandle\s*=\s*nullptr\s*;",
        c_src,
        re.DOTALL,
    ), "esp32_cam_dock.ino must guard streamTaskHandle = nullptr with xTaskGetCurrentTaskHandle()"


def test_readme_checklist_and_docs() -> None:
    assert README_PATH.exists(), "Missing README.md"
    readme = README_PATH.read_text(encoding="utf-8")
    readme_low = readme.lower()

    assert "stm32cubeide" in readme_low or "cubemx" in readme_low
    assert "multimeter" in readme_low
    assert (
        "wheels off" in readme_low
        or "wheels-off-ground" in readme_low
        or "off the ground" in readme_low
        or "wheels lifted off ground" in readme_low
    )
    assert "usart2" in readme_low and "115200" in readme_low
    assert "3.3" in readme and "pb5" in readme_low
    assert "uart_udp_bridge" in readme and "esp32_cam_dock" in readme


def test_host_c_unit_tests_compile_and_pass() -> None:
    gcc = shutil.which("gcc")
    assert gcc is not None, "MinGW gcc not found on PATH"

    exe_path = REPO_ROOT / "tests" / "test_firmware.exe"
    cmd = [
        gcc,
        "-std=c11",
        "-Wall",
        "-Wextra",
        "-Werror",
        f"-I{STM32_DIR / 'Core' / 'Inc'}",
        str(REPO_ROOT / "tests" / "test_firmware.c"),
        str(STM32_DIR / "Core" / "Src" / "hdlc.c"),
        str(STM32_DIR / "Core" / "Src" / "motor_safety.c"),
        "-o",
        str(exe_path),
    ]
    comp = subprocess.run(cmd, cwd=REPO_ROOT, capture_output=True, text=True)
    assert comp.returncode == 0, f"gcc build failed:\n{comp.stdout}\n{comp.stderr}"

    run = subprocess.run([str(exe_path)], cwd=REPO_ROOT, capture_output=True, text=True)
    assert run.returncode == 0, f"test_firmware.exe failed:\n{run.stdout}\n{run.stderr}"
    assert "ALL FIRMWARE UNIT TESTS PASSED" in run.stdout


def test_stm32_arm_none_eabi_check_compile() -> None:
    make_bin = str(CUBEIDE_MAKE) if CUBEIDE_MAKE.exists() else shutil.which("make")
    assert make_bin is not None, "GNU Make not found"

    res = subprocess.run(
        [make_bin, "-C", str(STM32_DIR), "check-compile"],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
    )
    assert res.returncode == 0, (
        f"STM32 arm-none-eabi-gcc check-compile failed:\n{res.stdout}\n{res.stderr}"
    )
