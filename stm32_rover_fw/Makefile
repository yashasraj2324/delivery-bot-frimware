TARGET = stm32_rover_fw

BUILD_DIR = build
CHECK_BUILD_DIR = build_check

ifeq ($(OS),Windows_NT)
  CUBE_FW_DIR ?= C:/Users/admin/STM32Cube/Repository/STM32Cube_FW_F4_V1.28.3
else
  CUBE_FW_DIR ?= /opt/stm32cube_fw
endif
GCC_WIN_DIR ?= C:/ST/STM32CubeIDE_2.2.0/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740/tools/bin

ifneq ($(wildcard $(GCC_WIN_DIR)/arm-none-eabi-gcc.exe),)
  CC = "$(GCC_WIN_DIR)/arm-none-eabi-gcc.exe"
  AS = "$(GCC_WIN_DIR)/arm-none-eabi-gcc.exe" -x assembler-with-cpp
  CP = "$(GCC_WIN_DIR)/arm-none-eabi-objcopy.exe"
  SZ = "$(GCC_WIN_DIR)/arm-none-eabi-size.exe"
else
  PREFIX ?= arm-none-eabi-
  CC = $(PREFIX)gcc
  AS = $(PREFIX)gcc -x assembler-with-cpp
  CP = $(PREFIX)objcopy
  SZ = $(PREFIX)size
endif

ifeq ($(wildcard Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c),)
  DRIVERS_DIR = $(CUBE_FW_DIR)/Drivers
else
  DRIVERS_DIR = Drivers
endif

ifeq ($(wildcard Middlewares/Third_Party/FreeRTOS/Source/tasks.c),)
  FREERTOS_DIR = $(CUBE_FW_DIR)/Middlewares/Third_Party/FreeRTOS/Source
else
  FREERTOS_DIR = Middlewares/Third_Party/FreeRTOS/Source
endif

MICROROS_INC_DIR ?= micro_ros_stm32cubemx_utils/microros_static_library/libmicroros/microros_include
MICROROS_LIB_DIR ?= micro_ros_stm32cubemx_utils/microros_static_library/libmicroros
MICROROS_EXTRA_DIR ?= micro_ros_stm32cubemx_utils/extra_sources
STUB_MICROROS_INC_DIR ?= ../tests/microros_stub_inc

MCU = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard

C_DEFS = -DUSE_HAL_DRIVER -DSTM32F446xx

COMMON_INC = \
  -ICore/Inc \
  -I$(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Inc \
  -I$(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Inc/Legacy \
  -I$(DRIVERS_DIR)/CMSIS/Device/ST/STM32F4xx/Include \
  -I$(DRIVERS_DIR)/CMSIS/Include \
  -I$(FREERTOS_DIR)/include \
  -I$(FREERTOS_DIR)/CMSIS_RTOS_V2 \
  -I$(FREERTOS_DIR)/portable/GCC/ARM_CM4F

CORE_C_SOURCES = $(sort $(wildcard Core/Src/*.c))

HAL_C_SOURCES = \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c_ex.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c \
  $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c

FREERTOS_C_SOURCES = \
  $(FREERTOS_DIR)/tasks.c \
  $(FREERTOS_DIR)/queue.c \
  $(FREERTOS_DIR)/list.c \
  $(FREERTOS_DIR)/timers.c \
  $(FREERTOS_DIR)/event_groups.c \
  $(FREERTOS_DIR)/portable/GCC/ARM_CM4F/port.c \
  $(FREERTOS_DIR)/portable/MemMang/heap_4.c \
  $(FREERTOS_DIR)/CMSIS_RTOS_V2/cmsis_os2.c

ASM_SOURCES = Core/Startup/startup_stm32f446retx.s

CORE_FLAGS = $(MCU) $(C_DEFS) -std=gnu11 -Og -g3 -Wall -Wextra -Werror -fdata-sections -ffunction-sections
VENDOR_FLAGS = $(MCU) $(C_DEFS) -std=gnu11 -Og -g3 -Wall -fdata-sections -ffunction-sections
ASFLAGS = $(MCU) -Og -g3 -Wall -fdata-sections -ffunction-sections

LDSCRIPT = STM32F446RETX_FLASH.ld
LDFLAGS = $(MCU) -specs=nano.specs -T$(LDSCRIPT) -L$(MICROROS_LIB_DIR) -lmicroros -lc -lm -lnosys -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections

# Full firmware build objects (using real micro-ROS static library)
MICROROS_EXTRA_SOURCES = \
  $(MICROROS_EXTRA_DIR)/custom_memory_manager.c \
  $(MICROROS_EXTRA_DIR)/microros_allocators.c \
  $(MICROROS_EXTRA_DIR)/microros_time.c
ALL_CORE_OBJS     = $(patsubst Core/Src/%.c,$(BUILD_DIR)/core/%.o,$(CORE_C_SOURCES))
ALL_UROS_EXTRA_OBJS = $(addprefix $(BUILD_DIR)/uros_extra/,$(notdir $(MICROROS_EXTRA_SOURCES:.c=.o)))
ALL_HAL_OBJS      = $(patsubst $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/%.c,$(BUILD_DIR)/hal/%.o,$(HAL_C_SOURCES))
ALL_FREERTOS_OBJS = $(addprefix $(BUILD_DIR)/rtos/,$(notdir $(FREERTOS_C_SOURCES:.c=.o)))
ALL_ASM_OBJS      = $(BUILD_DIR)/startup_stm32f446retx.o
ALL_OBJS          = $(ALL_CORE_OBJS) $(ALL_UROS_EXTRA_OBJS) $(ALL_HAL_OBJS) $(ALL_FREERTOS_OBJS) $(ALL_ASM_OBJS)

# Offline compile-check objects (using tests/microros_stub_inc)
CHK_CORE_OBJS     = $(patsubst Core/Src/%.c,$(CHECK_BUILD_DIR)/core/%.o,$(CORE_C_SOURCES))
CHK_HAL_OBJS      = $(patsubst $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/%.c,$(CHECK_BUILD_DIR)/hal/%.o,$(HAL_C_SOURCES))
CHK_FREERTOS_OBJS = $(addprefix $(CHECK_BUILD_DIR)/rtos/,$(notdir $(FREERTOS_C_SOURCES:.c=.o)))
CHK_ASM_OBJS      = $(CHECK_BUILD_DIR)/startup_stm32f446retx.o
CHK_OBJS          = $(CHK_CORE_OBJS) $(CHK_HAL_OBJS) $(CHK_FREERTOS_OBJS) $(CHK_ASM_OBJS)

ifeq ($(OS),Windows_NT)
  MKDIR_P = mkdir $(subst /,\,$(1)) 2>nul || exit 0
  RM_RF = if exist $(subst /,\,$(1)) rmdir /s /q $(subst /,\,$(1))
else
  MKDIR_P = mkdir -p $(1)
  RM_RF = rm -rf $(1)
endif

.PHONY: all check-compile print_cflags clean

print_cflags:
	@echo $(MCU) $(C_DEFS) -Os -fdata-sections -ffunction-sections

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin

check-compile: $(CHK_OBJS)
	@echo "[check-compile] All STM32 HAL, FreeRTOS CMSIS_V2, and Core/Src objects compiled cleanly."

$(BUILD_DIR)/$(TARGET).elf: $(ALL_OBJS)
	$(CC) $(ALL_OBJS) $(LDFLAGS) -o $@
	$(SZ) $@

$(BUILD_DIR)/$(TARGET).hex: $(BUILD_DIR)/$(TARGET).elf
	$(CP) -O ihex $< $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(CP) -O binary -S $< $@

# --- Full build rules ---
$(BUILD_DIR)/core/%.o: Core/Src/%.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) -c $(CORE_FLAGS) $(COMMON_INC) -I$(MICROROS_INC_DIR) $< -o $@

$(BUILD_DIR)/uros_extra/%.o: $(MICROROS_EXTRA_DIR)/%.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) -c $(VENDOR_FLAGS) $(COMMON_INC) -I$(MICROROS_INC_DIR) $< -o $@

$(BUILD_DIR)/hal/%.o: $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/%.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) -c $(VENDOR_FLAGS) $(COMMON_INC) $< -o $@

$(BUILD_DIR)/rtos/%.o: $(FREERTOS_DIR)/%.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) -c $(VENDOR_FLAGS) $(COMMON_INC) $< -o $@

$(BUILD_DIR)/rtos/port.o: $(FREERTOS_DIR)/portable/GCC/ARM_CM4F/port.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) -c $(VENDOR_FLAGS) $(COMMON_INC) $< -o $@

$(BUILD_DIR)/rtos/heap_4.o: $(FREERTOS_DIR)/portable/MemMang/heap_4.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) -c $(VENDOR_FLAGS) $(COMMON_INC) $< -o $@

$(BUILD_DIR)/rtos/cmsis_os2.o: $(FREERTOS_DIR)/CMSIS_RTOS_V2/cmsis_os2.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) -c $(VENDOR_FLAGS) $(COMMON_INC) $< -o $@

$(BUILD_DIR)/startup_stm32f446retx.o: $(ASM_SOURCES)
	@$(call MKDIR_P,$(dir $@))
	$(AS) -c $(ASFLAGS) $< -o $@

# --- Offline compile-check rules ---
$(CHECK_BUILD_DIR)/core/%.o: Core/Src/%.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) -c $(CORE_FLAGS) $(COMMON_INC) -I$(STUB_MICROROS_INC_DIR) $< -o $@

$(CHECK_BUILD_DIR)/hal/%.o: $(DRIVERS_DIR)/STM32F4xx_HAL_Driver/Src/%.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) -c $(VENDOR_FLAGS) $(COMMON_INC) $< -o $@

$(CHECK_BUILD_DIR)/rtos/%.o: $(FREERTOS_DIR)/%.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) -c $(VENDOR_FLAGS) $(COMMON_INC) $< -o $@

$(CHECK_BUILD_DIR)/rtos/port.o: $(FREERTOS_DIR)/portable/GCC/ARM_CM4F/port.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) -c $(VENDOR_FLAGS) $(COMMON_INC) $< -o $@

$(CHECK_BUILD_DIR)/rtos/heap_4.o: $(FREERTOS_DIR)/portable/MemMang/heap_4.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) -c $(VENDOR_FLAGS) $(COMMON_INC) $< -o $@

$(CHECK_BUILD_DIR)/rtos/cmsis_os2.o: $(FREERTOS_DIR)/CMSIS_RTOS_V2/cmsis_os2.c
	@$(call MKDIR_P,$(dir $@))
	$(CC) -c $(VENDOR_FLAGS) $(COMMON_INC) $< -o $@

$(CHECK_BUILD_DIR)/startup_stm32f446retx.o: $(ASM_SOURCES)
	@$(call MKDIR_P,$(dir $@))
	$(AS) -c $(ASFLAGS) $< -o $@

clean:
	@$(call RM_RF,$(BUILD_DIR))
	@$(call RM_RF,$(CHECK_BUILD_DIR))
