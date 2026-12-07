#******************************************************************************
#
# Makefile - Standalone build for LaunchPadFlightController
# No external dependencies - works on Windows with Git Bash/MSYS2
#
#******************************************************************************

#==============================================================================
# Toolchain Configuration
#==============================================================================

PREFIX = arm-none-eabi
CC = $(PREFIX)-gcc
LD = $(PREFIX)-gcc
AR = $(PREFIX)-ar
OBJCOPY = $(PREFIX)-objcopy
OBJDUMP = $(PREFIX)-objdump
SIZE = $(PREFIX)-size

#==============================================================================
# Project Configuration
#==============================================================================

PART = TM4C123GH6PM
TARGET = LaunchPadFlightController
COMPILER = gcc
ROOT = ../lib
FREERTOS_ROOT = ../FreeRTOS

# Build flags
UART_DEBUG = 0
USE_MAG = 1
USE_BARO = 1
USE_SONAR = 1
USE_LIDAR_LITE = 1
USE_FLOW_SENSOR = 0
ONESHOT125 = 1
STEP_ACRO_SELF_LEVEL = 0
STEP_ALTITUDE_HOLD = 0
STEP_HEADING_HOLD = 0

BUILD_FLAGS = -DUART_DEBUG=$(UART_DEBUG) -DUSE_MAG=$(USE_MAG)
BUILD_FLAGS += -DUSE_BARO=$(USE_BARO) -DUSE_SONAR=$(USE_SONAR)
BUILD_FLAGS += -DUSE_LIDAR_LITE=$(USE_LIDAR_LITE) -DUSE_FLOW_SENSOR=$(USE_FLOW_SENSOR)
BUILD_FLAGS += -DONESHOT125=$(ONESHOT125)
BUILD_FLAGS += -DSTEP_ACRO_SELF_LEVEL=$(STEP_ACRO_SELF_LEVEL)
BUILD_FLAGS += -DSTEP_ALTITUDE_HOLD=$(STEP_ALTITUDE_HOLD)
BUILD_FLAGS += -DSTEP_HEADING_HOLD=$(STEP_HEADING_HOLD)

#==============================================================================
# Compiler Flags
#==============================================================================

# Architecture flags
ARCH_FLAGS = -mcpu=cortex-m4 -mthumb -mthumb-interwork
FPU_FLAGS = -mfpu=fpv4-sp-d16 -mfloat-abi=softfp

# Include paths
INCLUDES = -I$(ROOT) -I$(ROOT)/inc -I$(ROOT)/driverlib -I$(ROOT)/utils -I.
INCLUDES += -I$(FREERTOS_ROOT)/include -I$(ROOT)/FreeRTOS-Kernel/include

# Compiler flags
CFLAGS = $(ARCH_FLAGS) $(FPU_FLAGS)
CFLAGS += -DTARGET_IS_BLIZZARD_RB1 -DPART_$(PART)
CFLAGS += -DUART_BUFFERED -DUART_BUFFERED1
CFLAGS += $(BUILD_FLAGS)
CFLAGS += $(INCLUDES)
CFLAGS += -Wall -Wextra -Wshadow
CFLAGS += -ffunction-sections -fdata-sections
CFLAGS += -g -O2
CFLAGS += -Wdouble-promotion -Wunsafe-loop-optimizations -Wunused-parameter -Woverflow

#==============================================================================
# Linker Flags
#==============================================================================

LDFLAGS = $(ARCH_FLAGS) $(FPU_FLAGS)
LDFLAGS += -T $(TARGET).ld
LDFLAGS += -Wl,--gc-sections
LDFLAGS += -Wl,--entry=ResetISR
LDFLAGS += -Wl,--print-memory-usage

#==============================================================================
# Source Files
#==============================================================================

# Application source files (all .c files in current directory)
SRCS = $(wildcard *.c)
TARGET_OBJS = $(addprefix $(COMPILER)/,$(patsubst %.c,%.o,$(SRCS)))

# Additional objects
UTIL_OBJ = $(COMPILER)/uartstdio.o
DRIVER_LIB = $(ROOT)/driverlib/$(COMPILER)/libdriver.a

# FreeRTOS kernel and the Cortex-M4F port used by this board.
FREERTOS_CORE_SRCS = $(FREERTOS_ROOT)/tasks.c $(FREERTOS_ROOT)/queue.c
FREERTOS_CORE_SRCS += $(FREERTOS_ROOT)/list.c $(FREERTOS_ROOT)/timers.c
FREERTOS_CORE_OBJS = $(patsubst $(FREERTOS_ROOT)/%.c,$(COMPILER)/freertos_%.o,$(FREERTOS_CORE_SRCS))
FREERTOS_PORT_OBJS = $(COMPILER)/freertos_port.o $(COMPILER)/freertos_heap_4.o

# All objects
OBJS = $(TARGET_OBJS) $(UTIL_OBJ) $(FREERTOS_CORE_OBJS) $(FREERTOS_PORT_OBJS)

# Output files
PROJECT_ELF = $(COMPILER)/$(TARGET).axf
PROJECT_BIN = $(COMPILER)/$(TARGET).bin
PROJECT_HEX = $(COMPILER)/$(TARGET).hex

# OpenOCD is used for Windows flashing when LMFlash is unavailable.
OPENOCD ?= openocd.exe
OPENOCD_CONFIG ?= board/ti_ek-tm4c123gxl.cfg

#==============================================================================
# Directory Creation (Windows/Unix compatible)
#==============================================================================

ifeq ($(OS),Windows_NT)
    MKDIR = mkdir
    RM = rm -f
    RMDIR = rm -rf
    NULL = NUL
else
    MKDIR = mkdir -p
    RM = rm -f
    RMDIR = rm -rf
    NULL = /dev/null
endif

$(COMPILER):
	@$(MKDIR) $(COMPILER) 2>$(NULL) || true

#==============================================================================
# Build Rules
#==============================================================================

# Default target
all: $(COMPILER) $(PROJECT_ELF) $(PROJECT_BIN) $(PROJECT_HEX)
	@echo ""
	@echo "========================================"
	@echo "Build complete!"
	@echo "----------------------------------------"
	@$(SIZE) $(PROJECT_ELF)
	@echo "----------------------------------------"
	@echo "Binary:  $(PROJECT_BIN)"
	@echo "Hex:     $(PROJECT_HEX)"
	@echo "ELF:     $(PROJECT_ELF)"
	@echo "========================================"

# Compile application source files
$(COMPILER)/%.o: %.c
	@echo "  Compiling: $(notdir $<)"
	$(CC) -c $< $(CFLAGS) -o $@

# Compile uartstdio
$(COMPILER)/uartstdio.o: $(ROOT)/utils/uartstdio.c
	@echo "  Compiling: $(notdir $<)"
	$(CC) -c $< $(CFLAGS) -o $@

# Compile the FreeRTOS kernel sources.
$(COMPILER)/freertos_%.o: $(FREERTOS_ROOT)/%.c
	@echo "  Compiling FreeRTOS: $(notdir $<)"
	$(CC) -c $< $(CFLAGS) -o $@

$(COMPILER)/freertos_port.o: $(FREERTOS_ROOT)/portable/port.c
	@echo "  Compiling FreeRTOS: port.c"
	$(CC) -c $< $(CFLAGS) -o $@

$(COMPILER)/freertos_heap_4.o: $(FREERTOS_ROOT)/portable/heap_4.c
	@echo "  Compiling FreeRTOS: heap_4.c"
	$(CC) -c $< $(CFLAGS) -o $@

# Link
$(PROJECT_ELF): $(OBJS) $(DRIVER_LIB)
	@echo ""
	@echo "  Linking..."
	$(LD) $(LDFLAGS) $(OBJS) $(DRIVER_LIB) -lm -o $@

# Generate binary
$(PROJECT_BIN): $(PROJECT_ELF)
	@echo "  Generating binary..."
	$(OBJCOPY) -O binary $< $@

# Generate hex
$(PROJECT_HEX): $(PROJECT_ELF)
	@echo "  Generating hex..."
	$(OBJCOPY) -O ihex $< $@

#==============================================================================
# Utility Targets
#==============================================================================

clean:
	@echo "Cleaning..."
	@$(RMDIR) $(COMPILER) 2>$(NULL) || true
	@$(RM) $(ROOT)/utils/*.o 2>$(NULL) || true
	@$(RM) $(ROOT)/utils/*.d 2>$(NULL) || true
	@echo "Clean complete."

flash: all
ifeq ($(OS),Windows_NT)
	@echo "Flashing using OpenOCD..."
	@$(OPENOCD) -f $(OPENOCD_CONFIG) -c "program $(PROJECT_BIN) verify reset exit 0x00000000"
else
	@echo "Flashing using lm4flash..."
	@lm4flash -v $(PROJECT_BIN)
endif

# Compatibility alias: upload the built image to the connected board.
upload: flash

bin: all
	@echo "Binary file created: $(PROJECT_BIN)"

debug:
	@echo "========================================"
	@echo "Build Configuration:"
	@echo "----------------------------------------"
	@echo "CC:       $(CC)"
	@echo "CFLAGS:   $(CFLAGS)"
	@echo "LDFLAGS:  $(LDFLAGS)"
	@echo "SRCS:     $(SRCS)"
	@echo "OBJS:     $(OBJS)"
	@echo "DRIVER_LIB: $(DRIVER_LIB)"
	@echo "========================================"

help:
	@echo "========================================"
	@echo "LaunchPadFlightController Build System"
	@echo "========================================"
	@echo ""
	@echo "Targets:"
	@echo "  all     - Build the project (default)"
	@echo "  bin     - Build the project (binary only)"
	@echo "  clean   - Remove all build artifacts"
	@echo "  flash   - Build and flash to device"
	@echo "  upload  - Alias for flash"
	@echo "  debug   - Show build configuration"
	@echo "  help    - Show this help message"
	@echo ""
	@echo "Requirements:"
	@echo "  - ARM GCC toolchain in PATH"
	@echo "  - TivaWare library in $(ROOT)"
	@echo "  - Git Bash or MSYS2 (for Windows)"
	@echo "========================================"

#==============================================================================
# Dependencies
#==============================================================================

# Generate automatic dependencies
$(COMPILER)/%.d: %.c
	@$(CC) -MM $(CFLAGS) $< > $@.$$$$; \
	sed 's,\($*\)\.o[ :]*,\1.o $@ : ,g' < $@.$$$$ > $@; \
	rm -f $@.$$$$

# Include dependencies
ifneq ($(MAKECMDGOALS),clean)
-include $(wildcard $(COMPILER)/*.d) __dummy__
endif

# Rebuild when makefile changes
$(OBJS): Makefile

#==============================================================================
# Phony Targets
#==============================================================================

.PHONY: all clean flash upload debug help bin

#******************************************************************************
# End of Makefile
#******************************************************************************
