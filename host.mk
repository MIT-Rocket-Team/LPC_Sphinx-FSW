##########################################################################################################################
# Cross-Platform Host Makefile (Windows / macOS / Linux)
# Swapped Platform/STM to Platform/Host and stripped MCU-specific components
##########################################################################################################################

# ------------------------------------------------
# Generic Makefile (based on host gcc/clang)
# ------------------------------------------------

# Detect the operating system
OS := $(shell uname -s 2>/dev/null || echo Windows_NT)

######################################
# target
######################################
NAME = sphinx-fc-firm-v2

# OS-specific target extensions and commands
ifneq ($(filter Windows_NT MINGW% MSYS% CYGWIN%,$(OS)),)
    TARGET  := $(NAME).exe
    RM      := del /Q /S
    MKDIR   := mkdir
    FIX_SL  = $(subst /,\,$1)
    PLATFORM_DEF := -DWIN
else ifeq ($(OS),Darwin)
    TARGET := $(NAME)
    RM      := rm -rf
    MKDIR   := mkdir -p
    FIX_SL  = $1
    PLATFORM_DEF := -DMACOS -DUNIX
else
    TARGET  := $(NAME)
    RM      := rm -rf
    MKDIR   := mkdir -p
    FIX_SL  = $1
    PLATFORM_DEF := -DLINUX -DUNIX
endif

######################################
# building variables
######################################
# debug build?
DEBUG = 1
# optimization
OPT = -Og

######################################
# paths
######################################
# Build path
BUILD_DIR = build-host

######################################
# source
######################################
# C sources
C_SOURCES = 

# Wildcard inclusions
C_SOURCES += $(wildcard Shared/**/*.c)
C_SOURCES += $(wildcard App/**/*.c)
C_SOURCES += $(wildcard App/Algorithm/**/*.c)
C_SOURCES += $(wildcard App/Algorithm/**/**/*.c)
C_SOURCES += $(wildcard App/Algorithm/*.c)

# Platform/Host logic
C_SOURCES += $(wildcard Platform/Host/**/*.c)
C_SOURCES += $(wildcard Platform/Host/*.c)

# EmbeddedLapack
C_SOURCES += $(wildcard EmbeddedLapack/**/*.c)
C_SOURCES += $(wildcard EmbeddedLapack/**/**/*.c)

print-%:
	@echo '$*=$($*)'

ASM_SOURCES = 
ASMM_SOURCES = 

#######################################
# binaries
#######################################
# Use standard system gcc/clang
CC = gcc
SZ = size

#######################################
# CFLAGS
#######################################
# Macros for host gcc
C_DEFS = \
$(PLATFORM_DEF) \
-DSIM \
# -DDISABLE_LINK \

# C includes (Targeting Platform/Host instead of Platform/STM)
C_INCLUDES = \
-IShared/Algorithm \
-IShared/IO \
-IShared/State \
-IApp/Algorithm/radio_receive \
-IApp/Algorithm/radio_send \
-IApp/Algorithm/sphinx_health \
-IApp/Algorithm/altimeter \
-IApp/Algorithm/pid \
-IApp/Algorithm/ekf/ekf_update_accel \
-IApp/Algorithm/ekf/ekf_update_alt \
-IApp/Algorithm/ekf/ekf_update_gps \
-IApp/Algorithm/ekf/ekf_update_magn \
-IApp/Algorithm/ekf/ekf_predict \
-IApp/utils \
-IApp/config \
-IApp/data \
-IPlatform/Host \
-IPlatform/Host/interface \
-IPlatform/Host/State \
-IEmbeddedLapack \
-IEmbeddedLapack/LinearAlgebra \
-IApp/Algorithm/pid \
-IApp/Algorithm/read/read_imu \
-IApp/Algorithm/read/read_alt \
-IApp/Algorithm/read/read_gps \
-IApp/Algorithm/read/read_magn \
-IApp/Algorithm/calibrate/calibrate_imu \
-IApp/Algorithm/calibrate/calibrate_alt \
-IApp/Algorithm/calibrate/calibrate_magn \
-IApp/Algorithm/actuator/prop_steering \
-IApp/Algorithm/actuator/tvc_steering \
-IApp/Algorithm/actuator/tvc_moment_to_beta \
-IApp/Algorithm/actuator/thrust_scaling \
-IApp/Algorithm/radio_send/alg_radio_send \
-IApp/Algorithm/radio_receive/alg_radio_receive \
-IApp/Algorithm/sphinx_health_alg_health_check \
-IApp/Algorithm/flight_status \


# Compile gcc flags
CFLAGS += $(C_DEFS) $(C_INCLUDES) $(OPT) -Wall -fdata-sections -ffunction-sections

ifeq ($(DEBUG), 1)
    CFLAGS += -g -gdwarf-2
endif

# Generate dependency information
CFLAGS += -MMD -MP -MF"$(@:%.o=%.d)"

# extra flags
CFLAGS += -Wno-unused-function -Wno-address

#######################################
# LDFLAGS
#######################################
LIBS = -lm
ifneq ($(filter Windows_NT MINGW% MSYS% CYGWIN%,$(OS)),)
    LIBS += -lws2_32
endif
LIBDIR = 
ifeq ($(OS),Darwin)
    # Apple ld64
    LDFLAGS += -Wl,-dead_strip
    LDFLAGS += -Wl,-map,$(BUILD_DIR)/$(NAME).map
else
    # GNU ld
    LDFLAGS = $(LIBDIR) $(LIBS) -Wl,-Map=$(BUILD_DIR)/$(NAME).map,--cref
endif

# Omit --gc-sections on macOS since the Apple linker handles dead code stripping differently
ifneq ($(OS),Darwin)
    LDFLAGS += -Wl,--gc-sections
endif

# default action: build the application
all: $(BUILD_DIR)/$(TARGET)

#######################################
# build the application
#######################################
# list of objects
OBJECTS = $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))

$(BUILD_DIR)/%.o: %.c host.mk | $(BUILD_DIR)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET): $(OBJECTS) host.mk
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SZ) $@

$(BUILD_DIR):
	@$(MKDIR) $(call FIX_SL,$(BUILD_DIR))

#######################################
# clean up
#######################################
clean:
	@$(RM) $(call FIX_SL,$(BUILD_DIR))
	
#######################################
# tests
#######################################
# each tests/test_<name>.c becomes build-host/test_<name>, linked against the app objects.
# tests provide their own main() and fake IO, so the host entry point / IO / state machine are left out.
TEST_SOURCES = $(wildcard tests/test_*.c)
TEST_BINS    = $(addprefix $(BUILD_DIR)/,$(notdir $(TEST_SOURCES:.c=)))
TEST_OBJECTS = $(filter-out $(BUILD_DIR)/host_main.o $(BUILD_DIR)/host_io.o $(BUILD_DIR)/host_state_machine.o,$(OBJECTS))

$(BUILD_DIR)/test_%: tests/test_%.c $(TEST_OBJECTS) | $(BUILD_DIR)
	@echo "LINK $@"
	@$(CC) $(C_DEFS) $(C_INCLUDES) $(OPT) -g $< $(TEST_OBJECTS) $(LIBS) -o $@

# usage: make -f host.mk test
test: $(TEST_BINS)
	@for t in $(TEST_BINS); do echo "== $$t"; ./$$t || exit 1; done

.PHONY: all clean test

#######################################
# dependencies
#######################################
-include $(wildcard $(BUILD_DIR)/*.d)

# *** EOF ***
