################################################################################
# \file Makefile
# \version 1.0
#
# \brief
# Top-level application make file.
#
################################################################################
# \copyright
# Copyright 2018-2023, Cypress Semiconductor Corporation (an Infineon company)
# SPDX-License-Identifier: Apache-2.0
# 
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
# 
#     http://www.apache.org/licenses/LICENSE-2.0
# 
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
################################################################################


################################################################################
# Basic Configuration
################################################################################

MTB_TYPE=COMBINED

# Target board/hardware (BSP).
# To change the target, it is recommended to use the Library manager
# ('make modlibs' from command line), which will also update Eclipse IDE launch
# configurations. If TARGET is manually edited, ensure TARGET_<BSP>.mtb with a
# valid URL exists in the application, run 'make getlibs' to fetch BSP contents
# and update or regenerate launch configurations for your IDE.
TARGET=APP_KIT_XMC47_RELAX_V1

# Name of application (used to derive name of final linked file).
#
# If APPNAME is edited, ensure to update or regenerate launch
# configurations for your IDE.
APPNAME=mtb-example-xmc-empty-app

# Name of toolchain to use. Options include:
#
# GCC_ARM -- GCC provided with ModusToolbox IDE
# ARM     -- ARM Compiler (must be installed separately)
# IAR     -- IAR Compiler (must be installed separately)
#
# See also: CY_COMPILER_PATH below
TOOLCHAIN=GCC_ARM

# Default build configuration. Options include:
#
# Debug -- build with minimal optimizations, focus on debugging.
# Release -- build with full optimizations
# Custom -- build with custom configuration, set the optimization flag in CFLAGS
#
# If CONFIG is manually edited, ensure to update or regenerate launch configurations
# for your IDE.
CONFIG=Debug

# If set to "true" or "1", display full command-lines when building.
VERBOSE=


################################################################################
# Advanced Configuration
################################################################################

# Enable optional code that is ordinarily disabled by default.
#
# Available components depend on the specific targeted hardware and firmware
# in use. In general, if you have
#
#    COMPONENTS=foo bar
#
# ... then code in directories named COMPONENT_foo and COMPONENT_bar will be
# added to the build
#
COMPONENTS=

# Like COMPONENTS, but disable optional code that was enabled by default.
DISABLE_COMPONENTS=

# By default the build system automatically looks in the Makefile's directory
# tree for source code and builds it. The SOURCES variable can be used to
# manually add source code to the build process from a location not searched
# by default, or otherwise not found by the build system.
SOURCES=

# Like SOURCES, but for include directories. Value should be paths to
# directories (without a leading -I).
INCLUDES=

# Add additional defines to the build process (without a leading -D).
DEFINES=

# glove (default): all five sensors, calibrated against the hand, sent over XBee
# to the hand board (root DEMO=fingers). flex-cal: one sensor, read by the PC
# script (context/flex-calibration.md). flex: the old angle display.
DEMO ?= glove
# DEMO=glove calibration: hand poses per direction (3..11), readings averaged
# per pose (1..50), and the fewest ADC counts a sensor must change between open
# and closed to be calibrated.
FLEX_CAL_LEVELS ?= 7
FLEX_CAL_SAMPLES ?= 10
FLEX_MIN_SPAN ?= 100
# DEMO=glove smoothing, above 0 up to 1: lower is smoother but slower, 1 is off.
FLEX_EMA_ALPHA ?= 0.5
# DEMO=glove: 1 = read the LSM303 IMU on the back of the glove (SDA P0.5, SCL
# P0.11) and send the hand's roll and pitch to the arm board in the finger
# packets (context/imu.md); 0 = fingers only.
IMU ?= 1
# DEMO=glove IMU mounting built in: a file in calibration/imu/ (saved there by
# scripts/glove-terminal.py after z or t), picked as for the finger calibration:
# the most recent. Set it to another file's name, or to none for the default
# mounting (chip flat, x arrow toward the fingers).
IMU_CALIBRATION_DIR=../calibration/imu
IMU_CALIBRATION_FILE ?= $(notdir $(firstword $(lastword $(sort $(wildcard $(IMU_CALIBRATION_DIR)/[0-9]*.h))) \
                         $(sort $(wildcard $(IMU_CALIBRATION_DIR)/*.h))))
# DEMO=glove calibration built in, and followed at startup: a file in
# calibration/glove/ (saved there by scripts/glove-terminal.py). The default is
# the most recent: files are named by the time they were saved
# (2026-12-09_15-42-10.h), so that is the last of those by name. Without any, the
# first .h file there by name. Set it to another file's name to start with that
# one, or to none to start uncalibrated.
FLEX_CALIBRATION_DIR=../calibration/glove
FLEX_CALIBRATION_FILE ?= $(notdir $(firstword $(lastword $(sort $(wildcard $(FLEX_CALIBRATION_DIR)/[0-9]*.h))) \
                          $(sort $(wildcard $(FLEX_CALIBRATION_DIR)/*.h))))
FLEX_SENSOR_ID ?= 2
FLEX_ADC_GROUP ?= VADC_G0
FLEX_ADC_CHANNEL ?= 0
FLEX_ADC_RESULT ?= 0
FLEX_SAMPLES ?= 16
FLEX_REPORT_MS ?= 100

DEMO_LDFLAGS=
ifeq ($(DEMO),glove)
DEFINES+=APP_GLOVE FLEX_CAL_LEVELS=$(FLEX_CAL_LEVELS) FLEX_CAL_SAMPLES=$(FLEX_CAL_SAMPLES)
DEFINES+=FLEX_MIN_SPAN=$(FLEX_MIN_SPAN) FLEX_EMA_ALPHA=$(FLEX_EMA_ALPHA)
SOURCES+=../library/finger_packet.c
INCLUDES+=../library
ifeq ($(IMU),1)
DEFINES+=GLOVE_IMU
SOURCES+=../library/hand_imu.c ../library/lsm303.c ../library/hand_tilt.c ../library/i2c_master.c
ifneq ($(filter-out none,$(IMU_CALIBRATION_FILE)),)
ifeq ($(wildcard $(IMU_CALIBRATION_DIR)/$(IMU_CALIBRATION_FILE)),)
$(error IMU_CALIBRATION_FILE: no $(IMU_CALIBRATION_FILE) in calibration/imu)
endif
# glove.c includes it as "imu/<name>", found through ../calibration.
DEFINES+=IMU_CALIBRATION_FILE='"imu/$(IMU_CALIBRATION_FILE)"'
INCLUDES+=../calibration
endif
else ifneq ($(IMU),0)
$(error IMU must be 0 or 1)
endif
ifneq ($(filter-out none,$(FLEX_CALIBRATION_FILE)),)
ifeq ($(wildcard $(FLEX_CALIBRATION_DIR)/$(FLEX_CALIBRATION_FILE)),)
$(error FLEX_CALIBRATION_FILE: no $(FLEX_CALIBRATION_FILE) in calibration/glove)
endif
# glove_track.c includes it as "glove/<name>", found through ../calibration.
DEFINES+=FLEX_CALIBRATION_FILE='"glove/$(FLEX_CALIBRATION_FILE)"'
INCLUDES+=../calibration
endif
# Float printing for the calibration line, and a bigger stack than the 2 KB default.
DEMO_LDFLAGS=-u_printf_float -Wl,--defsym=stack_size=8192
else ifeq ($(DEMO),flex-cal)
DEFINES+=APP_FLEX_CALIBRATION FLEX_SENSOR_ID=$(FLEX_SENSOR_ID)
DEFINES+=FLEX_ADC_GROUP=$(FLEX_ADC_GROUP) FLEX_ADC_CHANNEL=$(FLEX_ADC_CHANNEL) FLEX_ADC_RESULT=$(FLEX_ADC_RESULT)
DEFINES+=FLEX_SAMPLES=$(FLEX_SAMPLES) FLEX_REPORT_MS=$(FLEX_REPORT_MS)
SOURCES+=../library/calibration_terminal.c
else ifneq ($(DEMO),flex)
$(error DEMO must be glove, flex or flex-cal)
endif

# Select softfp or hardfp floating point. Default is softfp.
VFP_SELECT=

# Additional / custom C compiler flags.
#
# NOTE: Includes and defines should use the INCLUDES and DEFINES variable
# above.
CFLAGS=

# Additional / custom C++ compiler flags.
#
# NOTE: Includes and defines should use the INCLUDES and DEFINES variable
# above.
CXXFLAGS=

# Additional / custom assembler flags.
#
# NOTE: Includes and defines should use the INCLUDES and DEFINES variable
# above.
ASFLAGS=

# Additional / custom linker flags.
LDFLAGS=$(DEMO_LDFLAGS)

# Additional / custom libraries to link in to the application.
LDLIBS=

# Path to the linker script to use (if empty, use the default linker script).
LINKER_SCRIPT=

# Custom pre-build commands to run.
PREBUILD=

# Custom post-build commands to run.
POSTBUILD=


################################################################################
# Paths
################################################################################

# Relative path to the project directory (default is the Makefile's directory).
#
# This controls where automatic source code discovery looks for code.
CY_APP_PATH=

# Relative path to the shared repo location.
#
# All .mtb files have the format, <URI>#<COMMIT>#<LOCATION>. If the <LOCATION> field
# begins with $$ASSET_REPO$$, then the repo is deposited in the path specified by
# the CY_GETLIBS_SHARED_PATH variable. The default location is one directory level
# above the current app directory.
# This is used with CY_GETLIBS_SHARED_NAME variable, which specifies the directory name.
CY_GETLIBS_SHARED_PATH=../../

# Directory name of the shared repo location.
#
CY_GETLIBS_SHARED_NAME=mtb_shared

# Absolute path to the compiler's "bin" directory.
#
# The default depends on the selected TOOLCHAIN (GCC_ARM uses the ModusToolbox
# IDE provided compiler by default).
CY_COMPILER_PATH=


# Locate ModusToolbox IDE helper tools folders in default installation
# locations for Windows, Linux, and macOS.
CY_WIN_HOME=$(subst \,/,$(USERPROFILE))
CY_TOOLS_PATHS ?= $(wildcard \
    $(CY_WIN_HOME)/ModusToolbox/tools_* \
    $(HOME)/ModusToolbox/tools_* \
    /Applications/ModusToolbox/tools_*)

# If you install ModusToolbox IDE in a custom location, add the path to its
# "tools_X.Y" folder (where X and Y are the version number of the tools
# folder). Make sure you use forward slashes.
CY_TOOLS_PATHS+=

# Default to the newest installed tools folder, or the users override (if it's
# found).
CY_TOOLS_DIR=$(lastword $(sort $(wildcard $(CY_TOOLS_PATHS))))

ifeq ($(CY_TOOLS_DIR),)
$(error Unable to find any of the available CY_TOOLS_PATHS -- $(CY_TOOLS_PATHS). On Windows, use forward slashes.)
endif

$(info Tools Directory: $(CY_TOOLS_DIR))

include $(CY_TOOLS_DIR)/make/start.mk
