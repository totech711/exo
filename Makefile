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

DEMO ?= imu
# IK startup input: cartesian (x y z) or polar (r theta phi); c/p switches at runtime.
IK_INPUT_MODE ?= cartesian
# IK and direct-servo speed limit in whole degrees/second (10..240).
ARM_SPEED_DEG_S ?= 60
HAND_DURATION_MS ?= 5000
HAND_CAL_FINGER ?= 2
HAND_CAL_STEP_US ?= 50
HAND_CAL_BOTH_DIRECTIONS ?= 1
# DEMO=fingers (hand follows the glove board over XBee): most finger travel per
# second (%, 10..2000), and how long fingers keep moving after the last packet (ms).
FINGERS_SPEED_PCT_S ?= 200
FINGERS_LINK_HOLD_MS ?= 250
ARM_UART ?= XMC_UART1_CH0
ARM_SERVO_ID ?= 2
ARM_DURATION_MS ?= 4000
ARM_POSITION_A ?= 0
ARM_POSITION_B ?= 1000
# DEMO=track ignores arm target changes smaller than this (mm).
TRACK_DEADBAND_MM ?= 2
# DEMO=track: servo 3 tilt from level for palm down (- = down). 0 for the hand
# mounted with its palm parallel to servo 2's axis (palm down when level);
# -90 for a hand whose palm faces along that axis.
ARM_HAND_PALM_DOWN_PITCH_DEG ?= 0
# DEMO=track moves in steps this long (20..200 ms) and checks for a new target
# before each one. Times ARM_SPEED_DEG_S, it must be at least 400.
TRACK_STEP_MS ?= 50
# Extra time (ms, 0 to TRACK_STEP_MS) each servo gets to finish a step, so steps
# blend together. More is smoother but adds a little lag.
TRACK_STEP_OVERLAP_MS ?= 40
# DEMO=track holds after this long (ms) without a valid packet.
TRACK_LINK_HOLD_MS ?= 250
# DEMO=track: where the hand's roll (servo 2) and pitch (servo 3) come from
# (context/imu.md). glove: the glove's IMU, in the finger packets the glove board
# broadcasts; camera: the camera board's wrist band markers; imu: an LSM303 wired
# to this board (SDA P0.5, SCL P0.11). DEMO=imu tests glove or imu with the arm
# at home, no cameras.
ORIENT ?= glove
# With ORIENT=glove or imu: 1 uses the glove's roll as it is (library/hand_tilt.h);
# -1 turns the arm's hand the other way, if it turns opposite to yours with the
# IMU calibrated. Only the arm board needs flashing after changing it.
IMU_ROLL_SIGN ?= 1
ifneq ($(filter -1 1,$(IMU_ROLL_SIGN)),$(IMU_ROLL_SIGN))
$(error IMU_ROLL_SIGN must be -1 or 1)
endif
DEFINES+=IMU_ROLL_SIGN=$(IMU_ROLL_SIGN)
# Fingertip force sensors (P14.0-P14.2) light the user LEDs on contact, alongside
# the demo: 1 = on, 0 = off. Off for DEMO=rob, which uses LED1 itself.
ifeq ($(DEMO),rob)
FSR ?= 0
endif
FSR ?= 1
# At startup (and on user button 1) the board takes each FSR's resting reading,
# with nothing touching. A finger then counts as in contact once its reading has
# stayed more than FSR_CONTACT_MARGIN above its resting reading (ADC counts of
# 4095) for FSR_HOLD_MS, and released once it has stayed at most
# FSR_RELEASE_MARGIN above it for FSR_HOLD_MS. Resting readings are averaged
# over FSR_TARE_MS. See context/fsr.md.
FSR_CONTACT_MARGIN ?= 50
FSR_RELEASE_MARGIN ?= 10
FSR_HOLD_MS ?= 30
FSR_TARE_MS ?= 500
ifneq ($(origin FSR_CONTACT_COUNTS)$(origin FSR_RELEASE_COUNTS),undefinedundefined)
$(error FSR_CONTACT_COUNTS and FSR_RELEASE_COUNTS are now FSR_CONTACT_MARGIN and FSR_RELEASE_MARGIN: counts above each FSR's resting reading)
endif
ifeq ($(FSR),1)
DEFINES+=APP_FSR FSR_CONTACT_MARGIN=$(FSR_CONTACT_MARGIN) FSR_RELEASE_MARGIN=$(FSR_RELEASE_MARGIN)
DEFINES+=FSR_HOLD_MS=$(FSR_HOLD_MS) FSR_TARE_MS=$(FSR_TARE_MS)
else ifneq ($(FSR),0)
$(error FSR must be 0 or 1)
endif

ifeq ($(DEMO),arm)
DEFINES+=APP_ARM_TEST ARM_UART_HW=$(ARM_UART) ARM_SERVO_ID=$(ARM_SERVO_ID) ARM_DURATION_MS=$(ARM_DURATION_MS)
ifneq ($(strip $(ARM_POSITION_A)),)
DEFINES+=ARM_POSITION_A=$(ARM_POSITION_A)
endif
ifneq ($(strip $(ARM_POSITION_B)),)
DEFINES+=ARM_POSITION_B=$(ARM_POSITION_B)
endif
else ifeq ($(DEMO),hand)
DEFINES+=HAND_DURATION_MS=$(HAND_DURATION_MS)
else ifeq ($(DEMO),hand-cal)
DEFINES+=APP_HAND_CALIBRATION HAND_CAL_FINGER=$(HAND_CAL_FINGER)
else ifeq ($(DEMO),calibration-hand)
DEFINES+=APP_CALIBRATION_HAND HAND_CAL_FINGER=$(HAND_CAL_FINGER)
DEFINES+=HAND_CAL_STEP_US=$(HAND_CAL_STEP_US) HAND_CAL_BOTH_DIRECTIONS=$(HAND_CAL_BOTH_DIRECTIONS)
else ifeq ($(DEMO),fingers)
DEFINES+=APP_FINGERS FINGERS_SPEED_PCT_S=$(FINGERS_SPEED_PCT_S) FINGERS_LINK_HOLD_MS=$(FINGERS_LINK_HOLD_MS)
else ifeq ($(DEMO),rob)
# XBEE_UART_HW comes from design.modus (USIC2 CH0, P5.0/P5.1)
DEFINES+=APP_ROB_TEST
else ifeq ($(DEMO),sweep)
# Smooth test path with the tracking steps; no cameras or XBee
DEFINES+=APP_TRACK APP_SWEEP ARM_UART_HW=$(ARM_UART) ARM_SPEED_DEG_S=$(ARM_SPEED_DEG_S)
DEFINES+=TRACK_STEP_MS=$(TRACK_STEP_MS) TRACK_STEP_OVERLAP_MS=$(TRACK_STEP_OVERLAP_MS)
else ifeq ($(DEMO),track)
DEFINES+=APP_TRACK ARM_UART_HW=$(ARM_UART) ARM_SPEED_DEG_S=$(ARM_SPEED_DEG_S) TRACK_DEADBAND_MM=$(TRACK_DEADBAND_MM)
DEFINES+=TRACK_STEP_MS=$(TRACK_STEP_MS) TRACK_STEP_OVERLAP_MS=$(TRACK_STEP_OVERLAP_MS) TRACK_LINK_HOLD_MS=$(TRACK_LINK_HOLD_MS)
DEFINES+=ARM_HAND_PALM_DOWN_PITCH_DEG=$(ARM_HAND_PALM_DOWN_PITCH_DEG)
ifeq ($(ORIENT),glove)
DEFINES+=APP_ORIENT_GLOVE
else ifeq ($(ORIENT),imu)
DEFINES+=APP_IMU
else ifneq ($(ORIENT),camera)
$(error ORIENT must be glove, camera or imu)
endif
else ifeq ($(DEMO),imu)
# The arm at home turns and tilts its hand with the glove IMU; no cameras.
# ORIENT=glove (the default): roll and pitch from the glove board's packets over
# XBee. ORIENT=imu: from an LSM303 wired to this board, no XBee.
DEFINES+=APP_TRACK APP_IMU_TEST ARM_UART_HW=$(ARM_UART) ARM_SPEED_DEG_S=$(ARM_SPEED_DEG_S)
DEFINES+=TRACK_STEP_MS=$(TRACK_STEP_MS) TRACK_STEP_OVERLAP_MS=$(TRACK_STEP_OVERLAP_MS)
DEFINES+=ARM_HAND_PALM_DOWN_PITCH_DEG=$(ARM_HAND_PALM_DOWN_PITCH_DEG)
ifeq ($(ORIENT),glove)
DEFINES+=APP_ORIENT_GLOVE
else ifeq ($(ORIENT),imu)
DEFINES+=APP_IMU
else
$(error DEMO=imu needs ORIENT=glove (the glove's packets) or ORIENT=imu (an LSM303 on this board))
endif
else ifeq ($(DEMO),ik)
DEFINES+=APP_IK_TEST ARM_UART_HW=$(ARM_UART) ARM_SPEED_DEG_S=$(ARM_SPEED_DEG_S)
ifeq ($(IK_INPUT_MODE),polar)
DEFINES+=ARM_IK_INPUT_POLAR=1
else ifeq ($(IK_INPUT_MODE),cartesian)
DEFINES+=ARM_IK_INPUT_POLAR=0
else
$(error IK_INPUT_MODE must be cartesian or polar)
endif
else
$(error DEMO must be hand, hand-cal, calibration-hand, fingers, arm, rob, ik, track, sweep, or imu)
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
LDFLAGS=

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
CY_GETLIBS_SHARED_PATH=../

# Directory name of the shared repo location.
#
CY_GETLIBS_SHARED_NAME=mtb_shared

# Absolute path to the compiler directory containing "bin".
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
