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
APPNAME=exo-camera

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
SOURCES=../library/track_packet.c

# Like SOURCES, but for include directories. Value should be paths to
# directories (without a leading -I).
INCLUDES=../library

# Add additional defines to the build process (without a leading -D).
DEFINES=

# 0 = wrist band tracking, sends arm position targets over XBee
# 1 = Pixy diagnostic, prints every detected object on the debug UART
PIXY_TEST ?= 0
DEFINES+=PIXY_TEST=$(PIXY_TEST)

# Wrist band tracking settings; see include/hand_track.h.
# Colors on the band: one or more of s1 s2 s3 s4 s5 s6 s7 (the Pixy signature
# numbers), separated by spaces or commas. Each must be the same color on both
# cameras. Each camera estimates the band center from any of them it sees, and
# the hand's roll (servo 2) from where they are around the wrist. For a single
# ball, list only its color.
# Ours: red, orange, green, cyan, blue.
TRACK_COLORS ?= s1 s2 s4 s5 s6
# The same colors in their order around the band, either way round and starting
# anywhere, if the balls are about evenly spaced. Roll then learns one angle for
# the whole band: a ball learned a little off is corrected, and a ball never seen
# during calibration (the one under the wrist) still counts. Calibrations
# saved before get it when they load. Leave it empty to learn each ball's angle
# on its own (any spacing). Ours, clockwise: orange, cyan, red, blue, green;
# orange and cyan on top with the palm down.
TRACK_BAND_ORDER ?= s2 s5 s1 s6 s4
# Knuckle balls for the hand's pitch (servo 3), on the middle finger's knuckle:
# top = back of the hand, bottom = palm side. One signature each, not a band
# color, or none. With neither, roll and pitch are off (c calibrates positions
# only, and there is no o). Ours: violet (purple) on top, yellow below.
TRACK_KNUCKLE_TOP ?= s7
TRACK_KNUCKLE_BOTTOM ?= s3
# Most distance between any two balls on the band (mm).
TRACK_BAND_MM ?= 100
# Ignore objects narrower or shorter than this many pixels.
TRACK_MIN_SIZE_PX ?= 4
# Ignore objects within this many pixels of the image edge, where part of a ball
# may be cut off and its center reads too far inward. 0 = off.
TRACK_EDGE_PX ?= 2
# Calibration (press c in the terminal): times the arm visits its 9 positions,
# 1 to 3. 2 averages out placement errors and finds a badly placed point.
TRACK_CAL_ROUNDS ?= 2
# Each camera's distance to the hand area (mm), to the point where the two camera
# center lines cross. Sets how big the band looks in the image; without
# calibration, also used to calculate the position.
TRACK_DIST_A_MM ?= 600
TRACK_DIST_B_MM ?= 600
# The rest are used only when not calibrated.
# 1 = camera B is on the user's right, 0 = on the user's left.
TRACK_CAM_B_ON_RIGHT ?= 1
# Arm mm per hand mm: all axes, or each one. Negative reverses that axis.
TRACK_SCALE ?= 0.5
TRACK_SCALE_X ?= $(TRACK_SCALE)
TRACK_SCALE_Y ?= $(TRACK_SCALE)
TRACK_SCALE_Z ?= $(TRACK_SCALE)
# The height is the average of both cameras. 0 = keep following and only warn if
# their difference changes a lot. Above 0 = hold when it has changed by more than
# this many mm since the origin.
TRACK_MAX_Z_GAP_MM ?= 0
# Good readings (both cameras see the band) averaged for the origin after
# pressing Enter, 1 to 50.
TRACK_ORIGIN_SAMPLES ?= 10
# Smoothing, above 0 up to 1: lower is smoother but slower, 1 is off.
TRACK_EMA_ALPHA ?= 0.4
# Calibrated: when one camera loses the band, keep following on the other for up
# to this many ms (the moves toward or away from it are not seen meanwhile; roll
# and pitch hold). 0 = hold whenever either camera loses the band.
TRACK_ONE_CAM_MS ?= 300
# Calibration built in, and followed at startup: a file in calibration/arm/
# (saved there by scripts/camera-terminal.py). The default is the most recent:
# files are named by the time they were saved (2026-12-08_15-42-10.h), so that is
# the last of those by name. Without any, the first .h file there by name. Set it
# to another file's name to start with that one, or to none to start uncalibrated.
TRACK_CALIBRATION_DIR=../calibration/arm
TRACK_CALIBRATION_FILE ?= $(notdir $(firstword $(lastword $(sort $(wildcard $(TRACK_CALIBRATION_DIR)/[0-9]*.h))) \
                          $(sort $(wildcard $(TRACK_CALIBRATION_DIR)/*.h))))

TRACK_COMMA:=,
TRACK_COLOR_LIST:=$(sort $(subst S,s,$(subst $(TRACK_COMMA), ,$(TRACK_COLORS))))
ifeq ($(TRACK_COLOR_LIST),)
$(error TRACK_COLORS is empty; use one or more of s1 s2 s3 s4 s5 s6 s7)
endif
ifneq ($(filter-out s1 s2 s3 s4 s5 s6 s7,$(TRACK_COLOR_LIST)),)
$(error TRACK_COLORS has invalid entries: $(filter-out s1 s2 s3 s4 s5 s6 s7,$(TRACK_COLOR_LIST)); use s1 to s7)
endif
# s4 becomes TRACK_S4=1
DEFINES+=$(patsubst s%,TRACK_S%=1,$(TRACK_COLOR_LIST))
# s2 s5 s1 s6 s4 becomes TRACK_BAND_ORDER=25164
TRACK_BAND_LIST:=$(subst S,s,$(subst $(TRACK_COMMA), ,$(TRACK_BAND_ORDER)))
ifneq ($(TRACK_BAND_LIST),)
ifneq ($(sort $(TRACK_BAND_LIST)),$(TRACK_COLOR_LIST))
$(error TRACK_BAND_ORDER ($(TRACK_BAND_LIST)) must list the TRACK_COLORS ($(TRACK_COLOR_LIST)), each once)
endif
ifneq ($(words $(TRACK_BAND_LIST)),$(words $(TRACK_COLOR_LIST)))
$(error TRACK_BAND_ORDER ($(TRACK_BAND_LIST)) must list each of the TRACK_COLORS once)
endif
TRACK_EMPTY:=
DEFINES+=TRACK_BAND_ORDER=$(subst $(TRACK_EMPTY) ,,$(patsubst s%,%,$(TRACK_BAND_LIST)))
endif
TRACK_KNUCKLES:=$(subst S,s,$(TRACK_KNUCKLE_TOP) $(TRACK_KNUCKLE_BOTTOM))
ifneq ($(filter-out s1 s2 s3 s4 s5 s6 s7 none,$(TRACK_KNUCKLES)),)
$(error TRACK_KNUCKLE_TOP and TRACK_KNUCKLE_BOTTOM must each be one of s1 to s7, or none)
endif
ifneq ($(filter $(TRACK_COLOR_LIST),$(TRACK_KNUCKLES)),)
$(error Knuckle color $(filter $(TRACK_COLOR_LIST),$(TRACK_KNUCKLES)) is also in TRACK_COLORS)
endif
# s5 becomes 5, none becomes 0
DEFINES+=TRACK_KNUCKLE_TOP=$(patsubst s%,%,$(subst none,0,$(subst S,s,$(TRACK_KNUCKLE_TOP))))
DEFINES+=TRACK_KNUCKLE_BOTTOM=$(patsubst s%,%,$(subst none,0,$(subst S,s,$(TRACK_KNUCKLE_BOTTOM))))
DEFINES+=TRACK_MAX_Z_GAP_MM=$(TRACK_MAX_Z_GAP_MM)
DEFINES+=TRACK_BAND_MM=$(TRACK_BAND_MM) TRACK_MIN_SIZE_PX=$(TRACK_MIN_SIZE_PX) TRACK_EDGE_PX=$(TRACK_EDGE_PX)
DEFINES+=TRACK_ORIGIN_SAMPLES=$(TRACK_ORIGIN_SAMPLES) TRACK_CAL_ROUNDS=$(TRACK_CAL_ROUNDS)
DEFINES+=TRACK_DIST_A_MM=$(TRACK_DIST_A_MM) TRACK_DIST_B_MM=$(TRACK_DIST_B_MM)
DEFINES+=TRACK_CAM_B_ON_RIGHT=$(TRACK_CAM_B_ON_RIGHT) TRACK_EMA_ALPHA=$(TRACK_EMA_ALPHA)
DEFINES+=TRACK_ONE_CAM_MS=$(TRACK_ONE_CAM_MS)U
DEFINES+=TRACK_SCALE_X=$(TRACK_SCALE_X) TRACK_SCALE_Y=$(TRACK_SCALE_Y) TRACK_SCALE_Z=$(TRACK_SCALE_Z)
ifneq ($(filter-out none,$(TRACK_CALIBRATION_FILE)),)
ifeq ($(wildcard $(TRACK_CALIBRATION_DIR)/$(TRACK_CALIBRATION_FILE)),)
$(error TRACK_CALIBRATION_FILE: no $(TRACK_CALIBRATION_FILE) in calibration/arm)
endif
# track_calibration.h includes it as "arm/<name>", found through ../calibration.
DEFINES+=TRACK_CALIBRATION_FILE='"arm/$(TRACK_CALIBRATION_FILE)"'
INCLUDES+=../calibration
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
# Bigger stack than the 2 KB default: float printf and the calibration fit use
# about 2 KB between them.
LDFLAGS=-u_printf_float -Wl,--defsym=stack_size=8192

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
