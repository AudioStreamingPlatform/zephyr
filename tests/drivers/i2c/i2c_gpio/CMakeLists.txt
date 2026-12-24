# Copyright (c) 2026 Bang & Olufsen a/s
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(i2c_gpio)

target_sources(app PRIVATE src/main.c)

# Time stands still in native_sim while the driver polls the cycle counter
zephyr_ld_options(-Wl,--wrap=sys_clock_cycle_get_32)
