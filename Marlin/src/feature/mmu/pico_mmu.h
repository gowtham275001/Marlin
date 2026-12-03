/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2026 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (c) 2011 Camiel Gubbels / Erik van der Zalm
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 */
#pragma once

/**
 * feature/mmu/pico_mmu.h - Pico MMU filament changer
 *
 * A single feeder stepper (E1) moves the filament engaged by a selector servo.
 * An optional cutter servo trims the filament tip at the MMU after each unload.
 * An MMU filament sensor and the toolhead (runout) sensor locate the filament.
 */

#include <stdint.h>

#define PICO_MMU_NO_TOOL -1

class PicoMMU {
  public:
    static int8_t extruder;   // The filament loaded into the extruder (PICO_MMU_NO_TOOL if none)

    static void init();
    static void tool_change(const uint8_t new_tool);

    static bool toolhead_sensor();  // Filament is present at the toolhead sensor
    static bool mmu_sensor();       // Filament is present at the MMU sensor
};

extern PicoMMU pico_mmu;
