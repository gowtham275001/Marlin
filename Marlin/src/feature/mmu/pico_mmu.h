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
 * Sensor 1 upstream of the cutter and the toolhead (runout) Sensor 2 locate the filament.
 */

#include <stdint.h>

#define PICO_MMU_NO_TOOL -1

class PicoMMU {
  public:
    static int8_t extruder;   // The filament loaded into the extruder (PICO_MMU_NO_TOOL if none)

    static void init();
    static void tool_change(const uint8_t new_tool);

    static bool sensor_1();         // Filament is present at Sensor 1, upstream of the cutter
    static bool sensor_2();         // Filament is present at Sensor 2, at the toolhead
};

extern PicoMMU pico_mmu;
