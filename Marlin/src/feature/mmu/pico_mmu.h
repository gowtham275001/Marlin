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
 * feature/mmu/pico_mmu.h - PICO MMU: One selector servo and one feeder stepper
 */

#include "../../inc/MarlinConfigPre.h"

#include <stdint.h>

#define PICO_MMU_NO_LANE -1
#define PICO_MMU_NO_ANGLE 255

// Which motors follow the planner's E axis
enum PicoDrive : uint8_t {
  PICO_DRIVE_EXTRUDER,      // Extruder only. Always the case outside of a filament change.
  PICO_DRIVE_FEEDER,        // MMU feeder only
  PICO_DRIVE_SYNC_EXTRUDER, // Both. One E step is an extruder step, with fewer feeder steps.
  PICO_DRIVE_SYNC_FEEDER    // Both. One E step is a feeder step, with fewer extruder steps.
};

typedef struct {
  uint8_t lane_angle[EXTRUDERS],  // (°) Servo angle to engage each lane
          neutral_angle;          // (°) Servo angle with no lane engaged, or PICO_MMU_NO_ANGLE if there isn't one
  float feeder_steps_per_mm,      // (steps/mm)
        bowden_mm,                // (mm) From the parked tip in the MMU to the filament sensor
        grip_mm,                  // (mm) From the sensor until the extruder gears have a firm grip
        nozzle_mm,                // (mm) From the sensor to the nozzle tip
        park_mm;                  // (mm) From the nozzle to the tip left by the slicer's unload
} pico_mmu_settings_t;

class PicoMMU {
public:
  static pico_mmu_settings_t settings;
  static int8_t lane;                 // The loaded lane, or PICO_MMU_NO_LANE

  // Used by the Stepper ISR
  static volatile PicoDrive drive;
  static uint16_t sync_ratio, sync_acc;

  static void init();
  static void reset_settings();

  static bool filament_present();
  static void select(const uint8_t index);        // Engage a lane
  static void release(const uint8_t index);       // Let a lane move freely
  static void servo_angle(const uint8_t angle);
  static void feed(const float mm);               // Move the feeder only

  static void tool_change(const uint8_t new_lane);
  static void load_to_nozzle(const uint8_t new_lane);
  static void unload_from_nozzle(const bool shape_tip=true);

private:
  static bool too_cold();
  static bool move(const PicoDrive which, const float mm, const float fr_mm_s, const int8_t until=-1);
  static bool try_unload();
  static bool try_load(const uint8_t new_lane, const bool to_nozzle);
  static void change(const int8_t new_lane, const bool to_nozzle);
  static void feeder_enable(const bool on);
  static void wait_for_user(FSTR_P const msg, const int8_t index);
};

extern PicoMMU pico_mmu;
