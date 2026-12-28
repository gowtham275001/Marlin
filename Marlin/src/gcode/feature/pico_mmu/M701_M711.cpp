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

/**
 * gcode/feature/pico_mmu/M701_M711.cpp - PICO MMU load, unload, and calibration
 */

#include "../../../inc/MarlinConfig.h"

#if HAS_PICO_MMU

#include "../../gcode.h"
#include "../../../feature/mmu/pico_mmu.h"

/**
 * M701: Load filament to the nozzle
 *
 *  T<lane> - Lane to load. Required.
 */
void GcodeSuite::M701() {
  if (!parser.seenval('T')) { SERIAL_ECHO_MSG("?T<lane> required."); return; }
  const int8_t index = get_target_extruder_from_command();
  if (index >= 0) pico_mmu.load_to_nozzle(index);
}

/**
 * M702: Shape the tip and unload filament
 *
 *  T<lane> - The lane that is loaded, if it isn't known (i.e., after a reset)
 *  S       - Skip tip shaping. The tip must already be shaped and out of the melt zone.
 */
void GcodeSuite::M702() {
  if (parser.seenval('T')) {
    const int8_t index = get_target_extruder_from_command();
    if (index < 0) return;
    if (pico_mmu.lane < 0 && pico_mmu.filament_present()) pico_mmu.lane = index;
  }
  if (pico_mmu.lane < 0 && pico_mmu.filament_present())
    SERIAL_ECHO_MSG("?Loaded lane unknown. Use M702 T<lane>.");
  pico_mmu.unload_from_nozzle(!parser.seen_test('S'));
}

/**
 * M711: PICO MMU settings and calibration. Report with no parameters. Save with M500.
 *
 *  Settings:
 *   P<lane> A<angle> - Servo angle for a lane
 *   I<angle>         - Servo angle that releases all lanes, or -1 (default) if there isn't one.
 *                      Without one a loaded lane is released by moving two lanes away (with 4 lanes).
 *   D<steps/mm>      - Feeder steps per mm
 *   B<mm>            - Distance from the parked tip in the MMU to the sensor
 *   C<mm>            - Distance from the sensor to a firm grip by the extruder gears
 *   H<mm>            - Distance from the sensor to the nozzle
 *   K<mm>            - Distance from the nozzle to the slicer's parked tip
 *
 *  Actions:
 *   L<lane>          - Set which lane is loaded and release it, or -1 for none
 *   S<angle>         - Move the servo to an angle
 *   P<lane>          - Engage a lane
 *   F<mm>            - Run the feeder, after any servo move. Negative to retract.
 */
void GcodeSuite::M711() {
  if (!parser.seen_any()) return M711_report();

  pico_mmu_settings_t s = pico_mmu.settings;

  const bool seenP = parser.seenval('P');
  const int index = seenP ? parser.value_int() : 0;
  if (!WITHIN(index, 0, EXTRUDERS - 1)) { SERIAL_ECHO_MSG("?P<lane> out of range."); return; }

  const bool seenA = parser.seenval('A');
  if (seenA) {
    if (!seenP) { SERIAL_ECHO_MSG("?A<angle> requires P<lane>."); return; }
    s.lane_angle[index] = constrain(parser.value_int(), 0, PICO_MMU_SERVO_MAX_ANGLE);
  }
  if (parser.seenval('I')) {
    const int a = parser.value_int();
    s.neutral_angle = a < 0 ? PICO_MMU_NO_ANGLE : _MIN(a, PICO_MMU_SERVO_MAX_ANGLE);
  }
  if (parser.seenval('D')) s.feeder_steps_per_mm = parser.value_float();
  if (parser.seenval('B')) s.bowden_mm = parser.value_linear_units();
  if (parser.seenval('C')) s.grip_mm = parser.value_linear_units();
  if (parser.seenval('H')) s.nozzle_mm = parser.value_linear_units();
  if (parser.seenval('K')) s.park_mm = parser.value_linear_units();

  if (!WITHIN(s.feeder_steps_per_mm, 1, 5000) || s.bowden_mm <= 0 || s.grip_mm < 0 || s.park_mm < 0) {
    SERIAL_ECHO_MSG("?Value out of range.");
    return;
  }
  if (s.grip_mm + s.park_mm > s.nozzle_mm) {
    SERIAL_ECHO_MSG("?C + K must not exceed H.");
    return;
  }
  pico_mmu.settings = s;

  if (parser.seenval('L')) {
    const int l = parser.value_int();
    if (WITHIN(l, -1, EXTRUDERS - 1)) {
      pico_mmu.lane = l;
      if (l >= 0) pico_mmu.release(l);
    }
  }

  if (parser.seenval('S'))
    pico_mmu.servo_angle(constrain(parser.value_int(), 0, PICO_MMU_SERVO_MAX_ANGLE));
  else if (seenP && !seenA)
    pico_mmu.select(index);

  if (parser.seenval('F')) pico_mmu.feed(parser.value_linear_units());
}

void GcodeSuite::M711_report(const bool forReplay/*=true*/) {
  TERN_(MARLIN_SMALL_BUILD, return);

  const pico_mmu_settings_t &s = pico_mmu.settings;
  report_heading(forReplay, F("PICO MMU"));
  for (uint8_t i = 0; i < EXTRUDERS; ++i) {
    report_echo_start(forReplay);
    SERIAL_ECHOLNPGM("  M711 P", i, " A", s.lane_angle[i]);
  }
  report_echo_start(forReplay);
  SERIAL_ECHOLNPGM("  M711 I", s.neutral_angle == PICO_MMU_NO_ANGLE ? -1 : int(s.neutral_angle), " D", s.feeder_steps_per_mm, " B", LINEAR_UNIT(s.bowden_mm),
    " C", LINEAR_UNIT(s.grip_mm), " H", LINEAR_UNIT(s.nozzle_mm), " K", LINEAR_UNIT(s.park_mm));
  if (!forReplay) return;
  SERIAL_ECHO_MSG("; Loaded lane: ", pico_mmu.lane, " Sensor: ", pico_mmu.filament_present() ? F("filament") : F("empty"));
}

#endif // HAS_PICO_MMU
