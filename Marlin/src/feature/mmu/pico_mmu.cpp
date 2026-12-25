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
 * feature/mmu/pico_mmu.cpp - Pico MMU filament changer
 *
 * Filament path: Selector + feeder > Sensor 1 > Cutter > Bowden > Sensor 2 > Extruder gears > Nozzle
 *
 * The selector servo engages one filament with the feeder stepper (E1), or none (neutral) so the
 * extruder can pull the filament freely while printing. While the extruder gears grab or release
 * the filament, the extruder and the feeder move together. The stepper with more steps/mm leads
 * and the stepper ISR steps the other one at the ratio of their steps/mm (see indirection.h).
 */

#include "../../inc/MarlinConfig.h"

#if HAS_PICO_MMU

#include "pico_mmu.h"
#include "../../MarlinCore.h"
#include "../../gcode/gcode.h"
#include "../../module/motion.h"
#include "../../module/planner.h"
#include "../../module/servo.h"
#include "../../module/stepper.h"
#include "../../module/temperature.h"
#include "../../lcd/marlinui.h"
#include "../../libs/buzzer.h"
#include "../runout.h"

#define DEBUG_OUT ENABLED(DEBUG_LEVELING_FEATURE)
#include "../../core/debug_out.h"

PicoMMU pico_mmu;

int8_t PicoMMU::extruder = PICO_MMU_NO_TOOL;

static constexpr uint8_t EXTRUDER = 0, FEEDER = 1; // E steppers

// Synced moves (used by E_STEP_WRITE)
volatile uint32_t pico_mmu_sync_rate; // = 0
uint32_t pico_mmu_sync_accum;
bool pico_mmu_sync_pulse;

static constexpr uint16_t selector_angles[] = PICO_MMU_SELECTOR_ANGLES;
static_assert(COUNT(selector_angles) == EXTRUDERS, "PICO_MMU_SELECTOR_ANGLES must have one angle for each of the EXTRUDERS.");

#ifdef PICO_MMU_CUTTER_SERVO
  static constexpr uint16_t cutter_angles[] = PICO_MMU_CUTTER_ANGLES;
  static_assert(COUNT(cutter_angles) == 2, "PICO_MMU_CUTTER_ANGLES must have two angles: { Closed, Open }.");
  static constexpr float cutter_position = PICO_MMU_CUT_POSITION_MM;
#else
  static constexpr float cutter_position = 0;
#endif

// The longest E move to queue at once
static constexpr float max_chunk = TERN(PREVENT_LENGTHY_EXTRUDE, _MIN(100.0f, float(EXTRUDE_MAXLENGTH) - 1.0f), 100.0f);
static_assert(max_chunk > 0, "EXTRUDE_MAXLENGTH is too short for PICO_MMU.");

struct PicoMMUSensor {
  bool raw, stable;
  millis_t changed_ms;

  void init(const bool state) {
    raw = stable = state;
    changed_ms = millis();
  }

  bool read(const bool state) {
    const millis_t ms = millis();
    if (state != raw) {
      raw = state;
      changed_ms = ms;
    }
    if (stable != raw && ELAPSED(ms, changed_ms + PICO_MMU_SENSOR_DEBOUNCE_MS))
      stable = raw;
    return stable;
  }
};

static PicoMMUSensor sensor_1, sensor_2;

bool PicoMMU::sensor_1() { return ::sensor_1.read(READ(PICO_MMU_SENSOR_1_PIN) != PICO_MMU_SENSOR_1_STATE); }
bool PicoMMU::sensor_2() { return ::sensor_2.read(READ(FIL_RUNOUT1_PIN) != FIL_RUNOUT1_STATE); }

static void move_servo(const uint8_t index, const uint16_t angle) {
  servo[index].move(angle);
  gcode.dwell(PICO_MMU_SERVO_DELAY_MS);
}

// Engage a filament with the feeder, or none with PICO_MMU_NO_TOOL
static void select(const int8_t gate) {
  DEBUG_ECHOLNPGM("PicoMMU select ", gate);
  move_servo(PICO_MMU_SELECTOR_SERVO, gate < 0 ? uint16_t(PICO_MMU_SELECTOR_NEUTRAL) : selector_angles[gate]);
}

#ifdef PICO_MMU_CUTTER_SERVO
  // Open the cutter, ready to cut, or close it, cutting the filament and aligning the PTFE holes
  static void cutter(const bool open) {
    DEBUG_ECHOLNPGM("PicoMMU cutter ", open ? F("open") : F("close"));
    move_servo(PICO_MMU_CUTTER_SERVO, cutter_angles[open]);
  }
#endif

/**
 * Move an E stepper by 'mm' (+ toward the nozzle) at 'fr_mm_m' (mm/min).
 * With a 'sensor', stop as soon as it reads 'present'.
 * Return false if the sensor never reached that state.
 */
static bool e_move(const uint8_t e, const float mm, const float fr_mm_m, bool (*sensor)()=nullptr, const bool present=true) {
  DEBUG_ECHOLNPGM("PicoMMU E", e, " ", mm, " F", fr_mm_m);
  const feedRate_t fr_mm_s = MMM_TO_MMS(fr_mm_m);
  float remaining = mm;
  for (;;) {
    if (sensor && sensor() == present) {
      planner.quick_stop();
      planner.synchronize();                // Also waits for the stepper ISR to drop the stopped block
      motion.sync_plan_position_e();
      return true;
    }
    if (remaining && planner.moves_free()) {
      const float chunk = constrain(remaining, -max_chunk, max_chunk);
      planner.buffer_e_move(chunk / planner.e_factor[e], fr_mm_s, e);
      remaining -= chunk;
    }
    else if (!remaining && !planner.busy())
      return !sensor;
    else
      marlin.idle();
  }
}

// Move the feeder alone
static bool feed(const float mm, const float fr_mm_m, bool (*sensor)()=nullptr, const bool present=true) {
  return e_move(FEEDER, mm, fr_mm_m, sensor, present);
}

static void wait_for_hotend() {
  while (!thermalManager.wait_for_hotend(0, false)) safe_delay(100);
}

// Move the extruder alone once the hotend is up to temperature
static void extrude(const float mm) {
  wait_for_hotend();
  e_move(EXTRUDER, mm, PICO_MMU_EXTRUDER_FEEDRATE);
}

/**
 * Move the extruder and the feeder together, so neither one fights the other while both grip the filament.
 * The stepper with more steps/mm leads, and the other steps along at the ratio of their steps/mm.
 */
static bool sync_move(const float mm, bool (*sensor)()=nullptr, const bool present=true) {
  const float spm_e = planner.settings.axis_steps_per_mm[E_AXIS_N(EXTRUDER)],
              spm_f = planner.settings.axis_steps_per_mm[E_AXIS_N(FEEDER)];
  const uint8_t lead = spm_e >= spm_f ? EXTRUDER : FEEDER, follow = lead == EXTRUDER ? FEEDER : EXTRUDER;
  const float ratio = lead == EXTRUDER ? spm_f / spm_e : spm_e / spm_f;

  wait_for_hotend();

  // The stepper ISR only sets the direction of the leader
  if (mm > 0) _FWD_E_DIR(follow); else _REV_E_DIR(follow);
  stepper.ENABLE_EXTRUDER(follow);

  pico_mmu_sync_accum = 0;
  pico_mmu_sync_pulse = false;
  pico_mmu_sync_rate = uint32_t(ratio * 65536.0f + 0.5f);
  const bool success = e_move(lead, mm, PICO_MMU_EXTRUDER_FEEDRATE, sensor, present);
  pico_mmu_sync_rate = 0;

  return success;
}

// Release the filament and wait for the user to fix a problem
static void attention(FSTR_P const fmsg) {
  select(PICO_MMU_NO_TOOL);
  stepper.DISABLE_EXTRUDER(FEEDER);
  SERIAL_ERROR_START();
  SERIAL_ECHOLN(F("PicoMMU: "), fmsg);
  #if HAS_RESUME_CONTINUE
    LCD_ALERTMESSAGE(MSG_MMU2_NOT_RESPONDING);
    BUZZ(200, 404);
    marlin.wait_for_user_response();
    ui.reset_status();
  #else
    marlin.kill(fmsg);
  #endif
}

// Move slowly (or synced) until a sensor changes to 'present'. If it doesn't, ask the user for help and try again.
static void move_to_sensor(const uint8_t gate, const bool sync, const float mm, bool (*sensor)(), const bool present, FSTR_P const initial_fmsg, FSTR_P const fmsg) {
  while (sensor() == present) {
    attention(initial_fmsg);
    select(gate);
  }
  while (!(sync ? sync_move(mm, sensor, present) : feed(mm, PICO_MMU_FEEDER_SLOW_FEEDRATE, sensor, present))) {
    attention(fmsg);
    select(gate);
  }
}

/**
 * Unload a filament from the nozzle to its parking spot behind the cutter:
 *  - With the selector in neutral, pull the filament back to the extruder gears.
 *  - Engage the filament and pull it out of the gears (synced) until Sensor 2 is clear.
 *  - Pull it quickly through the Bowden tube, then slowly until Sensor 1 is clear.
 *  - With a cutter, open the cutter after Sensor 1 is clear, move the filament forward to
 *    the cutting region, then close the cutter to cut and align the PTFE holes again.
 *  - Pull the filament into its parking spot and return to neutral.
 */
static void unload(const uint8_t gate) {
  ui.status_printf(0, GET_TEXT_F(MSG_MMU2_UNLOADING_FILAMENT), int(gate + 1));

  select(PICO_MMU_NO_TOOL);
  extrude(-((PICO_MMU_GEARS_TO_NOZZLE_MM) - (PICO_MMU_SYNC_MM)));

  select(gate);
  move_to_sensor(gate, true, -((PICO_MMU_SYNC_MM) + (PICO_MMU_SENSOR_TO_GEARS_MM) + (PICO_MMU_SEARCH_MM)),
                 PicoMMU::sensor_2, false, F("Sensor 2 is already clear"), F("Filament stuck at Sensor 2"));
  feed(-((PICO_MMU_SENSOR_1_TO_SENSOR_2_MM) - (PICO_MMU_SLOW_ZONE_MM)), PICO_MMU_FEEDER_FAST_FEEDRATE);
  move_to_sensor(gate, false, -((PICO_MMU_SLOW_ZONE_MM) + (PICO_MMU_SEARCH_MM)),
                 PicoMMU::sensor_1, false, F("Sensor 1 is already clear"), F("Filament stuck at Sensor 1"));

  #ifdef PICO_MMU_CUTTER_SERVO
    cutter(true);
    feed(PICO_MMU_CUT_POSITION_MM, PICO_MMU_FEEDER_SLOW_FEEDRATE);
    cutter(false);
  #endif
  feed(-(PICO_MMU_PARK_MM), PICO_MMU_FEEDER_SLOW_FEEDRATE);

  select(PICO_MMU_NO_TOOL);
  PicoMMU::extruder = PICO_MMU_NO_TOOL;
}

/**
 * Load a filament from its parking spot to the nozzle:
 *  - Engage the filament and push it slowly to Sensor 1.
 *  - Push it quickly through the Bowden tube, then slowly to Sensor 2.
 *  - Push it into the extruder gears with the extruder turning (synced).
 *  - Return to neutral and let the extruder pull the filament to the nozzle.
 */
static void load(const uint8_t gate) {
  ui.status_printf(0, GET_TEXT_F(MSG_MMU2_LOADING_FILAMENT), int(gate + 1));

  select(gate);
  move_to_sensor(gate, false, (PICO_MMU_PARK_MM) + cutter_position + (PICO_MMU_SEARCH_MM),
                 PicoMMU::sensor_1, true, F("Sensor 1 is already triggered"), F("No filament at Sensor 1"));
  feed((PICO_MMU_SENSOR_1_TO_SENSOR_2_MM) - (PICO_MMU_SLOW_ZONE_MM), PICO_MMU_FEEDER_FAST_FEEDRATE);
  move_to_sensor(gate, false, (PICO_MMU_SLOW_ZONE_MM) + (PICO_MMU_SEARCH_MM),
                 PicoMMU::sensor_2, true, F("Sensor 2 is already triggered"), F("Filament didn't reach Sensor 2"));
  sync_move((PICO_MMU_SENSOR_TO_GEARS_MM) + (PICO_MMU_SYNC_MM));

  select(PICO_MMU_NO_TOOL);
  extrude((PICO_MMU_GEARS_TO_NOZZLE_MM) - (PICO_MMU_SYNC_MM));

  PicoMMU::extruder = gate;
}

void PicoMMU::init() {
  #if ENABLED(PICO_MMU_SENSOR_1_PULLUP)
    SET_INPUT_PULLUP(PICO_MMU_SENSOR_1_PIN);
  #elif ENABLED(PICO_MMU_SENSOR_1_PULLDOWN)
    SET_INPUT_PULLDOWN(PICO_MMU_SENSOR_1_PIN);
  #else
    SET_INPUT(PICO_MMU_SENSOR_1_PIN);
  #endif
  ::sensor_1.init(READ(PICO_MMU_SENSOR_1_PIN) != PICO_MMU_SENSOR_1_STATE);
  ::sensor_2.init(READ(FIL_RUNOUT1_PIN) != FIL_RUNOUT1_STATE);
  servo[PICO_MMU_SELECTOR_SERVO].move(PICO_MMU_SELECTOR_NEUTRAL);
  #ifdef PICO_MMU_CUTTER_SERVO
    servo[PICO_MMU_CUTTER_SERVO].move(cutter_angles[0]);
  #endif
}

/**
 * Change filaments:
 *  - Stop for the user to remove any filament the MMU doesn't know about.
 *  - Unload the current filament, if any.
 *  - Load the new filament.
 *  - The extruder position is the same as before the tool-change.
 */
void PicoMMU::tool_change(const uint8_t new_tool) {

  if (int8_t(new_tool) == extruder) return;

  // The filament is pulled from and pushed into the hot end, so there must be a target temperature.
  if (thermalManager.targetTooColdToExtrude(0)) {
    ui.set_status(GET_TEXT_F(MSG_HOTEND_TOO_COLD));
    SERIAL_ECHO_START();
    SERIAL_ECHOLN(GET_EN_TEXT_F(MSG_HOTEND_TOO_COLD));
    return;
  }

  planner.synchronize();

  const float resume_e = motion.position.e;

  DEBUG_ECHOLNPGM("PicoMMU T", extruder, " > T", new_tool);

  // The filament will be moving in and out. Don't treat that as a runout.
  const bool was_runout_enabled = runout.enabled;
  runout.enabled = false;

  // The feeder may move while the hotend is heating
  #if ENABLED(PREVENT_COLD_EXTRUSION)
    const bool was_cold_extrude_allowed = thermalManager.allow_cold_extrude;
    thermalManager.allow_cold_extrude = true;
  #endif

  #ifdef PICO_MMU_START_GCODE
    gcode.process_subcommands_now(F(PICO_MMU_START_GCODE));
    planner.synchronize();
  #endif

  while (extruder == PICO_MMU_NO_TOOL && (sensor_2() || sensor_1()))
    attention(F("Unknown filament loaded. Remove it to continue."));

  if (extruder != PICO_MMU_NO_TOOL) unload(extruder);

  load(new_tool);

  #ifdef PICO_MMU_END_GCODE
    gcode.process_subcommands_now(F(PICO_MMU_END_GCODE));
    planner.synchronize();
  #endif

  stepper.DISABLE_EXTRUDER(FEEDER);

  #if ENABLED(PREVENT_COLD_EXTRUSION)
    thermalManager.allow_cold_extrude = was_cold_extrude_allowed;
  #endif

  // The extruder position is whatever it was before the tool-change
  motion.position.e = resume_e;
  motion.sync_plan_position_e();

  // The one physical extruder is always E0
  motion.extruder = 0;

  runout.enabled = was_runout_enabled;
  runout.reset();

  SERIAL_ECHO_MSG(STR_ACTIVE_EXTRUDER, new_tool);

  ui.reset_status();
}

#endif // HAS_PICO_MMU
