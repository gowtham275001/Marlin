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
 * feature/mmu/pico_mmu.cpp - PICO MMU: One selector servo and one feeder stepper
 *
 * The servo turns a camshaft that presses one filament against the shared feeder shaft.
 * There may be no angle that releases all lanes, so once the extruder has a grip on the filament
 * the servo goes to a lane half the set away (0>2, 1>3, 2>0, 3>1). That lane's parked filament is held by the stopped feeder
 * while the extruder pulls the loaded filament freely.
 *
 * The feeder is driven by planner E moves. The Stepper ISR sends the steps to the extruder,
 * the feeder, or both. (See E_STEP_WRITE in module/stepper/indirection.h.)
 *
 * With T<n> the slicer has already shaped the tip and retracted it to 'park_mm' from the nozzle,
 * and the new filament is left in the same place for the slicer to load and purge.
 */

#include "../../inc/MarlinConfig.h"

#if HAS_PICO_MMU

#include "pico_mmu.h"
#include "../../MarlinCore.h"
#include "../../gcode/gcode.h"
#include "../../lcd/marlinui.h"
#include "../../libs/buzzer.h"
#include "../../libs/nozzle.h"
#include "../../module/motion.h"
#include "../../module/planner.h"
#include "../../module/servo.h"
#include "../../module/stepper.h"
#include "../../module/temperature.h"

#if ENABLED(HOST_PROMPT_SUPPORT)
  #include "../host_actions.h"
#endif

PicoMMU pico_mmu;

pico_mmu_settings_t PicoMMU::settings;
int8_t PicoMMU::lane = PICO_MMU_NO_LANE;
volatile PicoDrive PicoMMU::drive = PICO_DRIVE_EXTRUDER;
uint16_t PicoMMU::sync_ratio, PicoMMU::sync_acc;

static constexpr uint8_t default_angles[] = PICO_MMU_SERVO_ANGLES;
static_assert(COUNT(default_angles) == EXTRUDERS, "PICO_MMU_SERVO_ANGLES must have one angle per EXTRUDER.");
static_assert((PICO_MMU_GRIP_MM) + (PICO_MMU_PARK_MM) <= PICO_MMU_SENSOR_TO_NOZZLE_MM,
              "PICO_MMU_GRIP_MM + PICO_MMU_PARK_MM must not exceed PICO_MMU_SENSOR_TO_NOZZLE_MM.");

struct RamStep { float e, feedrate; }; // (mm), (mm/min), or 0, (ms) to pause
static constexpr RamStep ram_sequence[] PROGMEM = { PICO_MMU_RAMMING_SEQUENCE };

// Allow E moves with a cold nozzle for the lifetime of the object
struct AllowColdMoves {
  #if ENABLED(PREVENT_COLD_EXTRUSION)
    const bool old = thermalManager.allow_cold_extrude;
    AllowColdMoves()  { thermalManager.allow_cold_extrude = true; }
    ~AllowColdMoves() { thermalManager.allow_cold_extrude = old; }
  #else
    AllowColdMoves() {}
  #endif
};

void PicoMMU::reset_settings() {
  COPY(settings.lane_angle, default_angles);
  #ifdef PICO_MMU_NEUTRAL_ANGLE
    settings.neutral_angle     = PICO_MMU_NEUTRAL_ANGLE;
  #else
    settings.neutral_angle     = PICO_MMU_NO_ANGLE;
  #endif
  settings.feeder_steps_per_mm = PICO_MMU_FEEDER_STEPS_PER_MM;
  settings.bowden_mm           = PICO_MMU_BOWDEN_MM;
  settings.grip_mm             = PICO_MMU_GRIP_MM;
  settings.nozzle_mm           = PICO_MMU_SENSOR_TO_NOZZLE_MM;
  settings.park_mm             = PICO_MMU_PARK_MM;
}

void PicoMMU::init() {
  OUT_WRITE(PICO_MMU_ENABLE_PIN, !E_ENABLE_ON);
  OUT_WRITE(PICO_MMU_STEP_PIN, LOW);
  SET_OUTPUT(PICO_MMU_DIR_PIN);
  #if ENABLED(PICO_MMU_SENSOR_PULLUP)
    SET_INPUT_PULLUP(PICO_MMU_SENSOR_PIN);
  #else
    SET_INPUT(PICO_MMU_SENSOR_PIN);
  #endif
}

bool PicoMMU::filament_present() { return READ(PICO_MMU_SENSOR_PIN) == PICO_MMU_SENSOR_LOADED_STATE; }

void PicoMMU::feeder_enable(const bool on) {
  WRITE(PICO_MMU_ENABLE_PIN, on ? E_ENABLE_ON : !E_ENABLE_ON);
  if (on) safe_delay(5);
}

void PicoMMU::servo_angle(const uint8_t angle) {
  planner.synchronize();
  servo[PICO_MMU_SERVO_NR].move(angle);
}

void PicoMMU::select(const uint8_t index) { servo_angle(settings.lane_angle[index]); }

// Go to the neutral angle, or else engage a lane well away from this one. The feeder must not run until the next select().
void PicoMMU::release(const uint8_t index) {
  servo_angle(settings.neutral_angle != PICO_MMU_NO_ANGLE ? settings.neutral_angle
                                                          : settings.lane_angle[(index + (EXTRUDERS) / 2) % (EXTRUDERS)]);
  servo[PICO_MMU_SERVO_NR].detach();  // Don't let the servo jitter during a print
}

/**
 * Move filament with the given motor(s), in actual mm.
 * With 'until' as 0 or 1 stop as soon as the sensor is clear or triggered.
 * Return 'true' if the sensor ended up in the requested state (or none was requested).
 * The logical E position is not changed.
 */
bool PicoMMU::move(const PicoDrive which, const float mm, const float fr_mm_s, const int8_t until/*=-1*/) {
  planner.synchronize();

  // The planner counts in extruder mm, so scale moves where E steps are feeder steps
  const float ratio = settings.feeder_steps_per_mm / planner.settings.axis_steps_per_mm[E_AXIS_N(0)];
  PicoDrive new_drive = which;
  float scale = 1.0f;
  if (which == PICO_DRIVE_FEEDER)
    scale = ratio;
  else if (which != PICO_DRIVE_EXTRUDER) {
    // The motor with more steps/mm leads, so the other never needs more than one step at a time
    const bool feeder_leads = ratio > 1.0f;
    new_drive = feeder_leads ? PICO_DRIVE_SYNC_FEEDER : PICO_DRIVE_SYNC_EXTRUDER;
    if (feeder_leads) scale = ratio;
    sync_ratio = uint16_t(_MIN(65535.0f, 65536.0f * (feeder_leads ? 1.0f / ratio : ratio)));
    sync_acc = 0;
  }

  // Apply the feeder's own limits
  feedRate_t &max_fr = planner.settings.max_feedrate_mm_s[E_AXIS_N(0)];
  const feedRate_t old_max_fr = max_fr;
  const float old_accel = planner.settings.retract_acceleration;
  if (which == PICO_DRIVE_FEEDER) NOLESS(max_fr, fr_mm_s * scale);
  if (which != PICO_DRIVE_EXTRUDER) {
    NOMORE(planner.settings.retract_acceleration, float(PICO_MMU_FEEDER_ACCEL) * scale);
    feeder_enable(true);
  }

  drive = new_drive;

  // Queue short segments to stay below EXTRUDE_MAXLENGTH, watching the sensor all the while
  constexpr float segment_mm = 20.0f;
  float remaining = mm * scale;
  uint8_t matches = 0;
  for (;;) {
    while (remaining && !planner.is_full()) {
      const float de = constrain(remaining, -segment_mm, segment_mm);
      planner.buffer_e_move(de / planner.e_factor[0], fr_mm_s * scale, 0);
      remaining = ABS(remaining) > segment_mm ? remaining - de : 0.0f;
    }
    if (until >= 0) {
      matches = filament_present() == bool(until) ? matches + 1 : 0;
      if (matches >= 3) { planner.quick_stop(); break; }
    }
    if (!remaining && !planner.has_blocks_queued()) break;
    marlin.idle();
  }
  planner.synchronize();

  drive = PICO_DRIVE_EXTRUDER;
  max_fr = old_max_fr;
  planner.settings.retract_acceleration = old_accel;
  motion.sync_plan_position_e();  // As if E never moved

  return until < 0 || filament_present() == bool(until);
}

void PicoMMU::feed(const float mm) {
  AllowColdMoves cold;
  move(PICO_DRIVE_FEEDER, mm, PICO_MMU_SYNC_FEEDRATE);
  feeder_enable(false);
}

/**
 * Pull the loaded filament back into the MMU. The tip must already be out of the melt zone.
 */
bool PicoMMU::try_unload() {
  select(lane);

  // Both motors pull until the tip is above the sensor, so also above the gears.
  // If a gear slips press the filament again and keep pulling, but slower.
  bool ok = !filament_present();
  for (uint8_t i = 0; !ok && i <= PICO_MMU_UNLOAD_RETRIES; ++i) {
    if (i) {
      SERIAL_ECHO_MSG("PICO MMU: Unload retry ", i);
      release(lane);
      select(lane);
    }
    ok = move(PICO_DRIVE_SYNC_EXTRUDER, -(settings.nozzle_mm + PICO_MMU_EXTRA_MM), (PICO_MMU_SYNC_FEEDRATE) * (i ? 0.5f : 1.0f), false);
  }

  if (ok) {
    move(PICO_DRIVE_FEEDER, -settings.bowden_mm, PICO_MMU_FEEDRATE);
    ok = !filament_present();
  }
  feeder_enable(false);
  release(lane);
  return ok;
}

/**
 * Push a filament from the MMU to the nozzle, or to where the slicer expects it.
 */
bool PicoMMU::try_load(const uint8_t new_lane, const bool to_nozzle) {
  if (filament_present()) return false; // Something is in the way

  select(new_lane);

  // Go slowly through the hub, fast most of the way, then slowly to find the sensor
  const float hub_mm = _MIN(settings.bowden_mm, float(PICO_MMU_HUB_MM)),
              fast_mm = _MAX(0.0f, settings.bowden_mm - hub_mm - (PICO_MMU_APPROACH_MM));
  bool ok = move(PICO_DRIVE_FEEDER, hub_mm, PICO_MMU_HUB_FEEDRATE, true)
         || move(PICO_DRIVE_FEEDER, fast_mm, PICO_MMU_FEEDRATE, true)
         || move(PICO_DRIVE_FEEDER, settings.bowden_mm - hub_mm - fast_mm + PICO_MMU_EXTRA_MM, PICO_MMU_SYNC_FEEDRATE, true);

  // Back up, press the filament again, and have another go
  for (uint8_t i = PICO_MMU_LOAD_RETRIES; !ok && i--;) {
    move(PICO_DRIVE_FEEDER, -(PICO_MMU_RETRY_MM), PICO_MMU_SYNC_FEEDRATE);
    release(new_lane);
    select(new_lane);
    ok = move(PICO_DRIVE_FEEDER, (PICO_MMU_RETRY_MM) + (PICO_MMU_EXTRA_MM), PICO_MMU_SYNC_FEEDRATE, true);
  }

  // Both motors move the filament into the extruder gears
  if (ok) move(PICO_DRIVE_SYNC_EXTRUDER, settings.grip_mm, PICO_MMU_SYNC_FEEDRATE);

  feeder_enable(false);
  release(new_lane);
  if (!ok) return false;

  // The extruder is on its own from here
  if (to_nozzle) {
    const float left = settings.nozzle_mm - settings.grip_mm,
                slow = _MIN(left, float(PICO_MMU_MELT_ZONE_MM));
    move(PICO_DRIVE_EXTRUDER, left - slow, PICO_MMU_SYNC_FEEDRATE);
    while (!thermalManager.wait_for_hotend(0, false)) safe_delay(100);
    move(PICO_DRIVE_EXTRUDER, slow, PICO_MMU_MELT_ZONE_FEEDRATE);
    move(PICO_DRIVE_EXTRUDER, PICO_MMU_FILL_MM, PICO_MMU_FILL_FEEDRATE);
  }
  else
    move(PICO_DRIVE_EXTRUDER, settings.nozzle_mm - settings.park_mm - settings.grip_mm, PICO_MMU_SYNC_FEEDRATE);

  return filament_present();
}

/**
 * Park the nozzle and wait for the user to fix a problem. Then go back.
 */
void PicoMMU::wait_for_user(FSTR_P const msg, const int8_t index) {
  planner.synchronize();
  const xyz_pos_t resume = motion.position;
  const celsius_t target = thermalManager.degTargetHotend(0);
  const bool can_park = motion.all_axes_homed();

  SERIAL_ERROR_START();
  SERIAL_ECHOLN(F("PICO MMU: "), msg, F(" T"), index);

  if (can_park) nozzle.park(0);

  ui.set_status(msg);
  marlin.wait_start();
  TERN_(HOST_PROMPT_SUPPORT, hostui.continue_prompt(msg));

  KEEPALIVE_STATE(PAUSED_FOR_USER);
  const millis_t heater_off_ms = millis() + SEC_TO_MS(PICO_MMU_PAUSE_NOZZLE_TIMEOUT);
  millis_t next_beep_ms = 0;
  uint8_t beeps = 10;
  bool heater_off = false;
  while (marlin.wait_for_user) {
    const millis_t ms = millis();
    if (beeps && ELAPSED(ms, next_beep_ms)) {
      ERR_BUZZ();
      next_beep_ms = ms + 2000UL;
      --beeps;
    }
    if (!heater_off && ELAPSED(ms, heater_off_ms)) {
      heater_off = true;
      thermalManager.setTargetHotend(0, 0);
    }
    gcode.reset_stepper_timeout();  // Don't lose the position
    marlin.idle(true);
  }

  if (heater_off && target) {
    thermalManager.setTargetHotend(target, 0);
    while (!thermalManager.wait_for_hotend(0, false)) safe_delay(100);
  }

  if (can_park) {
    motion.blocking_move_xy(resume, feedRate_t(NOZZLE_PARK_XY_FEEDRATE));
    motion.blocking_move_z(resume.z, feedRate_t(NOZZLE_PARK_Z_FEEDRATE));
  }
  ui.reset_status();
}

/**
 * Unload the current lane, if any, then load the new one, if any.
 * Don't return until it's done, since the print can't continue without filament.
 */
void PicoMMU::change(const int8_t new_lane, const bool to_nozzle) {
  AllowColdMoves cold;
  planner.synchronize();

  if (lane >= 0) {
    ui.status_printf(0, GET_TEXT_F(MSG_MMU2_UNLOADING_FILAMENT), int(lane + 1));
    while (!try_unload()) wait_for_user(F("Unload failed"), lane);
    lane = PICO_MMU_NO_LANE;
  }

  if (new_lane >= 0) {
    // After a reset there may be filament from an unknown lane
    while (filament_present()) wait_for_user(F("Remove filament"), new_lane);
    ui.status_printf(0, GET_TEXT_F(MSG_MMU2_LOADING_FILAMENT), int(new_lane + 1));
    while (!try_load(new_lane, to_nozzle)) wait_for_user(filament_present() ? F("Remove filament") : F("Load failed"), new_lane);
    lane = new_lane;
    SERIAL_ECHO_MSG(STR_ACTIVE_EXTRUDER, new_lane);
  }

  motion.extruder = 0;  // There's only one actual extruder
  ui.reset_status();
}

bool PicoMMU::too_cold() {
  if (!thermalManager.targetTooColdToExtrude(0)) return false;
  LCD_MESSAGE(MSG_HOTEND_TOO_COLD);
  SERIAL_ERROR_MSG("PICO MMU: ", GET_EN_TEXT_F(MSG_HOTEND_TOO_COLD));
  ERR_BUZZ();
  return true;
}

// T<n>: Change filament in a print, with the tip shaped by the slicer. The first load goes to the nozzle.
void PicoMMU::tool_change(const uint8_t new_lane) {
  if (int8_t(new_lane) == lane) return;
  const bool first = lane < 0;
  if (first && too_cold()) return;
  change(new_lane, first);
}

// M701: Load to the nozzle, unloading first if needed
void PicoMMU::load_to_nozzle(const uint8_t new_lane) {
  if (int8_t(new_lane) == lane || too_cold()) return;
  unload_from_nozzle();
  if (lane < 0) change(new_lane, true);
}

// M702: Shape the tip (unless that's already done) and unload
void PicoMMU::unload_from_nozzle(const bool shape_tip/*=true*/) {
  if (lane < 0) return;
  if (shape_tip && filament_present()) {
    if (too_cold()) return;
    while (!thermalManager.wait_for_hotend(0, false)) safe_delay(100);
    for (uint8_t i = 0; i < COUNT(ram_sequence); ++i) {
      const float e = pgm_read_float(&ram_sequence[i].e), f = pgm_read_float(&ram_sequence[i].feedrate);
      if (e) move(PICO_DRIVE_EXTRUDER, e, MMM_TO_MMS(f)); else safe_delay(f);
    }
  }
  change(PICO_MMU_NO_LANE, false);
}

#endif // HAS_PICO_MMU
