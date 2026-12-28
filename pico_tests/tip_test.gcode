; PICO MMU single filament test, lane 1: load > purge > shape tip > unload
; Print at 195C, shape the tip at 185C. The tip moves are here (not in M702) so they are easy to change.
; Start with the extruder empty, the filament parked, and the nozzle well above the bed.

M83
M302 S160          ; so a small temperature dip doesn't block the extruder
M109 S195          ; print temperature

; --- Load lane 1 ---
M701 T0
G1 E50 F150        ; purge

; --- Cool down for the tip ---
M109 R185          ; tip temperature. Change only this number between tests

; --- Ramming ---
G1 E4 F1000
G1 E6 F1500

; --- Pull out of the melt zone ---
G1 E-32 F1500

; --- Cooling moves ---
G1 E5 F400
G1 E-5 F400
G1 E5 F400
G1 E-5 F400
G1 E5 F400
G1 E-5 F400
G4 S3              ; let the tip set

; --- Dip: melt the strand off, then straight out ---
G1 E14 F1500       ; dip depth. Use the same number on the next move
G1 E-14 F1500
G4 S3

; --- Unload with both motors, without shaping again ---
M702 S
M302 S170          ; normal minimum temperature
M104 S0            ; nozzle off
