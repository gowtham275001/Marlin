; PICO MMU tip test, lane 1, using the tip moves built into M702
; Start with the extruder empty, the filament parked, and the nozzle well above the bed.

M83
M109 S195
M701 T0
G1 E50 F150        ; purge
M702               ; shape the tip and unload
M104 S0            ; nozzle off
