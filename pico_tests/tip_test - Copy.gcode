; PICO MMU tip shaping test, lane 1 (T0)
; Start with the extruder empty and the filament at its park position.

M83
M701 T1            ; lane to load (T0 = lane 1)
G1 E50 F150        ; purge

; --- Ramming ---
G1 E4 F1000
G1 E6 F1500

; --- Pull out of the melt zone ---
G1 E-20 F1500
G1 E-12 F1500

; --- Cooling moves ---
G1 E5 F400
G1 E-5 F400
G1 E5 F400
G1 E-5 F400
G1 E5 F400
G1 E-5 F400
G4 S3              ; let the tip set

; --- Dip: melt the string off, then straight out ---
G1 E14 F1500       ; dip depth. Use the same number on the next move
G1 E-14 F1500
G4 S3

; --- Pull back to the park position ---
M702 S             ; both motors pull until the sensor clears, then the feeder parks it

; --- Finish ---
