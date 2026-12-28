; Pico MMU tip forming, the 6 steps from the diagram. Lane 1.
; Before: extruder empty, lane 1 cut clean and parked, nozzle at least 50 mm above the bed.

; ===== SETUP =====
M83                ; relative extruder moves
M109 S195          ; heat up and wait
M701 T0            ; load lane 1
M203 E80           ; allow 70 mm/s pulls
M204 R3000         ; quick starts

; ===== STEP 1: PRINTING =====
G1 E80 F150        ; push plastic through, like a print
G4 S2              ; let the pressure drop

; ===== STEP 2: PAUSE RETRACT =====
G1 E-1 F2100       ; up 1 mm

; ===== STEP 3: PUSH =====
G1 E0.5 F600       ; down 0.5 mm

; ===== STEP 4: COOLDOWN =====
G1 E-5 F4200       ; long pull up, fast
G4 S3              ; COOLDOWN PAUSE: 3 seconds for the tip to set. Change only this number
G1 E2.5 F840       ; push down
G1 E-1.25 F1680    ; short pull up

; ===== STEP 5: DIP =====
G1 E1.75 F1800     ; down, close to the heat
G1 E1 F60          ; creep for 1 second to melt the string off

; ===== STEP 6: PARK =====
G1 E-25 F4200      ; long pull up, fast

; ===== UNLOAD TO THE MMU =====
M400               ; wait for the moves to finish
M203 E25           ; normal speed limit
M702 S             ; unload only, no extra tip shaping
M104 S0            ; nozzle off
