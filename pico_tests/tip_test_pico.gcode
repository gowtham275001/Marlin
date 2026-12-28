; PICO MMU tip test, lane 1, using the original Pico MMU moves (the 6 step diagram)
; Shapes at print temperature, with no cooldown. The final pull is shortened for this V6 extruder.
; Start with the extruder empty, the filament parked, and the nozzle well above the bed.

M83
M109 S195          ; print and tip temperature

; --- 1. Load lane 1 and purge, like printing ---
M701 T0
G1 E50 F150
G4 S2              ; let the pressure drop

M203 E80           ; allow fast pulls (normally 25)
M204 R3000         ; and quick starts

; --- 2. Pause retract ---
G1 E-1 F2100

; --- 3. Push ---
G1 E0.5 F600

; --- 4. Cooldown: snap off from the melt, then short push and pull ---
G1 E-5 F4200       ; PULL SPEED (4200 = 70mm/s). Lower if the extruder clicks
G1 E2.5 F840
G1 E-1.25 F1680

; --- 5. Dip: go close to the heat, then creep to burn off the string ---
G1 E1.75 F1800     ; DIP DEPTH. More = closer to the heat
G1 E1 F30          ; DIP TIME: F30 = 2 seconds, F60 = 1 second

; --- 6. Park: long fast pull ---
G1 E-25 F4200      ; PULL SPEED, same as above

M400
M203 E25           ; normal limit
M702 S             ; both motors unload, no extra shaping
M104 S0            ; nozzle off
