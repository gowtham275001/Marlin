; Hand-fed tip test. The MMU is not used.
; Same as SP_TEST_MANUAL_TIP_FORMING in the Pico MMU guide, with a shorter park for this V6 extruder.
; Raise the nozzle, take the PTFE tube off the top of the extruder, and have a clean-cut strand ready.

M83
M109 S195          ; print temperature

; --- Load by hand: push the strand into the gears until they grab it ---
M117 Push filament in
G1 E30 F180        ; slow for 10 seconds, to catch the filament
G1 E25 F600
G1 E70 F150        ; fill the nozzle and purge
G4 S2              ; let the pressure drop

M203 E80           ; allow fast pulls (normally 25)
M204 R3000         ; and quick starts

; --- Pause retract and push ---
G1 E-1 F2100
G1 E0.5 F600       ; pause_push_dist 0.5, pause_push_speed 10

; --- Cooldown ---
G1 E-5 F4200       ; cooldown_dist 5, cooldown_pull_speed 70
G1 E2.5 F840
G1 E-1.25 F1680

; --- Dip ---
G1 E1.75 F1800     ; DIP DEPTH: dip_melt_gap 2, dip_speed 30
G1 E1 F30          ; DIP TIME: F30 = 2 seconds, F60 = 1 second

; --- Park ---
G1 E-25 F4200      ; park_speed (theirs is 130, this is 70)

; --- Push the filament out of the gears ---
M400
M203 E25           ; normal limit
G1 E-50 F840
M117 Check the tip
M104 S0            ; nozzle off
