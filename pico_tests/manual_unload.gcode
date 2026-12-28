; Unload by hand: purge, shape the tip, then park the filament in the MMU.
; Raise the nozzle first. After a reset the lane is unknown, so change the M702 line to
; M702 T0 S for lane 1, M702 T1 S for lane 2, M702 T2 S for lane 3 or M702 T3 S for lane 4.

M83
M109 S200
G1 E50 F150        ; fresh filament, so the tip isn't soft
G4 S2
M203 E80
M204 R3000
G1 E-1 F2100
G1 E0.5 F600
G1 E-5 F4200
G1 E2.5 F840
G1 E-1.25 F1680
G1 E1.75 F1800
G1 E1 F30
G1 E-25 F4200
M400
M203 E25
M702 S
M104 S0
