G91
G1 Z5 F300
G90
M83
G1 E2 F2400        ; undo the slicer's last 2 mm retract, so the tip moves start in the right place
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
