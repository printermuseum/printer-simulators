; proves the simulator: drives X into the frame with the firmware's own limits switched off. Must be BAD
G21
G90
G28
G1 X50 Y50 Z5 F3000
M211 S0
G1 X400 F6000
M400
M84
