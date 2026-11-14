Date: November 14, 2026
Objective:
Establish CAN communication between esp32-Wroom and GDS68 motor controller using the sn65hvd230 transreceiver
Verify motor control and torque mode

Method:
1. Connect wiring
2. Verify bus termination resistance, using external resistor
3. Read GDS68 CAN config using odrivetool
4. Configure ESP32 TWAI controller
5. Receive and count CAN frames, record message identifiers, and record communication error counters


Troubleshooting:
- Initial termination resistance readings were inconsistent -> gds68 has a software controller internal resistor, that isn't measured when unpowered, identified and corrected loose jumper connection
- Final unpowered bus resistance measured 59.5 ohm
- Received message only when a shared ground connection was dsicovered
Results:
Total frames per reporting interval: 110
Heartbeat frames: 10
Controller state: 1
TX error: 0
RX error: 0
Bus error: 0
Missed frames: 0

Heartbeat identifier: 0x021
Endoer identifier: 0x029


