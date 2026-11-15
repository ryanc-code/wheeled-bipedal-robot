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
6. Decode encoder frames and compare measured vs theoretical encoder position(at 90degrees)
7. Decode temperature frames (motor and FET), compare with USB measured
7. Decode Iq frames (Iq_setpoint and measured_Iq), compare with USB measured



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

Heartbeat identifier: 0x021 (Command ID = 0x01)
Encoder identifier: 0x029 (Command ID = 0x09)
- Bytes 0-3 = Rotor Pos (revolutions)
- Bytes 4-7 = Rotor Vel (revolutions)
Temperature identifier = 0x035(Command ID = 0x15)
- Bytes 0-3 = Motor temp (deg C)
- Bytes 4-7 = Fet temp (deg C)
Current identifier = 0x034(Command ID = 0x14)
- Bytes 0-3 = Iq setpoint (A)
- Bytes 4-7 = Iq measured (A)
Bitrate: 500 kbps
Node ID: 1
All current and temp values are encoded as little-endian float32 values.

**Driver Params:
Motor Torque Constant = 0.097Nm/A
Gear ratio 8:1
Current limit 4A
Torque limit 0.5Nm
Vel limit 15 rev/s


OUTPUT SHAFT ANGLE vs MEASURED POSITION
at -90 degrees, the measured position = -1.810, expected is -1.798
at 0 degrees, the measured position = 0.202
at 90 degrees, the measured position is 2.235, expected is 2.202

1 revolution = 360 degrees = 2pi rad
Encoder position is measured interms of rotor revolutions
IF we consider the 0 degree measuremet as the reference point:
Theta output = (P_rotor - P_0)/8 * 2pi

Calculated angle based on encoder position:
at -90degrees = (-1.810 - 0.202) / 8 * 2*pi = -1.580 rad = -90.54 degrees
at +90degrees = (2.235 - 0.202) / 8 * 2*pi = -1.597 rad = -91.49 degrees

Therefore, P_output = P_rotor / 8

Current Filtering:
Instantaneous measured Iq flucutates during static torque control. A moving average was implemented to obtain a more representative current reading
Window size: 100 samples
Sample freq: 100Hz
Implementation: Circular buffer and running sum


Torque Estimation:
rotorTorque = iqAverage* 0.097f;
idealTorque = iqAverage * 0.776f;
Empirical Gearbox output torque:
estimatedTorque = iqAverage * 0.62f;

The emprical coefficient accounts for the observed diferrence between ideal and measured static output torque. It was established through previous mechanical testing and validated in this experiment. Measurement were made with a lever arm and kitchen scale.

**Direct usb commands were confirmed to correspond to rotor-side torque

| Input Torque (Nm) | Iq Setpoint (A) | Avg Iq (A) | Net Scale (g) | Ideal Torque (Nm) | Estimated Torque (Nm) | Measured Torque (Nm) | Motor Temp (°C) | FET Temp (°C) |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.05 | 0.515 | 0.518 | 500  | 0.402 | 0.321 | 0.360 | 32.17 | 41.60 |
| 0.10 | 1.031 | 1.040 | 920  | 0.807 | 0.645 | 0.663 | 32.40 | 41.66 |
| 0.15 | 1.546 | 1.550 | 1600 | 1.203 | 0.961 | 1.153 | 32.70 | 42.44 |
| 0.20 | 2.062 | 2.080 | 1894 | 1.614 | 1.290 | 1.364 | 32.97 | 42.44 |
| 0.25 | 2.577 | 2.580 | 2186 | 2.002 | 1.600 | 1.575 | 34.40 | 43.50 |
| 0.30 | 3.093 | 3.090 | 2690 | 2.398 | 1.916 | 1.938 | 40.40 | 46.30 |
| 0.15 (Repeat) | — | — | 1500 | — | — | 1.081 | — | — |

Current Tracking

Measured current closely followed the current setpoint throughout the experiment.
Mean absolute percentage tracking error: approximately 0.47%
Maximum percentage tracking error: approximately 0.87%
CAN current readings were also confirmed to agree with USB readings through direct observation.

Physical Torque Estimation

Measured output torque was calculated using:
Torque = net mass × 9.81 × 0.07343
At the two highest tested loads, the effective output torque coefficients were:
2.58 A: 0.610 Nm/A
3.09 A: 0.627 Nm/A
Mean: 0.619 Nm/A
These results agree closely with the previously established empirical coefficient of 0.62 Nm/A.
The existing torque estimation model will therefore be retained.

Conclusion

CAN heartbeat, position, current and temperature feedback were successfully decoded and validated.

The actuator demonstrated consistent current tracking, and the physical torque measurements supported the existing empirical output torque coefficient of 0.62 Nm/A.

The experiment also confirmed rotor-side scaling for direct USB torque commands and identified the dedicated torque limit parameter supported by the GDS68 firmware.

Status: Completed for static feedback validation.

Next experiment: Heartbeat and fault decoding, followed by CAN command transmission.

GDS68/GIMS6010-8 Specific Behavier

According to the CYberbeast Driver User Manual, page 48, Get_Encoder_Estimates (0x09) only provides position and velocity feedback during closed_loop control
- Before entering closed-loop control, feed back is zero
- During closed-loop control, feed back updates continuously
- After returning to idle: feedback retains previous closed-loop values

Receiving the CAN frames does not mean valid live encoder feedback, therefore axis state must also be monitored

HOWEVER:

Based on experimental results:

Encoder data is frozen at 0 UNTIL closed loop control is enabled. Then, encoder data remains live even when states is switched back to IDLE


GIM6010-8 Motor Manual rev2.2, page 48, specifies rotor-side position (rev) and velocity (rev/s) for the encoder estimates message. Divide by the gearbox ratio of 8 when converting to output shaft measurement


