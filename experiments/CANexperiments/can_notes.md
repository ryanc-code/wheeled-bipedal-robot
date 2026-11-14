# CAN Bus Fundamentals

## Overview
CAN (Controller Area Network) is a message-based serial communication protocol that allows multiple nodes to communicate over a shared differential bus.

## Communication Layers
- Application protocol: Defines message IDs and payload meanings.
- CAN controller: Handles framing, arbitration, timing and error detection.
- Transceiver: Converts digital TX/RX signals into differential CAN signals.

## Physical Layer
- CAN H and CAN L form a differential pair.
- Dominant bit = logical 0.
- Recessive bit = logical 1.
- Differential signalling improves immunity to common-mode interference.
- A compatible ground reference is required.
- Terminate each physical end of the bus with 120 Ω.
- Combined termination resistance should be approximately 60 Ω.

## CAN Frames
- Standard identifier: 11 bits.
- Extended identifier: 29 bits.
- Classical CAN payload: up to 8 bytes.
- DLC specifies the data length.
- CRC detects transmission errors.
- ACK indicates reception of a valid frame, not execution of a command.

## Arbitration
- Lower numerical identifiers have priority among standard data frames.
- Dominant bits override recessive bits.
- A node that loses arbitration stops transmitting and retries later.
- Arbitration is non-destructive.

## Error Handling
- TEC: Transmit Error Counter.
- REC: Receive Error Counter.
- Error active, error passive and bus-off states.
- Automatic retransmission improves communication reliability.

## Timing
- Bit duration = 1 / bitrate.
- At 500 kbps, bit duration = 2 µs.
- An eight-byte standard frame occupies approximately 111 bits before additional bit stuffing.
- Bus utilization = total transmitted bits per second / bitrate.

## Application Considerations
- Feedback freshness and communication latency affect control performance.
- CAN communication success does not guarantee command execution.
- Watchdogs and application-level fault handling are necessary.