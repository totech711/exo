# exo-pixy

Standalone XMC4700 Relax Kit project for the Pixy cameras. Reads both Pixy2 cams over SPI and
sends every marker it sees to the arm XMC over XBee.

- Pixy SPI: USIC1 CH0 (1 MHz master), chip selects camera A = P0.0, camera B = P0.10
- XBee UART: USIC2 CH0, 9600 8N1, TX P5.0 / RX P5.1 (send only)
- Packet (14 bytes): `FF AA | cam | x_hi x_lo | y_hi y_lo | w_hi w_lo | h_hi h_lo | index | age | CRC-8`
  (CRC over bytes 2-12, polynomial 0x07)

The arm firmware still needs a receiver for this packet; it currently only decodes the flex
packet (`AA 55`).

Build: `make build`, or F5 in VS Code after `make vscode`.
