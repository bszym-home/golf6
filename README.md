# Golf6 Power Management System

This is a MSP430G2553 firmware implementation for a power management and control system. The system features:

- Timer-driven state machine for power sequencing
- Dual UART communication (hardware and software UART)
- I2C interface for EEPROM and temperature sensors
- Circular EEPROM buffer for data logging
- Power state management with battery monitoring
- Switch input handling for system control
- LED indicators for system status

## Hardware Components

- MSP430G2553 microcontroller
- Hardware UART for communication
- Software UART (bit-banged) for additional communication
- I2C interface for EEPROM and temperature sensors
- Power sequencing for Raspberry Pi and radio modules
- Battery monitoring and charging state detection
- Push button for system control

## Features

- Power on/off sequencing with proper timing
- Battery low detection and automatic shutdown
- Charging state monitoring
- Data logging to EEPROM with circular buffer
- UART command interface for system control
- Reboot functionality
- LED status indicators

## Build Instructions

1. Install MSP430 development tools
2. Compile with MSP430-GCC
3. Flash to MSP430G2553 microcontroller

## License

MIT License