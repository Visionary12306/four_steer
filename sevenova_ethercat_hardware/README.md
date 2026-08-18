# sevenova_ethercat_hardware

ROS 2 Humble `hardware_interface::SystemInterface` framework for the Sevenova
eight-axis swerve chassis using an IgH EtherCAT master and ZeroErr eRob drives.

Implemented contracts:

- eight slaves at fixed logical positions `0..7`;
- ZeroErr identity `0x5A65726F:0x00029252`, revision `0x00000001`;
- CSP for steering and CSV for wheel drive;
- fixed ESI PDOs `0x1605` and `0x1A06`;
- 50 Hz control and 20 ms DC Sync0 with AssignActivate `0x0300`;
- explicit DC reference selection at slave position 3 for the current A/B experiment;
- SM2 output watchdog enabled without writing watchdog divider/interval values;
- explicit asynchronous `0x4602:00` brake SDO requests;
- WC, link, slave count, AL state, CiA 402 state, and drive error monitoring;
- steering/drive velocity and acceleration limits in the hardware layer;
- finite-value, overspeed, steering-range, and encoder-jump feedback checks;
- bounded bus, disable, brake-request, and enable activation phases;
- global and per-axis calibration interlocks;
- no automatic CiA 402 fault reset or automatic safety-latch recovery.

This package also exports
`sevenova_ethercat_hardware/TimedJointGroupVelocityController`. It requires a
fresh, finite four-wheel command and writes zero to all wheel velocity
interfaces after the configured `command_timeout` (currently `0.20 s`).

The CMake build detects `ecrt.h` and `libethercat`. When they are absent, the
package still builds its state machine and tests, but the installed hardware
plugin rejects real-hardware configuration with a clear error. It never falls
back to simulated EtherCAT.

The current laptop has the IgH userspace and kernel backend installed. A prior
eight-slave 250 Hz disarmed test over an AX88179B USB NIC with `ec_generic`
exposed a transient incomplete working counter and DC differences above the
current 20 ms motion-interlock limit. This equals one complete 50 Hz control cycle and is not a
DC performance qualification. The new 50 Hz configuration has not yet been validated on
the bus. This diagnostic link is not a substitute for the final I210 + native
`ec_igb` path. Do not set `allow_motion=true` until the realtime, DC, watchdog,
disconnect, and onsite motion tests in the commissioning guide are complete.

See [commissioning_zh_CN.md](docs/commissioning_zh_CN.md) before connecting a
powered chassis.
