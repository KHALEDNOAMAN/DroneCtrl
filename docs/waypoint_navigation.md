# Waypoint Navigation

The current waypoint navigator exists only in `simulator/src/engine/Autopilot.ts`.
Its fixed route is defined by `CHECKPOINTS` in
`simulator/src/utils/constants.ts`. It is a browser-side autopilot for a 3D
circuit, not firmware GPS navigation.

## Simulator implementation

1. A waypoint is a position in the simulator's world coordinate system.
2. Position error is converted to a horizontal velocity setpoint.
3. Velocity error becomes a horizontal acceleration command.
4. Acceleration is mapped to roll and pitch setpoints.
5. The existing attitude PID loops produce motor commands.

The simulator also supports takeoff, altitude hold, heading tracking, gate
capture and looping the circuit. Its waypoint coordinates are not latitude,
longitude or geodetic altitude.

## Planned firmware GPS navigation

Firmware GPS waypoint navigation is not implemented yet. A future
implementation will need:

- A GPS serial driver and GNSS fix/validity handling
- Position and ground-course estimation
- A local origin or coordinate conversion
- Haversine or projected coordinate distance and bearing calculations
- Firmware waypoint storage and mission sequencing
- Geofence and recovery behavior
- Barometric altitude or another validated vertical measurement

GPS, barometer and magnetometer data are also not present in the HIL sensor
frame documented in [hil.md](hil.md).