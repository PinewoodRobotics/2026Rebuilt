# Robot Button Mapping

Source of truth: `src/main/java/frc/robot/RobotContainer.java`

## Visual Map

```mermaid
flowchart TB
  subgraph LS["Left Flight Stick (USB 0)"]
    LS_ROT["Twist / rotation axis"] --> DRIVE_ROT["Swerve rotation"]
  end

  subgraph RS["Right Flight Stick (USB 1)"]
    RS_Y["Joystick Y axis"] --> DRIVE_X["Swerve X translation"]
    RS_X["Joystick X axis"] --> DRIVE_Y["Swerve Y translation"]
    RS_B5["B5 press"] --> RESET_DRIVER["Reset driver-relative heading to current gyro"]
    RS_B6["B6 press"] --> RESET_ZERO["Reset driver-relative heading to zero"]
  end

  subgraph OP["Operator Panel (USB 2)"]
    OP_BLACK["Black button press"] --> RESET_GLOBAL["Reset odometry heading to face away from driver station"]
  end

  DRIVE_X --> DRIVE_MODE["Field-relative swerve teleop"]
  DRIVE_Y --> DRIVE_MODE
  DRIVE_ROT --> DRIVE_MODE
```

## Binding Table

| Control | Type | Behavior |
| --- | --- | --- |
| Left flight stick twist | Analog | Commands swerve rotation |
| Right flight stick X | Analog | Commands swerve Y translation |
| Right flight stick Y | Analog | Commands swerve X translation |
| Right flight stick `B5` | Press | Resets driver-relative swerve heading to the current gyro rotation |
| Right flight stick `B6` | Press | Resets driver-relative swerve heading to zero |
| Operator panel black button | Press | Resets odometry and gyro heading to face away from the alliance driver station, keeping the current translation |
