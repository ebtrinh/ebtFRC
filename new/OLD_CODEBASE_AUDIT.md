# FRC Old Codebase Audit Report

**Date:** January 12, 2026
**Project:** FRC 2025 Reefscape Robot
**WPILib Version:** 2025.2.1
**Java Version:** 17

---

## Executive Summary

This audit covers an FRC robot codebase designed for the 2025 Reefscape game. The robot features a swerve drivetrain using CTRE Phoenix 6, an elevator mechanism, a coral dispenser system, dual Limelight vision cameras, and addressable LEDs. The codebase is generally well-structured but contains several bugs, code quality issues, and opportunities for improvement.

---

## Architecture Overview

### Project Structure

```
frc/robot/
├── Main.java                    # Entry point
├── Robot.java                   # Robot lifecycle management
├── RobotContainer.java          # Command bindings and subsystem instantiation
├── FieldUtil.java               # Field position calculations
├── Telemetry.java               # Swerve telemetry publishing
├── LimelightHelpers.java        # Limelight API helpers (vendor library)
├── autos/
│   └── BargeWingAuto.java       # Autonomous routine
├── commands/
│   └── DriveToTargetPose.java   # PID-based drive command
├── generated/
│   └── TunerConstants.java      # Swerve drivetrain configuration
└── subsystems/
    ├── CommandSwerveDrivetrain.java  # Swerve drive subsystem
    ├── Elevator.java                 # Elevator mechanism
    ├── Dispenser.java                # Coral dispenser mechanism
    ├── CoralSensor.java              # Coral detection sensor
    ├── AddressableLedStrip.java      # LED control
    └── Vision.java                   # Vision processing
```

### Hardware Components

| Component | Type | CAN ID(s) |
|-----------|------|-----------|
| Swerve Drive Motors | TalonFX | 12, 13, 22, 23, 32, 33, 42, 43 |
| Swerve Steer Encoders | CANcoder | 11, 21, 31, 41 |
| Pigeon 2 IMU | Pigeon 2 | 50 |
| Elevator Lift | SparkMax (NEO) | 15, 16 |
| Dispenser Wheel | SparkMax (NEO) | 4 |
| Angle Motor | SparkMax (NEO) | 3 |
| Coral Sensor | Digital Input | Port 8 |
| Limit Switch | Digital Input | Port 9 |
| LEDs | Addressable LED | Port 0 |

### Dependencies

- WPILib 2025.2.1
- CTRE Phoenix 6 (swerve, TalonFX, CANcoder, Pigeon2)
- REV Robotics (SparkMax)
- PathPlanner (autonomous pathfinding)
- Limelight (vision processing)

---

## Critical Bugs Found

### 1. **Missing `break` Statement in Switch Case** (Dispenser.java:177-178)
**Severity:** HIGH
**Location:** `Dispenser.java`, line 177-178

```java
case DISABLED:
    setAngle(angleSetpointBase);  // Missing break!
case STOWED:
    setAngle(angleSetpointStowed);
    break;
```

**Issue:** The `DISABLED` case is missing a `break` statement, causing it to fall through to `STOWED`. This means when `ReefLevel.DISABLED` is set, the angle will be set to `angleSetpointBase` and then immediately overwritten to `angleSetpointStowed`.

**Fix:** Add `break;` after line 178.

---

### 2. **Hardcoded Limelight Name in Vision.java** (Vision.java:129)
**Severity:** MEDIUM
**Location:** `Vision.java`, line 129

```java
public static void addVisionMeasurementMT2(CommandSwerveDrivetrain drivetrain, String limelightName, double omegaRps) {
    var mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight");  // Should use limelightName parameter!
```

**Issue:** The `limelightName` parameter is passed but ignored. The method always uses `"limelight"` instead of the parameter, making the second limelight ("limelight-two") measurements incorrect.

**Fix:** Replace `"limelight"` with `limelightName` parameter.

---

### 3. **Unused Variable `maxSpeed`** (DriveToTargetPose.java:44)
**Severity:** LOW
**Location:** `DriveToTargetPose.java`, line 44

```java
private final double maxSpeed = 4.5; // m/s
```

**Issue:** This variable is declared but never used. It appears to be intended for speed limiting but is not applied anywhere.

---

### 4. **Potential Null Pointer Exception** (Vision.java:71)
**Severity:** MEDIUM
**Location:** `Vision.java`, line 71

```java
return fieldLayout.getTagPose(id).get().toPose2d();
```

**Issue:** If `fieldLayout.getTagPose(id)` returns an empty Optional (for invalid tag IDs beyond the check), calling `.get()` will throw `NoSuchElementException`. The check `id <= 0` doesn't cover all invalid IDs.

**Fix:** Use `orElse()` or proper Optional handling:
```java
return fieldLayout.getTagPose(id).map(p -> p.toPose2d()).orElse(new Pose2d());
```

---

### 5. **Subsystem Not Registered** (CoralSensor)
**Severity:** MEDIUM
**Location:** `Dispenser.java`, line 33

```java
private CoralSensor coralSensor = new CoralSensor();
```

**Issue:** `CoralSensor` extends `SubsystemBase` but is never registered with the `CommandScheduler` (not returned from `RobotContainer`). Its `periodic()` method publishing to SmartDashboard will not be called.

---

## Code Quality Issues

### 1. **Magic Numbers Throughout Code**

Multiple files contain unexplained numeric constants:

**Elevator.java:**
```java
private final double scoringOffsetL23 = -0.05;  // L2 and L3 have the same angle
private final double scoringOffsetL4 = 0.09;    // L4 has a different angle
```

**FieldUtil.java:**
```java
double offset = isLeft ? 6 : 7;
Translation2d baseTranslation = new Translation2d(0.50, Units.inchesToMeters(sign * offset + 11));
```

**Recommendation:** Create a `Constants.java` file to centralize all magic numbers with descriptive names.

---

### 2. **Inconsistent Naming Conventions**

| File | Issue |
|------|-------|
| `RobotContainer.java` | Fields mix `m_` prefix (`m_Chooser`) with no prefix (`joystick`, `vision`) |
| `Elevator.java` | Uses `lift` instead of more descriptive `elevatorMotor` |
| `Dispenser.java` | Uses `dispenser` for motor (confusing with class name) |

---

### 3. **Subsystem Instantiation Inside Subsystems** (Elevator.java:34)

```java
private Dispenser dispenser = new Dispenser();
```

**Issue:** The `Elevator` subsystem instantiates `Dispenser` internally. This violates the principle that `RobotContainer` should own all subsystems for proper command scheduling and testing.

**Better Pattern:**
```java
// In RobotContainer:
private Elevator elevator;
private Dispenser dispenser;

public RobotContainer() {
    dispenser = new Dispenser();
    elevator = new Elevator(dispenser);
    // ...
}
```

---

### 4. **Static Methods in Vision Subsystem**

`Vision.java` has many static methods like `addVisionMeasurementMT1()`, `targetBranch()`, etc. This makes testing difficult and doesn't follow the WPILib subsystem pattern where state should be encapsulated.

---

### 5. **Duplicate Code in Autonomous**

`BargeWingAuto.java` has repeated sequences:
```java
// This pattern repeats 3 times with minor variations:
new DriveToTargetPose(drivetrain, scoringPose1).withTimeout(4)
.alongWith(Commands.waitUntil(isCloseToReef1Supplier).andThen(elevator.setTargetCommand(ReefLevel.LEVEL_4))),
elevator.score(ReefLevel.LEVEL_4),
elevator.setTargetCommand(ReefLevel.INTAKE),
```

**Recommendation:** Extract to a helper method:
```java
private Command scoreAtPose(Pose2d pose, BooleanSupplier closeSupplier) {
    return new DriveToTargetPose(drivetrain, pose).withTimeout(4)
        .alongWith(Commands.waitUntil(closeSupplier).andThen(elevator.setTargetCommand(ReefLevel.LEVEL_4)))
        .andThen(elevator.score(ReefLevel.LEVEL_4))
        .andThen(elevator.setTargetCommand(ReefLevel.INTAKE));
}
```

---

### 6. **Missing Null Checks**

**Robot.java:30-38:**
```java
var driveState = m_robotContainer.drivetrain.getState();
```
No null check if drivetrain initialization fails.

**Vision.java:34-45:**
```java
return transformFromTag(tagId, transform);
```
No validation that `tagId` corresponds to an actual reef/station tag.

---

## Performance Concerns

### 1. **JSON Parsing in Telemetry**
`Telemetry.java` writes arrays to SignalLogger every cycle. While using pre-allocated arrays is good, the string concatenation for key names could be optimized.

### 2. **LED Strip Updates Every Cycle**
`AddressableLedStrip.periodic()` always calls `ledStrip.setData(ledBuffer)`, even when the state hasn't changed. This could be optimized to only update when `setState()` is called.

### 3. **Multiple NetworkTables Lookups**
`Dispenser.periodic()` and `Elevator.periodic()` make multiple SmartDashboard calls each cycle. Consider batching these or using Shuffleboard's more efficient tab-based approach.

---

## Safety Recommendations

### 1. **Elevator Soft Limits**
While there's a `shouldDisablePID()` check, there are no hardware soft limits configured on the SparkMax controllers. Add:
```java
config.softLimit
    .forwardSoftLimit(level4Setpoint + 0.1)
    .forwardSoftLimitEnabled(true)
    .reverseSoftLimit(baseHeight - 0.02)
    .reverseSoftLimitEnabled(true);
```

### 2. **Motor Stall Detection**
No current monitoring or stall detection for elevator or dispenser motors. A jammed coral could burn out motors.

### 3. **Vision Sanity Checks**
Vision measurements are added with minimal validation. Consider adding:
- Bounds checking (pose within field dimensions)
- Jump detection (reject poses that teleport too far from current estimate)
- Historical averaging to smooth outliers

---

## PID Tuning Notes

### Elevator Controller
```java
private final double kP = 3;
private final double kI = 0.01;
private final double kD = 20;
```
- The `kD` value of 20 is very high relative to `kP` of 3. This could cause oscillation or jitter.
- Consider using motion profiling instead of raw position PID.

### DriveToTargetPose Controller
```java
private final ProfiledPIDController xController = new ProfiledPIDController(
    3.5, 0, 0,
    new TrapezoidProfile.Constraints(4.5, 2.0)
);
```
- No I-gain means steady-state error correction relies purely on feed-forward.
- The theta controller has a very low kP (0.1) which may cause slow rotation response.

---

## Testing Gaps

1. **No Unit Tests** - The project has JUnit configured but no actual test files.
2. **No Simulation Support** - While simulation is enabled in build.gradle, there's no physics simulation for the elevator or dispenser.
3. **No Command Tests** - Complex commands like `BargeWingAuto` have no testing coverage.

---

## Recommended Refactoring Priority

### High Priority (Safety/Functionality)
1. Fix the missing `break` in `Dispenser.setAngleTarget()`
2. Fix the hardcoded limelight name in `Vision.addVisionMeasurementMT2()`
3. Add elevator soft limits
4. Fix `CoralSensor` subsystem registration

### Medium Priority (Code Quality)
1. Create `Constants.java` for magic numbers
2. Move subsystem instantiation to `RobotContainer`
3. Add proper null/bounds checking to Vision methods
4. Standardize naming conventions

### Low Priority (Optimization)
1. Optimize LED updates
2. Batch SmartDashboard calls
3. Add unit tests
4. Add simulation support

---

## File-by-File Summary

| File | Lines | Issues | Notes |
|------|-------|--------|-------|
| Main.java | 16 | 0 | Standard WPILib entry point |
| Robot.java | 96 | 1 | Vision integration, missing null checks |
| RobotContainer.java | 230 | 2 | Complex bindings, duplicate code patterns |
| Elevator.java | 353 | 3 | Subsystem coupling, magic numbers |
| Dispenser.java | 266 | 2 | **Missing break statement (critical)** |
| Vision.java | 145 | 3 | **Hardcoded limelight name (bug)**, static methods |
| CommandSwerveDrivetrain.java | 344 | 1 | Well-structured, generated code |
| DriveToTargetPose.java | 128 | 1 | Unused variable, good PID structure |
| BargeWingAuto.java | 72 | 1 | Duplicate code patterns |
| FieldUtil.java | 93 | 1 | Magic numbers |
| Telemetry.java | 125 | 0 | Standard CTRE telemetry |
| CoralSensor.java | 30 | 1 | Not registered as subsystem |
| AddressableLedStrip.java | 172 | 1 | Updates every cycle (inefficient) |
| TunerConstants.java | 287 | 0 | Generated by Tuner X |
| LimelightHelpers.java | 1587 | 0 | Vendor library (v1.10) |

---

## Appendix: Complete Constants Recommendation

```java
package frc.robot;

import edu.wpi.first.math.util.Units;

public final class Constants {
    public static final class ElevatorConstants {
        public static final int LIFT_MOTOR_ID = 15;
        public static final int LIFT_FOLLOWER_ID = 16;

        public static final double GEAR_RATIO = 10.71;
        public static final double SPROCKET_RADIUS = Units.inchesToMeters(0.875);
        public static final double ELEVATOR_TO_CHAIN = 3.0;

        public static final double BASE_HEIGHT = Units.inchesToMeters(9.875);
        public static final double LEVEL_2_HEIGHT = 0.81;
        public static final double LEVEL_3_HEIGHT = 1.21;
        public static final double LEVEL_4_HEIGHT = 1.86;
        public static final double CLEAR_INTAKE_HEIGHT = Units.inchesToMeters(27);

        public static final double SCORING_OFFSET_L23 = -0.05;
        public static final double SCORING_OFFSET_L4 = 0.09;

        public static final double kP = 3.0;
        public static final double kI = 0.01;
        public static final double kD = 20.0;
        public static final double kG = 0.42;
        public static final double kV = 0.1 / 60.0;
        public static final double kS = 0.05;
    }

    public static final class DispenserConstants {
        public static final int DISPENSER_MOTOR_ID = 4;
        public static final int ANGLE_MOTOR_ID = 3;
        public static final int LIMIT_SWITCH_PORT = 9;

        public static final double WHEEL_RADIUS = Units.inchesToMeters(2);
        public static final double WHEEL_GEAR_RATIO = 4.0;
        public static final double ANGLE_GEAR_RATIO = 15.0;

        public static final double ANGLE_OFFSET = 300.0;
        public static final double ANGLE_STOWED = 0 + ANGLE_OFFSET;
        public static final double ANGLE_BASE = 66 + ANGLE_OFFSET;
        public static final double ANGLE_INTAKE = 32 + ANGLE_OFFSET;
        public static final double ANGLE_L2_L3 = 20 + ANGLE_OFFSET;
        public static final double ANGLE_L4 = 45 + ANGLE_OFFSET;
    }

    public static final class VisionConstants {
        public static final String LIMELIGHT_MAIN = "limelight";
        public static final String LIMELIGHT_TWO = "limelight-two";

        public static final double MAX_AMBIGUITY = 0.5;
        public static final double MAX_OMEGA_RPS = 2.0;
    }

    public static final class DriveConstants {
        public static final double MAX_SPEED_MPS = 4.73;
        public static final double MAX_ANGULAR_RATE = 0.75 * 2 * Math.PI;  // 0.75 rot/s
        public static final double DEADBAND = 0.05;
    }
}
```

---

*End of Audit Report*
