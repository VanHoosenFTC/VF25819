package org.firstinspires.ftc.teamcode.mechanisms;

import static dev.nextftc.telemetry.Telemetry.log;
import static dev.nextftc.units.Units.Degrees;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.units.measuretypes.Angle;

import org.firstinspires.ftc.teamcode.data.Alliance;
import org.firstinspires.ftc.teamcode.data.Config;

import java.util.function.Supplier;

@Configurable
public class Turret implements Mechanism {

    private static final double MOTOR_TICKS_PER_REV = 1425.1;
    private static final double TURNTABLE_GEAR_RATIO = 4.0;
    private static final double TICKS_PER_TURNTABLE_REV = MOTOR_TICKS_PER_REV * TURNTABLE_GEAR_RATIO;
    private static final Angle ANGLE_PER_COUNT = Degrees.of(360.0 / TICKS_PER_TURNTABLE_REV);

    private final NextMotor turretMotor = new NextMotor(
            RobotController.controlHub(),
            Config.turretMotor,
            ANGLE_PER_COUNT,
            0.01
    );

    private static final Angle HOME_ANGLE = Degrees.of(0);
    private static final Angle LEFT_ANGLE = Degrees.of(-90);
    private static final Angle RIGHT_ANGLE = Degrees.of(90);

    private static final double TOLERANCE_DEGREES = 2.0;

    // --- Fast & Accurate Tracking Parameters ---
    public static double VISION_ALPHA = 0.38;         // Higher alpha for snappy auto response (0.35 - 0.45 range)
    public static double VISION_DEADBAND_DEG = 0.8;   // Tightened deadband to prevent stopping early on left edge
    public static double TARGET_OFFSET_DEG = 1.5;     // Trim offset to pull left-aiming bias back to dead-center
    public static int REQUIRED_STABLE_FRAMES = 5;     // Faster lock declaration (~100ms)

    public static boolean debugLogsEnabled = false;

    // Motor position gains
    public static double kP = 0.025;                   // Increased from 0.01 to deliver snappy motor voltage
    public static double kS = 0.05;
    public static double kV = 0.0000571;

    private boolean isZeroed = false;
    private double zeroOffsetDeg = 0.0;
    private double currentTargetDeg = 0.0;
    private double filteredTargetDeg = 0.0;

    private final double MAX_SPEED_DEG_PER_SEC = 500.0;
    private final Angle MIN_TURRET_ANGLE_DEG = LEFT_ANGLE;
    private final Angle MAX_TURRET_ANGLE_DEG = RIGHT_ANGLE;

    // Vision state fields
    private boolean isTargetLocked = false;
    private int insideToleranceLoops = 0;

    private double lastRawEncoderPos = Double.NaN;
    private int freezeCounter = 0;

    private CommandGamepad gamepad;

    public Turret() {
        turretMotor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.getPositionConstants()
                .withP(kP)
                .withS(kS)
                .withV(kV);
    }

    @Override
    public void periodic() {
        turretMotor.getPositionConstants()
                .withP(kP)
                .withS(kS)
                .withV(kV);

        if (debugLogsEnabled) {
            log("Turret Locked", isTargetLocked);
        }
    }

    public void setGamepad(CommandGamepad gamepad) {
        this.gamepad = gamepad;
    }

    @Override
    public Command getDefaultCommand() {
        return manualTurretControl();
    }

    /**
     * Call this in your LED/indicator code for driver feedback.
     */
    public boolean isTargetLocked() {
        return isTargetLocked;
    }

    public Command trackTarget(Vision vision, Supplier<Alliance> allianceSupplier) {
        return infinite(() -> {
            if (!isZeroed) {
                zeroOffsetDeg = turretMotor.getEncoderPosition().getMagnitude();
                currentTargetDeg = turretMotor.getEncoderPosition().getMagnitude() - zeroOffsetDeg;
                filteredTargetDeg = currentTargetDeg;
                isZeroed = true;
            }

            Alliance currentAlliance = allianceSupplier.get();
            Double tx = vision.getAllianceHiveCenterTx(currentAlliance);

            double currentDeg = turretMotor.getEncoderPosition().getMagnitude() - zeroOffsetDeg;

            if (tx != null) {
                // Apply center trim offset to eliminate left-aiming bias
                double correctedTx = tx + TARGET_OFFSET_DEG;

                // Calculate absolute target position directly
                double rawTargetDeg = currentDeg + correctedTx;

                // Deadband check: update setpoint when offset exceeds deadband threshold
                if (Math.abs(correctedTx) > VISION_DEADBAND_DEG) {
                    // Filter target position directly for immediate acceleration response
                    filteredTargetDeg = (VISION_ALPHA * rawTargetDeg) + ((1.0 - VISION_ALPHA) * filteredTargetDeg);

                    // Apply turret soft limits (-90 to +90 degrees)
                    currentTargetDeg = Math.max(
                            MIN_TURRET_ANGLE_DEG.getMagnitude(),
                            Math.min(MAX_TURRET_ANGLE_DEG.getMagnitude(), filteredTargetDeg)
                    );
                }

                // Check stability around calculated target
                double trackingError = Math.abs(currentDeg - currentTargetDeg);
                if (trackingError <= TOLERANCE_DEGREES) {
                    insideToleranceLoops++;
                } else {
                    insideToleranceLoops = 0;
                }
                isTargetLocked = (insideToleranceLoops >= REQUIRED_STABLE_FRAMES);

                // Command motor to new setpoint immediately
                Angle realTarget = Degrees.of(currentTargetDeg + zeroOffsetDeg);
                turretMotor.setPositionSetpoint(realTarget);
                turretMotor.update();
            } else {
                // Hold last position if target lock is lost
                isTargetLocked = false;
                insideToleranceLoops = 0;

                Angle realTarget = Degrees.of(currentTargetDeg + zeroOffsetDeg);
                turretMotor.setPositionSetpoint(realTarget);
                turretMotor.update();
            }

            checkEncoderHealth();
        }).setEnd(interrupted -> {
            isTargetLocked = false;
            insideToleranceLoops = 0;
            turretMotor.setThrottle(0.0);
        });
    }

    private Command moveTo(Angle targetAngle) {
        return infinite(() -> {
            if (!isZeroed) {
                zeroOffsetDeg = turretMotor.getEncoderPosition().getMagnitude();
                isZeroed = true;
            }

            currentTargetDeg = targetAngle.getMagnitude();

            Angle realTarget = Degrees.of(currentTargetDeg + zeroOffsetDeg);
            turretMotor.setPositionSetpoint(realTarget);
            turretMotor.update();

            checkEncoderHealth();

            double currentDeg = turretMotor.getEncoderPosition().getMagnitude() - zeroOffsetDeg;
            if (debugLogsEnabled) {
                log("Turret Target (deg)", currentTargetDeg);
                log("Turret Current (deg)", currentDeg);
            }
        })
                .until(() -> {
                    if (!isZeroed) return false;

                    double currentDeg = turretMotor.getEncoderPosition().getMagnitude() - zeroOffsetDeg;
                    boolean done = Math.abs(currentDeg - targetAngle.getMagnitude()) <= TOLERANCE_DEGREES;

                    if (done) {
                        turretMotor.setThrottle(0.0);
                    }

                    return done;
                });
    }

    public Command moveToAngle(double targetAngleDeg) {
        double clampedAngle = Math.max(
                MIN_TURRET_ANGLE_DEG.getMagnitude(),
                Math.min(MAX_TURRET_ANGLE_DEG.getMagnitude(), targetAngleDeg)
        );
        return moveTo(Degrees.of(clampedAngle));
    }

    public Command moveToAngle(Angle targetAngle) {
        return moveToAngle(targetAngle.getMagnitude());
    }
    public Command goHome() {
        return moveTo(HOME_ANGLE);
    }

    public Command goLeft() {
        return moveTo(LEFT_ANGLE);
    }

    public Command goRight() {
        return moveTo(RIGHT_ANGLE);
    }

    public NextMotor getTurretMotor() {
        return turretMotor;
    }

    public Command manualTurretControl() {
        return infinite(() -> {
            if (gamepad == null) return;

            if (!isZeroed) {
                zeroOffsetDeg = turretMotor.getEncoderPosition().getMagnitude();
                currentTargetDeg = 0.0;
                isZeroed = true;
            }

            double stickX = gamepad.rightStickX().getValue();

            if (Math.abs(stickX) < 0.05) {
                stickX = 0.0;
            }

            double dt = 0.02;
            currentTargetDeg += stickX * MAX_SPEED_DEG_PER_SEC * dt;

            currentTargetDeg = Math.max(
                    MIN_TURRET_ANGLE_DEG.getMagnitude(),
                    Math.min(MAX_TURRET_ANGLE_DEG.getMagnitude(), currentTargetDeg)
            );

            double currentDeg = turretMotor.getEncoderPosition().getMagnitude() - zeroOffsetDeg;
            double errorDeg = currentTargetDeg - currentDeg;

            if (stickX == 0.0 && Math.abs(errorDeg) <= TOLERANCE_DEGREES) {
                turretMotor.setThrottle(0.0);
            } else {
                Angle realTarget = Degrees.of(currentTargetDeg + zeroOffsetDeg);
                turretMotor.setPositionSetpoint(realTarget);
            }

            turretMotor.update();

            checkEncoderHealth();
        })
                .setStart(() -> {
                    if (isZeroed) {
                        currentTargetDeg = turretMotor.getEncoderPosition().getMagnitude() - zeroOffsetDeg;
                    }
                })
                .setEnd(interrupted -> {
                    turretMotor.setThrottle(0.0);
                });
    }

    private void checkEncoderHealth() {
        double rawPos = turretMotor.getEncoderPosition().getMagnitude();
        if (!Double.isNaN(lastRawEncoderPos)) {
            double delta = Math.abs(rawPos - lastRawEncoderPos);

            if (delta < 0.0001) {
                freezeCounter++;
            } else {
                freezeCounter = 0;
            }
        }

        lastRawEncoderPos = rawPos;
        if (debugLogsEnabled) {
            log("DIAG: Raw Encoder Pos", rawPos);
            log("DIAG: Zero Offset (deg)", zeroOffsetDeg);
            log("DIAG: Encoder Delta", lastRawEncoderPos);
            log("DIAG: Frozen Frame Count", freezeCounter);
            log("DIAG: Encoder Status", freezeCounter > 25 ? "⚠️ ENCODER FROZEN / DISCONNECTED" : "OK");
        }
    }

}