package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import androidx.annotation.NonNull;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.data.Alliance;
import org.firstinspires.ftc.teamcode.mechanisms.LauncherFlywheel;
import org.firstinspires.ftc.teamcode.mechanisms.Light;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Flipper;
import org.firstinspires.ftc.teamcode.mechanisms.FlowerPicker;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.TransferFlywheel;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.mechanisms.Vision;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Set;

import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.v2.pedro.PedroMechanism;

@Configurable
public class JoeRobot implements NextRobot {

    // Configurable TeleOp drive settings
    public static boolean driveLockEnabled = true;
    public static double driveSpeed = 1.0;
    public static double driveDeadband = 0.10;
    public static boolean adaptiveRPMEnabled = false;

    // Pedro owns and updates the follower
    private final PedroMechanism pedro =
            new PedroMechanism(Constants::create);

    private Alliance alliance;

    private final TransferFlywheel transferFlywheel =
            new TransferFlywheel();

    private final LauncherFlywheel launcherFlywheel =
            new LauncherFlywheel();

    private final Light light = new Light();

    private final FlowerPicker flowerPicker =
            new FlowerPicker();

    private final Turret turret = new Turret();

    private final Drivetrain drivetrain = new Drivetrain();

    private final Flipper flipper = new Flipper();

    private final Vision vision = new Vision();

    private final Intake intake = new Intake();

    private static long intakeStopTipe = 200;
    private static long intakeLoadTime = 200;
    private static long fireTime = 1200;

    public JoeRobot() {}

    public FlowerPicker getFlowerPicker() {
        return flowerPicker;
    }

    public Intake getIntake() {
        return intake;
    }

    public Vision getVision() {
        return vision;
    }

    public Flipper getFlipper() {
        return flipper;
    }

    public void updateAimIndicator() {
        if (alliance == null) {
            return;
        }

        boolean isAimed = vision.isAimedAtAllianceHiveCenter(
                alliance, 3.0
        );

        light.setColor(
                isAimed
                        ? Light.GREEN
                        : alliance == Alliance.BLUE
                          ? Light.BLUE
                          : Light.RED
        ).schedule();
    }

    public TransferFlywheel getTransferFlywheel() {
        return transferFlywheel;
    }

    public LauncherFlywheel getLauncherFlywheel() {
        return launcherFlywheel;
    }

    public Turret getTurret() {
        return turret;
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    // Preserve compatibility with existing autonomous classes
    public Follower getFollower() {
        return pedro.follower();
    }

    public PedroMechanism getPedro() {
        return pedro;
    }

    /**
     * Starts Pedro-based manual driving with optional
     * automatic position and heading locking.
     */
    public void startDrive(Gamepad gamepad1) {

        Follower follower = getFollower();

        // Release any hold or path left over from autonomous
        follower.manual(0, 0, 0);

        pedro.infinite(() -> {

            double forward =
                    applyDriveDeadband(-gamepad1.left_stick_y);

            double strafe =
                    applyDriveDeadband(-gamepad1.left_stick_x);

            double turn =
                    applyDriveDeadband(-gamepad1.right_stick_x);

            forward *= driveSpeed;
            strafe *= driveSpeed;
            turn *= driveSpeed;

            if (driveLockEnabled) {

                // Automatically hold position when sticks
                // are released and robot is stationary
                ManualDrive.driveOrHold(
                        follower,
                        forward,
                        strafe,
                        turn
                );

            } else {

                // Standard Pedro manual driving
                follower.manual(
                        forward,
                        strafe,
                        turn
                );
            }

        }).schedule();
    }

    private static double applyDriveDeadband(double value) {
        return Math.abs(value) <= driveDeadband
                ? 0.0
                : value;
    }

    public void startTurret(CommandGamepad gamepad2) {
        getTurret().setGamepad(gamepad2);
        getTurret().getDefaultCommand().schedule();
    }

    public Command init() {
        return parallel(
                instant(() -> {
                    adaptiveRPMEnabled = false;
                    launcherFlywheel.resetTargetRPM();
                }),
                flowerPicker.up(),
                sequential(
                        flipper.close(),
                        flipper.open(),
                        flipper.close()
                )
        );
    }

    public Command launch() {
        return sequential(
                parallel(
                        launcherFlywheel.shoot(),
                        transferFlywheel.shoot()
                ),
                // Keep flywheel spinning
                waitUntil(launcherFlywheel::isAtVelocity),
                flipper.open(),
                waitMs(intakeLoadTime),
                parallel(
                        intake.idle()
                )
        );
    }

    public Command reverseLaunch() {
        return sequential(
                flipper.open(),
                waitMs(200),
                transferFlywheel.reverse(),
                launcherFlywheel.reverse(),
                intake.reverse()
        );
    }

    public Command stopLauncher() {
        return sequential(
                transferFlywheel.stopLauncher(),
                launcherFlywheel.stopLauncher(),
                flipper.close(),
                intake.stop()
        );
    }

    /**
     * Auto-tracks the alliance Hive centerline while
     * pre-spinning the launcher flywheel.
     * The flipper stays closed until launch() is triggered.
     */
    public Command trackAndWarmup() {
        return parallel(
                turret.trackTarget(
                        vision,
                        this::getAlliance
                ),
                transferFlywheel.shoot(),
                launcherFlywheel.shoot()
        );
    }

    public Command warmUp() {
        return parallel(
                transferFlywheel.shoot(),
                launcherFlywheel.shoot()
        );
    }

    public void updateAdaptiveRPM() {
        if (adaptiveRPMEnabled) {
            launcherFlywheel.setAdaptiveRPM(vision.getProposedRPM());
        }

        launcherFlywheel.setAdaptiveRPMEnabled(adaptiveRPMEnabled);
    }

    public void resetAdaptiveRPM() {
        adaptiveRPMEnabled = false;
        launcherFlywheel.setAdaptiveRPMEnabled(false);
    }


    @NonNull
    @Override
    public Set<Mechanism> getMechanisms() {
        return Set.of(
                pedro,
                transferFlywheel,
                drivetrain,
                flipper,
                turret,
                vision,
                intake,
                flowerPicker,
                light,
                launcherFlywheel
        );
    }
}