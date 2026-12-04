package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import androidx.annotation.NonNull;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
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

import dev.nextftc.hardware.RobotController;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import dev.nextftc.robot.drive.DriveCommands;
import dev.nextftc.robot.triggers.CommandGamepad;
@Configurable
public class JoeRobot implements NextRobot {

    private  Follower follower;
    private Alliance alliance;

    private boolean wasAimed = false;

//    private final Vision vision = new Vision();
    private final TransferFlywheel transferFlywheel = new TransferFlywheel();
    private final LauncherFlywheel launcherFlywheel = new LauncherFlywheel();
    private final Light light = new Light();
    public FlowerPicker getFlowerPicker() {
        return flowerPicker;
    }

    private final FlowerPicker flowerPicker = new FlowerPicker();

    private final Turret turret = new Turret();

    private final Drivetrain drivetrain = new Drivetrain();

    private final Flipper flipper = new Flipper();
    private final Vision vision = new Vision();

    public Intake getIntake() {
        return intake;
    }

    private final Intake intake = new Intake();

    public Vision getVision() {
        return vision;
    }

    public Flipper getFlipper() {
        return flipper;
    }

    private static long intakeStopTipe = 200;

    private static long intakeLoadTime = 200;
    private static long fireTime = 1200;

    public JoeRobot(){}

    public void updateAimIndicator() {
        boolean isAimed = (alliance != null) && vision.isAimedAtAllianceHiveCenter(alliance, 3.0);

        if (isAimed != wasAimed) {
            wasAimed = isAimed;
            if (isAimed) {
                light.setColor(Light.GREEN).schedule();
            } else {
                light.setColor(alliance == Alliance.BLUE ? Light.BLUE : Light.RED).schedule();
            }
        }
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

    public void setAlliance(Alliance alliance){
        this.alliance = alliance;
    }

    public Alliance getAlliance(){
        return alliance;
    }

    public Follower getFollower() {
        if (follower == null) {
            follower = Constants.create(RobotController.hardwareMap());
        }

        return follower;
    }

    public void startDrive(Gamepad gamepad1) {
        DriveCommands.mecanumDrive(
                drivetrain.frontLeft,
                drivetrain.frontRight,
                drivetrain.backLeft,
                drivetrain.backRight,
                gamepad1
        ).schedule();
    }

    public void startTurret(CommandGamepad gamepad2) {
        getTurret().setGamepad(gamepad2);
        getTurret().getDefaultCommand().schedule();
    }

    public Command init(){
        return parallel(
                flowerPicker.up(),
                sequential(
                        flipper.close(),
                        flipper.open(),
                        flipper.close()
                ),
                sequential(
                        light.setColor(Light.RED),
                        waitMs(200),
                        light.setColor(Light.ORANGE),
                        waitMs(200),
                        light.setColor(Light.YELLOW),
                        waitMs(200),
                        light.setColor(Light.GREEN),
                        waitMs(200),
                        light.setColor(Light.BLUE),
                        waitMs(200),
                        light.setColor(Light.RED)
                )
        );
    }

    public Command launch() {
        return sequential(
                parallel(
                    launcherFlywheel.shoot(),
                    transferFlywheel.shoot()
                ),// Keep flywheel spinning
                waitUntil(launcherFlywheel::isAtVelocity),
                flipper.open(),
                waitMs(intakeLoadTime),
                parallel(
                    intake.idle()
                )
        );
    }

    public Command reverseLaunch(){
        return sequential(
                flipper.open(),
                waitMs(200),
                transferFlywheel.reverse(),
                launcherFlywheel.reverse(),
                intake.reverse()

        );
    }


    public Command stopLauncher(){
        return sequential(
                transferFlywheel.stopLauncher(),
                launcherFlywheel.stopLauncher(),
                flipper.close(),
                intake.stop()
        );
    }
    /**
     * Auto-tracks the alliance Hive centerline while pre-spinning the launcher flywheel.
     * The flipper stays closed until launch() is triggered.
     */
    public Command trackAndWarmup() {
        return parallel(
                turret.trackTarget(vision, this::getAlliance),
                transferFlywheel.shoot(),
                launcherFlywheel.shoot()
        );
    }



    @NonNull
    @Override
    public Set<Mechanism> getMechanisms() {
        return Set.of(transferFlywheel,drivetrain, flipper, turret, vision, intake, flowerPicker, light, launcherFlywheel);
    }

}