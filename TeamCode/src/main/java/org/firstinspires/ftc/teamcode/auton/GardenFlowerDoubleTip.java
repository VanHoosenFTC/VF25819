package org.firstinspires.ftc.teamcode.auton;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import androidx.annotation.NonNull;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.JoeRobot;
import org.firstinspires.ftc.teamcode.data.Alliance;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.security.spec.PSSParameterSpec;

import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.telemetry.Telemetry;

@NextAutonomous(group = "High Side")
public class GardenFlowerDoubleTip extends NextOpMode {

    public static final int SHOOT_TIME = 1500;
    public static final int SHOT_ANGLE = 21;
    public static final int PICK_TIME = 2000;
    public static final int PICKER_DOWN_TIME = 600;
    public static final int GARDEN_PICKUP_TIME = 500;
    private JoeRobot joeRobot;

    private Follower follower;

    private Alliance selectedAlliance = Alliance.RED;

    private boolean hasInitializedHardware = false;

    // Flag to capture whether the tip was detected during the race command
    private boolean hiveWasTipped = false;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(32, 7, 270);
    private final Pose shootFirst = poseFactory.of(32, 15, 240);
    private final Pose gardenPickupStart = poseFactory.of(32, 15, 240);
    private final Pose gardenPickup = poseFactory.of(-7, -6, 180);
    private final Pose gardenBackup = poseFactory.of(-6, -6, 180);
    private final Pose gardenPickupControl1 = poseFactory.of(25, -4, 0);
    private final Pose shootSecondStart = poseFactory.of(-7, -6, 180);
    private final Pose shootSecond = poseFactory.of(32, 15, 240);;
    private final Pose goToFlowerStart = poseFactory.of(32, 15, 240);;
    private final Pose goToFlower = poseFactory.of(13, 36, 180);
    private final Pose pickUpFlowerStart = poseFactory.of(13, 36, 180);
    private final Pose pickUpFlower = poseFactory.of(-5, 36, 180);
    private final Pose exitFlowerStart = poseFactory.of(-5, 36, 180);
    private final Pose exitFlower = poseFactory.of(5, 36, 180);
    private final Pose shootThirdStart = poseFactory.of(5, 36, 180);
    private final Pose shootThird = poseFactory.of(32, 15, 240);;
    private final Pose parkStart = poseFactory.of(32, 15, 240);;
    private final Pose park = poseFactory.of(1, 93, 270);
    private final Pose parkControl1 = poseFactory.of(13, 40, 0);

    public Path shootFirst() {
        return Paths.line(start, shootFirst).linear(start, shootFirst).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }

    public Path gardenPickup() {
        return Paths.curve(gardenPickupStart, gardenPickupControl1, gardenPickup).linear(gardenPickupStart, gardenPickup).with(Constants.foresightConfig.maxPathSpeed.at(0.4));
    }

    public Path gardenBackup() {
        return Paths.line(gardenPickup, gardenBackup).linear(gardenPickup, gardenBackup).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }

    public Path gardenPickup2() {
        return Paths.line(gardenBackup, gardenPickup).linear(gardenBackup, gardenPickup).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }
    public Path shootSecond() {
        return Paths.line(shootSecondStart, shootSecond).linear(shootSecondStart, shootSecond);
    }

    public Path goToFlower() {
        return Paths.line(goToFlowerStart, goToFlower).linear(goToFlowerStart, goToFlower);
    }

    public Path pickUpFlower() {
        return Paths.line(pickUpFlowerStart, pickUpFlower).linear(pickUpFlowerStart, pickUpFlower);
    }

    public Path exitFlower() {
        return Paths.line(exitFlowerStart, exitFlower).linear(exitFlowerStart, exitFlower);
    }

    public Path shootThird() {
        return Paths.line(shootThirdStart, shootThird).linear(shootThirdStart, shootThird);
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
    }

    public GardenFlowerDoubleTip(@NonNull JoeRobot joeRobot) {
        super(joeRobot);
        this.joeRobot = joeRobot;
        //Telemetry.addBackend(PanelsTelemetry.INSTANCE.getFtcTelemetry());
        Scheduler.reset();
    }

    private Command autoRoutine() {
        return sequential(
                parallel(
                        instant(() -> hiveWasTipped = false),
                        joeRobot.warmUp()
                ),
                follow(follower, shootFirst()),
                joeRobot.launch(),
                waitMs(SHOOT_TIME),
                joeRobot.stopLauncher(),
                joeRobot.getIntake().forward(),
                follow(follower, gardenPickup()),
                waitMs(GARDEN_PICKUP_TIME),
                follow(follower, gardenBackup()),
                follow(follower, gardenPickup2()),
                waitMs(GARDEN_PICKUP_TIME),
                parallel(
                        joeRobot.getIntake().stop(),
                        joeRobot.warmUp()
                ),
                follow(follower, shootSecond()),
                race(
                        sequential(
                                waitUntil(() -> joeRobot.getVision().isAllianceHiveTiltedUp(selectedAlliance)),
                                instant(() -> hiveWasTipped = true)
                        ),
                        waitMs(15000)
                ),

                // 3. Check saved flag state instead of re-reading vision sensor
                conditional(
                        () -> hiveWasTipped,
                        sequential(
                            joeRobot.launch(),
                            waitMs(SHOOT_TIME),
                            joeRobot.stopLauncher(),
                            follow(follower, goToFlower()),
                            parallel(
                                joeRobot.getFlowerPicker().down(),
                                joeRobot.getIntake().forward()
                            ),
                            waitMs(PICKER_DOWN_TIME),
                            follow(follower,pickUpFlower()),
                            waitMs(PICK_TIME),
                            follow(follower, exitFlower()),
                            parallel(
                                    joeRobot.getIntake().stop(),
                                    joeRobot.getFlowerPicker().up(),
                                    joeRobot.warmUp()
                            ),
                            follow(follower,shootThird()),
                            joeRobot.launch(),
                            waitMs(SHOOT_TIME),
                            joeRobot.stopLauncher()
                        ),
                        instant(() -> {})
                ),
                follow(follower,park())

        );
    }

    @Override
    public void disabledPeriodic() {
        if (!hasInitializedHardware) {
            follower = Constants.create(hardwareMap);
            follower.setPose(start);
            joeRobot.init().schedule();
            hasInitializedHardware = true;
        }
        follower.update();

        if (gamepad1.x) {
            selectedAlliance = Alliance.BLUE;
        } else if (gamepad1.b) {
            selectedAlliance = Alliance.RED;
        }

        joeRobot.setAlliance(selectedAlliance);
        joeRobot.updateAimIndicator();

        Telemetry.log("ALLIANCE SETTING", selectedAlliance == Alliance.BLUE ? "🔵 BLUE ALLIANCE" : "🔴 RED ALLIANCE");
        Telemetry.log("Press GP1 X for BLUE | Press GP1 B for RED", "");
        Telemetry.log("X", follower.pose().x());
        Telemetry.log("Y", follower.pose().y());
        Telemetry.log("Heading", Math.toDegrees(follower.pose().heading()));
        Telemetry.log("Follower Mode", follower.mode());
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void periodic() {
        follower.update();
        Scheduler.execute();

        Telemetry.log("X", follower.pose().x());
        Telemetry.log("Y", follower.pose().y());
        Telemetry.log("Heading", Math.toDegrees(follower.pose().heading()));
        Telemetry.log("Follower Mode", follower.mode());

        Telemetry.log("Path completion", follower.completion());
        Telemetry.log("Distance remaining in path", follower.remainingDistance());
        Telemetry.log("hive is tilted up?", joeRobot.getVision().isAllianceHiveTiltedUp(selectedAlliance));
    }

}