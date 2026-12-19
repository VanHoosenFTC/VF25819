package org.firstinspires.ftc.teamcode.auton;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import androidx.annotation.NonNull;

import com.bylazar.telemetry.PanelsTelemetry;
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

import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

@NextAutonomous(group = "High Side")
public class ExtraSpecial extends NextOpMode {

    public static final int SHOOT_TIME = 2200;
    public static final int SHOT_ANGLE = 21;
    public static final int PICK_TIME = 2000;
    public static final int PICKER_DOWN_TIME = 600;
    private JoeRobot joeRobot;

    private Follower follower;

    private Alliance selectedAlliance = Alliance.RED;

    private boolean hasInitializedHardware = false;

    // Flag to capture whether the tip was detected during the race command
    private boolean hiveDidNotTip = false;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose shootFirst = poseFactory.of(56, 21, 270);
    private final Pose moveToFlowerOneStart = poseFactory.of(56, 21, 270);
    private final Pose moveToFlowerOne = poseFactory.of(23, 35, 180);
    private final Pose pickUpFlowerOneStart = poseFactory.of(23, 35, 180);
    private final Pose pickUpFlowerOne = poseFactory.of(1, 35, 180);
    private final Pose exitFlowerOnesStart = poseFactory.of(1, 35, 180);
    private final Pose exitFlowerOnes = poseFactory.of(43, 21, 270);
    private final Pose shootSecondStart = poseFactory.of(43, 21, 270);
    private final Pose shootSecond = poseFactory.of(25, 120, 90);
    private final Pose shootSecondControl1 = poseFactory.of(0, 95, 0);
    private final Pose pickUpFlowerTwoStart = poseFactory.of(25, 120, 90);
    private final Pose pickUpFlowerTwo = poseFactory.of(25, 128.5, 90);
    private final Pose shootThirdStart = poseFactory.of(25, 128, 90);
    private final Pose shootThird = poseFactory.of(25, 120, 90);
    private final Pose parkStart = poseFactory.of(25, 118, 90);
    private final Pose park = poseFactory.of(13, 96, 90);

    private final Pose parkend = poseFactory.of(-10, 93, 90);

    public Path shootFirst() {
        return Paths.line(start, shootFirst).linear(start, shootFirst);
    }

    public Path moveToFlowerOne() {
        return Paths.line(moveToFlowerOneStart, moveToFlowerOne).linear(moveToFlowerOneStart, moveToFlowerOne);
    }

    public Path pickUpFlowerOne() {
        return Paths.line(pickUpFlowerOneStart, pickUpFlowerOne).linear(pickUpFlowerOneStart, pickUpFlowerOne);
    }

    public Path exitFlowerOne() {
        return Paths.line(exitFlowerOnesStart, exitFlowerOnes).linear(exitFlowerOnesStart, exitFlowerOnes);
    }

    public Path shootSecond() {
        return Paths.curve(shootSecondStart, shootSecondControl1, shootSecond).linear(shootSecondStart, shootSecond);
    }

    public Path pickUpFlowerTwo() {
        return Paths.line(pickUpFlowerTwoStart, pickUpFlowerTwo).linear(pickUpFlowerTwoStart, pickUpFlowerTwo);
    }

    public Path shootThird() {
        return Paths.line(shootThirdStart, shootThird).linear(shootThirdStart, shootThird);
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }

    public Path parkend() {
        return Paths.line(park, parkend).linear(park, parkend);
    }
    public ExtraSpecial(@NonNull JoeRobot joeRobot) {
        super(joeRobot);
        this.joeRobot = joeRobot;
        //Telemetry.addBackend(PanelsTelemetry.INSTANCE.getFtcTelemetry());
        Scheduler.reset();
    }

    private Command autoRoutine() {
        return sequential(
                instant(() -> hiveDidNotTip = false),
                follow(follower, shootFirst()),
                joeRobot.launch(),
                waitMs(SHOOT_TIME),
                joeRobot.stopLauncher(),
                follow(follower, moveToFlowerOne()),
                joeRobot.getFlowerPicker().down(),
                waitMs(PICKER_DOWN_TIME),
                joeRobot.getIntake().forward(),
                follow(follower, pickUpFlowerOne()),
                waitMs(PICK_TIME),
                follow(follower, exitFlowerOne()),
                parallel(
                        joeRobot.getIntake().stop(),
                        joeRobot.getFlowerPicker().up(),
                        joeRobot.getTurret().moveToAngle(SHOT_ANGLE)
                ),
                conditional(
                        () -> joeRobot.getVision().isAllianceHiveTiltedUp(selectedAlliance),
                        sequential(
                                joeRobot.launch(),
                                waitMs(SHOOT_TIME),
                                joeRobot.stopLauncher(),
                                instant(() -> {hiveDidNotTip = true;})
                        ),
                        instant(() -> {})
                ),
                joeRobot.getTurret().moveToAngle(-SHOT_ANGLE),
                follow(follower, shootSecond()),
                conditional(
                        () -> hiveDidNotTip,
                        instant(() -> {}),
                        sequential(
                                joeRobot.launch(),
                                waitMs(SHOOT_TIME),
                                joeRobot.stopLauncher(),
                                instant(() -> {hiveDidNotTip = true;})
                        )
                ),
                joeRobot.getFlowerPicker().down(),
                waitMs(PICKER_DOWN_TIME),
                joeRobot.getIntake().forward(),
                follow(follower, pickUpFlowerTwo()),
                waitMs(PICK_TIME),
                follow(follower, shootThird()),
                parallel(
                        joeRobot.getIntake().stop(),
                        joeRobot.getFlowerPicker().up(),
                        joeRobot.getTurret().moveToAngle(-SHOT_ANGLE)
                ),
                // add if the launcher fires too quickly
                // waitMs(500),
                joeRobot.launch(),
                waitMs(SHOOT_TIME),
                joeRobot.stopLauncher(),
                follow(follower, park()),
                follow(follower, parkend())




//                // 2. Wait up to 14 seconds for vision condition.
//                //    If vision succeeds first, update the flag before exiting race.
//                race(
//                        sequential(
//                                waitUntil(() -> joeRobot.getVision().isAllianceHiveTiltedUp(selectedAlliance)),
//                                instant(() -> hiveWasTipped = true)
//                        ),
//                        waitMs(14000)
//                ),
//
//                // 3. Check saved flag state instead of re-reading vision sensor
//                conditional(
//                        () -> hiveWasTipped,
//                        sequential(
//                                waitMs(1000),
//                                joeRobot.launch(),
//                                waitMs(3000),
//                                joeRobot.stopLauncher(),
//                                follow(follower, startgotoflower()),
//                                joeRobot.getFlowerPicker().down(),
//                                waitMs(2000),
//                                joeRobot.getIntake().forward(),
//                                follow(follower, gotoflower()),
//                                waitMs(2000),
//                                joeRobot.getIntake().stop(),
//                                follow(follower, shootThe2nd()),
//                                joeRobot.getFlowerPicker().up(),
//                                joeRobot.launch(),
//                                waitMs(3000),
//                                joeRobot.stopLauncher()
//                        ),
//                        instant(() -> {}) // Empty fallback command if timeout hit
//                ),
//                follow(follower, pork())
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