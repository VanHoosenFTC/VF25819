package org.firstinspires.ftc.teamcode.auton;

import static com.pedropathing.ivy.Scheduler.schedule;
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
import org.firstinspires.ftc.teamcode.mechanisms.LauncherFlywheel;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

@NextAutonomous
public class PartyTrick extends NextOpMode {

    public static final int SHOOT_TIME = 2200;
    public static final int SHOT_ANGLE = 20;
    public static final int PICK_TIME = 2000;
    public static final int PICKER_DOWN_TIME = 600;
    private JoeRobot joeRobot;

    private Follower follower;

    private Alliance selectedAlliance = Alliance.RED;

    private boolean hasInitializedHardware = false;

    // Flag to capture whether the tip was detected during the race command
    private boolean hiveWasTipped = false;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(9, 14, 270);
    private final Pose pickUpGarden = poseFactory.of(9, 8, 270);
    private final Pose gardenBackupStart = poseFactory.of(9, 8, 270);
    private final Pose gardenBackup = poseFactory.of(20, 13, 230);
    private final Pose gardenPickUp2Start = poseFactory.of(20, 13, 230);
    private final Pose gardenPickUp2 = poseFactory.of(-2, -4, 180);
    private final Pose gardenPickUp2Control1 = poseFactory.of(20, -3, 0);
    private final Pose checkTipStart = poseFactory.of(-3, -4, 180);
    private final Pose checkTip = poseFactory.of(30, 25, 180);

    public Path pickUpGarden() {
        return Paths.line(start, pickUpGarden).linear(start, pickUpGarden);
    }

    public Path gardenBackup() {
        return Paths.line(gardenBackupStart, gardenBackup).linear(gardenBackupStart, gardenBackup);
    }

    public Path gardenPickUp2() {
        return Paths.curve(gardenPickUp2Start, gardenPickUp2Control1, gardenPickUp2).linear(gardenPickUp2Start, gardenPickUp2);
    }

    public Path checkTip() {
        return Paths.line(checkTipStart, checkTip).linear(checkTipStart, checkTip);
    }
    public PartyTrick(@NonNull JoeRobot joeRobot) {
        super(joeRobot);
        this.joeRobot = joeRobot;
        //Telemetry.addBackend(PanelsTelemetry.INSTANCE.getFtcTelemetry());
        Scheduler.reset();
    }

    private Command autoRoutine() {
        return sequential(
                // 1. Reset state flag and follow path to score location
                instant(() -> hiveWasTipped = false),
                parallel(
                    joeRobot.getTurret().moveToAngle(52),
                    joeRobot.getLauncherFlywheel().setTargetRPM(2500)
                ),
                joeRobot.launch(),
                waitMs(SHOOT_TIME),
                parallel(
                    joeRobot.getTurret().moveToAngle(0),
                    joeRobot.stopLauncher(),
                    joeRobot.getLauncherFlywheel().setTargetRPM(LauncherFlywheel.targetShortRPM)
                ),
                joeRobot.getIntake().forward(),
                follow(follower, pickUpGarden()),
                waitMs(500),
                follow(follower, gardenBackup()),
                follow(follower, gardenPickUp2()),
                waitMs(500),
                follow(follower, checkTip()),
                joeRobot.getIntake().stop()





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
            follower.update();
            joeRobot.init().schedule();
            hasInitializedHardware = true;
        }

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