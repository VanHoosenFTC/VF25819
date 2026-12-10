package org.firstinspires.ftc.teamcode.auton;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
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

@NextAutonomous
public class SquareTest extends NextOpMode {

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

    private final Pose start = poseFactory.of(70, 1, 270);
    private final Pose shootFirst = poseFactory.of(70, 24, 270);
    private final Pose gardenPickupStart = poseFactory.of(70, 24, 270);
    private final Pose gardenPickup = poseFactory.of(46, 24, 270);
    private final Pose exitGardenStart = poseFactory.of(46, 24, 270);
    private final Pose exitGarden = poseFactory.of(46, 1, 270);
    private final Pose point4Start = poseFactory.of(46, 1, 270);
    private final Pose point4 = poseFactory.of(70, 1, 270);

    public Path shootFirst() {
        return Paths.line(start, shootFirst).linear(start, shootFirst);
    }

    public Path gardenPickup() {
        return Paths.line(gardenPickupStart, gardenPickup).linear(gardenPickupStart, gardenPickup);
    }

    public Path exitGarden() {
        return Paths.line(exitGardenStart, exitGarden).linear(exitGardenStart, exitGarden);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }
    public SquareTest(@NonNull JoeRobot joeRobot) {
        super(joeRobot);
        this.joeRobot = joeRobot;
        //Telemetry.addBackend(PanelsTelemetry.INSTANCE.getFtcTelemetry());
        Scheduler.reset();
    }

    private Command autoRoutine() {
        return sequential(
                // shoot the pre-load
                follow(follower, shootFirst()),
                waitMs(2000),
                follow(follower, gardenPickup()),
                waitMs(2000),
                follow(follower, exitGarden()),
                waitMs(2000),
                follow(follower, path4()),
                waitMs(2000),
                follow(follower, shootFirst()),
                waitMs(2000),
                follow(follower, gardenPickup()),
                waitMs(2000),
                follow(follower, exitGarden()),
                waitMs(2000),
                follow(follower, path4()),
                waitMs(2000),
                follow(follower, shootFirst()),
                waitMs(2000),
                follow(follower, gardenPickup()),
                waitMs(2000),
                follow(follower, exitGarden()),
                waitMs(2000),
                follow(follower, path4()),
                waitMs(2000)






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