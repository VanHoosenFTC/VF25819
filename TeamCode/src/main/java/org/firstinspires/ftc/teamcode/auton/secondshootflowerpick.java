package org.firstinspires.ftc.teamcode.auton;

import static com.pedropathing.api.Paths.line;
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
@NextAutonomous(group = "Low Side")
public class secondshootflowerpick extends NextOpMode {

    public static final int SHOOT_TIME = 1500;
    public static final int SHOT_ANGLE = 21;
    public static final int PICK_TIME = 2000;
    public static final int PICKER_DOWN_TIME = 100;
    public static final int GARDEN_PICKUP_TIME = 500;

    private JoeRobot joeRobot;

    private Follower follower;

    private Alliance selectedAlliance = Alliance.RED;

    private boolean hasInitializedHardware = false;

    // Flag to capture whether the tip was detected during the race command
    private boolean hiveWasTipped = false;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58, 131.5, 90);
    private final Pose waitTip = poseFactory.of(58, 118, 90);
    private final Pose startgotoflowerStart = poseFactory.of(58, 118, 90);
    private final Pose startgotoflower = poseFactory.of(47, 118, 90);
    private final Pose gotoflowerStart = poseFactory.of(47, 118, 90);
    private final Pose gotoflower = poseFactory.of(47, 127, 90);
    private final Pose shootThe2ndStart = poseFactory.of(47, 127, 90);
    private final Pose shootThe2nd = poseFactory.of(58, 118, 90);
    private final Pose porkStart = poseFactory.of(58, 118, 90);
    private final Pose pork = poseFactory.of(10, 118, 90);

    public Path waitTip() {
        return Paths.line(start, waitTip).linear(start, waitTip);
    }

    public Path startgotoflower() {
        return Paths.line(startgotoflowerStart, startgotoflower).linear(startgotoflowerStart, startgotoflower);
    }

    public Path gotoflower() {
        return Paths.line(gotoflowerStart, gotoflower).linear(gotoflowerStart, gotoflower);
    }

    public Path shootThe2nd() {
        return Paths.line(shootThe2ndStart, shootThe2nd).linear(shootThe2ndStart, shootThe2nd);
    }

    public Path pork() {
        return Paths.line(porkStart, pork).linear(porkStart, pork);
    }

    public secondshootflowerpick(@NonNull JoeRobot joeRobot) {
        super(joeRobot);
        this.joeRobot = joeRobot;
        //Telemetry.addBackend(PanelsTelemetry.INSTANCE.getFtcTelemetry());
        Scheduler.reset();
    }

    private Command autoRoutine() {
        return sequential(
                // 1. Reset state flag and follow path to score location
                instant(() -> hiveWasTipped = false),
                follow(follower, waitTip()),
                joeRobot.warmUp(),

                // 2. Wait up to 14 seconds for vision condition.
                //    If vision succeeds first, update the flag before exiting race.
                race(
                        sequential(
                                waitUntil(() -> joeRobot.getVision().isAllianceHiveTiltedUp(selectedAlliance)),
                                instant(() -> hiveWasTipped = true)
                        ),
                        waitMs(25000)
                ),

                // 3. Check saved flag state instead of re-reading vision sensor
                conditional(
                        () -> hiveWasTipped,
                        sequential(
                                waitMs(750),
                                joeRobot.launch(),
                                waitMs(SHOOT_TIME),
                                joeRobot.stopLauncher(),
                                parallel(
                                    follow(follower, startgotoflower()),
                                    joeRobot.getFlowerPicker().down()
                                ),
                                //waitMs(PICKER_DOWN_TIME),
                                joeRobot.getIntake().forward(),
                                follow(follower, gotoflower()),
                                waitMs(PICK_TIME),
                                parallel(
                                    joeRobot.getIntake().stop(),
                                    joeRobot.warmUp()
                                ),
                                follow(follower, shootThe2nd()),
                                joeRobot.getFlowerPicker().up(),
                                joeRobot.launch(),
                                waitMs(SHOOT_TIME),
                                joeRobot.stopLauncher()
                        ),
                        instant(() -> {}) // Empty fallback command if timeout hit
                ),
                follow(follower, pork())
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