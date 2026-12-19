package org.firstinspires.ftc.teamcode.auton;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.telemetry.PanelsTelemetry;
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
public class ShootOneAndPark extends NextOpMode {

    private Alliance selectedAlliance = Alliance.RED;

    private boolean hasInitializedHardware = false;
    private Follower follower;

    //New Pose and Paths from visulazier go here
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose path1 = poseFactory.of(56, 13, 270);
    private final Pose point2 = poseFactory.of(11.5195, 94.0241, 270);
    private final Pose point2Control1 = poseFactory.of(18, 40, 270);

    public Path goToShoot() {
        return line(start, path1).linear(start,path1);
    }

    public Path path2() {
        return curve(path1, point2Control1, point2).linear(path1,point2);
    }

    //New Pose and Paths from visulazier go above here

    private final JoeRobot joeRobot;

    public ShootOneAndPark(JoeRobot joeRobot) {
        super(joeRobot);
        this.joeRobot = joeRobot;
        this.joeRobot.init().schedule();
        //Telemetry.addBackend(PanelsTelemetry.INSTANCE.getFtcTelemetry());
        Scheduler.reset();
    }

    private Command autoRoutine() {
        return sequential(
                instant(() -> {}),
                // this is where we create our auton sequence
                follow(follower, goToShoot()),
                joeRobot.launch(),
                waitMs(3000),
                joeRobot.stopLauncher(),
                follow(follower, path2())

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
