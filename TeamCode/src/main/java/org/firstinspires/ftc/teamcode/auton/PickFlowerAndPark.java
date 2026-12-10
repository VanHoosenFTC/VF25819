package org.firstinspires.ftc.teamcode.auton;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.JoeRobot;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

@NextAutonomous
public class PickFlowerAndPark extends NextOpMode {

    private boolean isRedAlliance = true;
    private Follower follower;

    //New Pose and Paths from visulazier go here
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59, 8, 270);
    private final Pose shootFirst = poseFactory.of(59, 20, 270);
    private final Pose moveToFlowerStart = poseFactory.of(59, 20, 270);
    private final Pose moveToFlower = poseFactory.of(27, 34, 180);
    private final Pose pickUpOne = poseFactory.of(5, 34, 180);
    private final Pose backUpOneStart = poseFactory.of(5, 34, 180);
    private final Pose backUpOne = poseFactory.of(11, 34, 180);
    private final Pose pickUpTwoStart = poseFactory.of(11, 34, 180);
    private final Pose pickUpTwo = poseFactory.of(5, 34, 180);
    private final Pose backUpTwoStart = poseFactory.of(5, 34, 180);
    private final Pose backUpTwo = poseFactory.of(11, 34, 180);
    private final Pose moveToShootSecondStart = poseFactory.of(11, 34, 180);
    private final Pose moveToShootSecond = poseFactory.of(35, 120, 90);
    private final Pose moveToShootSecondControl1 = poseFactory.of(6, 104, 100);
    private final Pose moveToParkStart = poseFactory.of(35, 120, 90);
    private final Pose moveToPark = poseFactory.of(-1, 118, 90);

    public Path shootFirst() {
        return Paths.line(start, shootFirst).linear(start, shootFirst);
    }

    public Path moveToFlower() {
        return Paths.line(moveToFlowerStart, moveToFlower).linear(moveToFlowerStart, moveToFlower);
    }

    public Path pickUpOne() {
        return Paths.line(moveToFlower, pickUpOne).tangent();
    }

    public Path backUpOne() {
        return Paths.line(backUpOneStart, backUpOne).linear(backUpOneStart, backUpOne);
    }

    public Path pickUpTwo() {
        return Paths.line(pickUpTwoStart, pickUpTwo).linear(pickUpTwoStart, pickUpTwo);
    }

    public Path backUpTwo() {
        return Paths.line(backUpTwoStart, backUpTwo).linear(backUpTwoStart, backUpTwo);
    }

    public Path moveToShootSecond() {
        return Paths.curve(moveToShootSecondStart, moveToShootSecondControl1, moveToShootSecond).linear(moveToShootSecondStart, moveToShootSecond);
    }

    public Path moveToPark() {
        return Paths.line(moveToParkStart, moveToPark).linear(moveToParkStart, moveToPark);
    }
    //New Pose and Paths from visulazier go above here

    private final JoeRobot joeRobot;

    public PickFlowerAndPark(JoeRobot joeRobot) {
        super(joeRobot);
        this.joeRobot = joeRobot;
        this.joeRobot.init().schedule();
        //Telemetry.addBackend(PanelsTelemetry.INSTANCE.getFtcTelemetry());
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        Scheduler.reset();
    }

    private Command autoRoutine() {
        return sequential(
                // this is where we create our auton sequence
                follow(follower, shootFirst()),
                joeRobot.launch(),
                waitMs(3000),
                joeRobot.stopLauncher(),
                follow(follower, moveToFlower()),
                joeRobot.getFlowerPicker().down(),
                joeRobot.getIntake().forward(),
                follow(follower, pickUpOne()),
                waitMs(1000),
                follow(follower, backUpOne()),
                follow(follower, pickUpTwo()),
                waitMs(1000),
                follow(follower, backUpTwo()),
                joeRobot.getFlowerPicker().up(),
                joeRobot.getIntake().stop(),
                follow(follower, moveToShootSecond()),
                joeRobot.launch(),
                waitMs(3000),
                joeRobot.stopLauncher(),
                follow(follower, moveToPark())

        );
    }

    @Override
    public void disabledPeriodic() {
        telemetry.addData("Selected Alliance is", isRedAlliance ? "red": "blue");
        telemetry.addData("Start coordinates", start.x() + ", " + start.y() + ", " + Math.toDegrees(start.heading()));

    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    // from the example code at the end of the autonomous page
    @Override
    public void periodic() {
        follower.update();
        Scheduler.execute();
        // add your other methods needed in the loop here
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());

        // We will add these two, but you can use the many other follower methods aswell in your own code!
        telemetry.addData("Path completion", follower.completion());
        telemetry.addData("Distance remaining in path", follower.remainingDistance());
        telemetry.update();
    }
}
