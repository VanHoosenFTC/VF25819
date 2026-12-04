package org.firstinspires.ftc.teamcode.mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.data.Config;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

@Configurable
public class Flipper implements Mechanism {
    public static double OPEN_POS = 0.75;
    public static double CLOSE_POS = 0.50;

    private final NextServo servo = new NextServo(RobotController.expansionHub(), Config.flipper);

    public Flipper() {
    }

    public Command open() {
        return instant(() -> servo.setPosition(OPEN_POS));
    }

    public Command close() {
        return instant(() -> servo.setPosition(CLOSE_POS));
    }
}