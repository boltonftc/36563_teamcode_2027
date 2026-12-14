package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/*
 * Feeder -- the second stage of the ball path: a goBILDA motor with a roller that lifts stored pollen
 * up toward the Indexer. It runs TOGETHER with the Indexer: hold X and both feed.
 *
 * Driver Hub configuration: a goBILDA 5202/3/4 series motor named  feeder_motor
 */
public class Feeder implements Subsystem {

    private static final double FEED_POWER = -1.0;   // full speed while feeding
    private static final double STOP_POWER = 0.0;   // power when NOT feeding (try -0.2 to hold pollen back)

    private final DcMotor motor;      // null if this robot has no feeder motor
    private boolean feeding = false;  // does the driver WANT it feeding?

    public Feeder(HardwareMap hardwareMap) {
        DcMotor found = null;
        try {
            found = hardwareMap.get(DcMotor.class, "feeder_motor");
        } catch (IllegalArgumentException e) {
            found = null;                  // not configured: run without a feeder
        }
        motor = found;
        if (motor != null) {
            motor.setDirection(DcMotor.Direction.FORWARD);                  // REVERSE if it pushes pollen down
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);    // stop right away at zero power
            motor.setPower(STOP_POWER);    // start stopped
        }
    }

    /** Start feeding. Only changes the flag -- update() moves the motor. */
    public void feed() { feeding = true; }

    /** Stop feeding. */
    public void stop() { feeding = false; }

    /** True while feeding -- for telemetry. */
    public boolean isFeeding() { return feeding; }

    @Override
    public void update() {
        if (motor == null) {
            return;                                  // no feeder on this robot
        }
        motor.setPower(feeding ? FEED_POWER : STOP_POWER);
    }
}