package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * ============================================================================
 *  Drivebase  --  owned by Student A
 * ============================================================================
 *
 *  This subsystem owns the four mecanum drive motors and turns joystick input
 *  into motor power. A mecanum drivetrain can move in any direction AND spin
 *  at the same time.
 *
 *  Driving is a CONTINUOUS command: the OpMode calls driveFieldCentric() every
 *  loop with the latest sticks, and this subsystem applies power immediately.
 *  That is why its update() has nothing left to do.
 * ============================================================================
 */
public class Drivebase implements Subsystem {

    // Overall speed limit. 1.0 = full speed; lower it (e.g. 0.6) for easier control.
    private static final double DRIVE_SPEED_SCALE = 1.0;

    // ---- Brownout protection ----
    // SLEW LIMIT: a wheel's power may change by at most this much per second. 7.5 means 0 -> full takes
    // 0.13 s and full forward -> full reverse takes 0.27 s. The robot can't speed up or reverse faster
    // than its wheels grip anyway, so the driver barely feels it, but the 20-30 A spikes from slamming
    // the stick (or the turn triggers) straight from forward to reverse go away.
    public static double MAX_POWER_CHANGE_PER_SEC = 7.5;
    // LOW-BATTERY GUARD: if the battery stays below LOW_VOLTS for LOW_SECONDS, drive at LIMITED_SCALE
    // power until it has been back above OK_VOLTS for OK_SECONDS. The gap between 9 V and 10 V keeps it
    // from flickering on and off. Below about 7 V the REV hubs reset (a brownout).
    public static double LOW_VOLTS = 9.0;
    public static double LOW_SECONDS = 0.25;
    public static double OK_VOLTS = 10.0;
    public static double OK_SECONDS = 1.0;
    public static double LIMITED_SCALE = 0.70;

    // ---- Heading hold (launches only) ----
    // A hard launch makes the wheels slip, and the robot twists a few degrees with no turn input. Field-centric
    // then mixes in strafe, and a mecanum robot driving at an angle loses up to ~30% of its top speed. Heading
    // hold remembers which way we faced when the stick left center and steers back to it for HOLD_LAUNCH_SECONDS.
    // After that it lets go, so a wall can square the robot up and it stays square. Triggers always win.
    // OFF until a practice log shows it really reduces launch twist: compare a run with it on and one with it off.
    public static boolean HEADING_HOLD_ENABLED = false;
    public static double HOLD_LAUNCH_SECONDS = 0.7;
    public static double HOLD_KP = 0.03;              // turn power per degree off target
    public static double HOLD_KD = 0.003;             // turn power per degree/second of spin (the brake on the P)
    public static double HOLD_MAX_TURN = 0.3;         // never steal more than this from driving
    public static double HOLD_DEADBAND_DEG = 1.5;     // closer than this counts as on target: no correction
    public static double HOLD_SETTLE_DEG_PER_SEC = 10; // don't hold if the robot was already spinning when the launch began
    // BRAKE: at zero power the motors resist turning instead of coasting, so the robot stops sooner and
    // is harder to shove. Applied the first time TeleOp drives, so autos keep Pedro's own setting.
    public static boolean BRAKE_ENABLED = true;

    // The four drive motors. Names MUST match the Driver Hub configuration.
    private final DcMotor frontLeft;
    private final DcMotor frontRight;
    private final DcMotor backLeft;
    private final DcMotor backRight;

    private final VoltageSensor battery;                 // null if this robot reports no battery voltage
    private final ElapsedTime clock = new ElapsedTime();
    private final double[] lastPower = new double[4];   // FL FR BL BR, what each wheel got last loop
    private double lastLoopTime = 0, lastVoltsTime = -1, volts = Double.NaN, lowestVolts = Double.NaN;
    private double lowSince = -1, okSince = -1;
    private boolean limited = false;
    private int limitCount = 0;
    private boolean teleOpSetupDone = false;
    private double holdTargetDeg = Double.NaN;          // NaN = not holding
    private double launchTime = -1;                     // when the stick left center; -1 = stick is centered
    private double lastHeadingDeg = Double.NaN, lastHeadingTime = 0, turnRateDegPerSec = 0;

    public Drivebase(HardwareMap hardwareMap) {
        // ===============================================
        // RobotConfig : Device Names
        // Do not remove this comment
        // A later lesson moves these device-name strings (and the motor
        // directions below) into one shared RobotConfig class
        // ===============================================
        frontLeft  = hardwareMap.get(DcMotor.class, "front_left_motor");
        frontRight = hardwareMap.get(DcMotor.class, "front_right_motor");
        backLeft   = hardwareMap.get(DcMotor.class, "back_left_motor");
        backRight  = hardwareMap.get(DcMotor.class, "back_right_motor");

        // The left side is mounted as a mirror image of the right, so reverse it.
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        // Every REV hub measures the battery; any one of them will do.
        java.util.List<VoltageSensor> sensors = hardwareMap.getAll(VoltageSensor.class);
        battery = sensors.isEmpty() ? null : sensors.get(0);
    }

    /*
     * driveFieldCentric()  --  the main TeleOp drive method. Called every loop with the current
     * gamepad and the robot's heading (radians, from Localization). It reads the sticks, mixes
     * them into four wheel powers, and applies them immediately.
     *
     * Drivebase : Loop
     */
    public void driveFieldCentric(Gamepad gamepad, double headingRadians) {
        if (!teleOpSetupDone) {
            DcMotor.ZeroPowerBehavior zp = BRAKE_ENABLED ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
            frontLeft.setZeroPowerBehavior(zp);
            frontRight.setZeroPowerBehavior(zp);
            backLeft.setZeroPowerBehavior(zp);
            backRight.setZeroPowerBehavior(zp);
            teleOpSetupDone = true;
        }
        // Read the driver's intent. Pushing the left stick UP gives a NEGATIVE y, so flip it
        // so that "stick up" = "drive forward" = positive.
        double drive  = -gamepad.left_stick_y;   // forward / backward
        double strafe =  gamepad.left_stick_x;   // left / right (sideways)
        double turn   =  gamepad.right_trigger - gamepad.left_trigger;   // spin (+ = clockwise)
        turn = headingHold(turn, headingRadians, Math.hypot(drive, strafe));

        double forward = drive;
        double right   = strafe;

        // FIELD-CENTRIC: rotate the driver's request by the negative of the robot's heading so
        // "away from the driver" always means the same direction, no matter which way we face.
        double cos = Math.cos(-headingRadians);
        double sin = Math.sin(-headingRadians);
        right   = strafe * cos - drive * sin;
        forward = strafe * sin + drive * cos;

        // MECANUM MIX: each wheel is forward +/- strafe +/- turn, then normalized so no power
        // exceeds 1.0 (dividing them all by the largest keeps the ratios -- and the direction).
        double fl = forward + right + turn;
        double fr = forward - right - turn;
        double bl = forward - right + turn;
        double br = forward + right - turn;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                                            Math.max(Math.abs(bl), Math.abs(br))));
        double scale = DRIVE_SPEED_SCALE * batteryGuardScale() / max;
        setWheelPowers(fl * scale, fr * scale, bl * scale, br * scale);
    }

    /*
     * Heading hold. Returns the turn power to use: the driver's own while a trigger is pressed, a correction
     * back to the saved heading during a launch, and 0 the rest of the time. Heading is counter-clockwise positive;
     * the returned turn is clockwise positive (like the triggers), hence the minus sign at the end.
     */
    private double headingHold(double driverTurn, double headingRadians, double stick) {
        double now = clock.seconds();
        double headingDeg = Math.toDegrees(headingRadians);
        double dt = now - lastHeadingTime;
        if (Double.isNaN(lastHeadingDeg) || dt > 0.25) {
            turnRateDegPerSec = 0;                       // first loop, or a long pause: start fresh
            holdTargetDeg = Double.NaN;
        } else if (dt > 0) {
            double step = wrapDegrees(headingDeg - lastHeadingDeg);
            if (Math.abs(step) > 30) {
                holdTargetDeg = Double.NaN;              // heading was reset (HOME), not a real turn
                turnRateDegPerSec = 0;
            } else {
                turnRateDegPerSec = step / dt;
            }
        }
        lastHeadingDeg = headingDeg;
        lastHeadingTime = now;

        boolean newLaunch = false;
        if (stick < 0.1) launchTime = -1;
        else if (launchTime < 0) { launchTime = now; newLaunch = true; }

        if (!HEADING_HOLD_ENABLED || Math.abs(driverTurn) > 0.05) {
            holdTargetDeg = Double.NaN;                  // the driver is turning: hands off
            return driverTurn;
        }
        if (newLaunch && Math.abs(turnRateDegPerSec) <= HOLD_SETTLE_DEG_PER_SEC) holdTargetDeg = headingDeg;
        if (launchTime < 0 || now - launchTime > HOLD_LAUNCH_SECONDS) holdTargetDeg = Double.NaN;   // launch over: let go
        if (Double.isNaN(holdTargetDeg)) return 0;
        double error = wrapDegrees(holdTargetDeg - headingDeg);
        if (Math.abs(error) < HOLD_DEADBAND_DEG) return 0;
        double ccw = HOLD_KP * error - HOLD_KD * turnRateDegPerSec;
        ccw = Math.max(-HOLD_MAX_TURN, Math.min(HOLD_MAX_TURN, ccw));
        return -ccw;
    }

    private static double wrapDegrees(double deg) { return Math.IEEEremainder(deg, 360.0); }

    /** Forget the saved heading (call after a HOME reset); the next launch saves a new one. */
    public void releaseHeadingHold() { holdTargetDeg = Double.NaN; }

    /** One telemetry line: what heading hold is doing. */
    public String headingHoldStatus() {
        if (!HEADING_HOLD_ENABLED) return "off";
        if (Double.isNaN(holdTargetDeg)) return "ready";
        return String.format("holding %.0f deg (off by %.1f)", holdTargetDeg, wrapDegrees(holdTargetDeg - lastHeadingDeg));
    }

    // Slew limit: move each wheel's power toward its target by at most MAX_POWER_CHANGE_PER_SEC x (time since last loop).
    private void setWheelPowers(double fl, double fr, double bl, double br) {
        double now = clock.seconds();
        double dt = Math.min(0.1, now - lastLoopTime);   // a long pause (INIT, a stall) is not a free jump
        lastLoopTime = now;
        double step = MAX_POWER_CHANGE_PER_SEC * dt;
        double[] target = { fl, fr, bl, br };
        for (int i = 0; i < 4; i++) {
            double change = Math.max(-step, Math.min(step, target[i] - lastPower[i]));
            lastPower[i] += change;
        }
        frontLeft.setPower(lastPower[0]);
        frontRight.setPower(lastPower[1]);
        backLeft.setPower(lastPower[2]);
        backRight.setPower(lastPower[3]);
        PowerLogger.setDrive(lastPower[0], lastPower[1], lastPower[2], lastPower[3]);
    }

    // Low-battery guard: read the battery 10 times a second (each read is a trip to the hub) and decide
    // whether the drive should be limited. Returns the power multiplier: 1.0 normally, LIMITED_SCALE when low.
    private double batteryGuardScale() {
        double now = clock.seconds();
        if (battery != null && now - lastVoltsTime >= 0.1) {
            lastVoltsTime = now;
            volts = battery.getVoltage();
            if (Double.isNaN(lowestVolts) || volts < lowestVolts) lowestVolts = volts;
            if (!limited) {
                if (volts < LOW_VOLTS) {
                    if (lowSince < 0) lowSince = now;
                    if (now - lowSince >= LOW_SECONDS) { limited = true; limitCount++; okSince = -1; }
                } else {
                    lowSince = -1;
                }
            } else {
                if (volts > OK_VOLTS) {
                    if (okSince < 0) okSince = now;
                    if (now - okSince >= OK_SECONDS) { limited = false; lowSince = -1; }
                } else {
                    okSince = -1;
                }
            }
        }
        double scale = limited ? LIMITED_SCALE : 1.0;
        PowerLogger.setDriveScale(scale, limited);
        return scale;
    }

    /** True while the low-battery guard is limiting the drive. */
    public boolean isDriveLimited() { return limited; }
    /** How many times the guard has kicked in since this Drivebase was built (this match). */
    public int getLimitCount() { return limitCount; }
    /** Latest battery reading (V), and the lowest seen this match. NaN if there's no voltage sensor. */
    public double getBatteryVolts() { return volts; }
    public double getLowestBatteryVolts() { return lowestVolts; }

    /** One line for the TOP of telemetry: loud while limited, a quiet count afterwards, nothing if it never happened. */
    public String batteryGuardMessage() {
        if (limited) {
            return String.format("!! LOW BATTERY %.1fV - DRIVE LIMITED TO %d%% !!", volts, Math.round(LIMITED_SCALE * 100));
        }
        if (limitCount > 0) {
            return String.format("Battery dips this match: %d (lowest %.1fV)", limitCount, lowestVolts);
        }
        return null;
    }

    /** Stop all four drive motors. */
    public void stop() {
        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
        java.util.Arrays.fill(lastPower, 0.0);
        PowerLogger.setDrive(0, 0, 0, 0);
    }

    /**
     * Each wheel motor's encoder speed in ticks/second (FL, FR, BL, BR), forward = positive.
     * Free with bulk caching: one hub read per loop covers every encoder. NaN if a motor can't report speed.
     */
    public void getWheelTicksPerSecond(double[] out) {
        out[0] = velocity(frontLeft);
        out[1] = velocity(frontRight);
        out[2] = velocity(backLeft);
        out[3] = velocity(backRight);
    }

    private static double velocity(DcMotor m) {
        return m instanceof DcMotorEx ? ((DcMotorEx) m).getVelocity() : Double.NaN;
    }

    /*
     * update()
     * Driving is commanded every loop by driveFieldCentric(), so there is no leftover slice of
     * work here. We still provide the method because the Subsystem contract requires it.
     */
    @Override
    public void update() {
        // Nothing to advance -- drive is applied immediately when commanded.
    }
}
