package org.firstinspires.ftc.teamcode;

import com.pedropathing.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

// Pedro Pathing Drivetrain adapter for a standard mecanum chassis. Works unchanged on the
// sim and the real robot -- it only ever calls the standard DcMotor.setPower() interface.
// Autonomous uses THIS (closed-loop path following); TeleOp drives the same four motors
// directly from gamepad sticks. Motor names must match your hardware configuration:
// front_left_motor, front_right_motor, back_left_motor, back_right_motor.
public class MecanumDrivetrainSubsystem extends Drivetrain {

    private final DcMotor leftFront, rightFront, leftBack, rightBack;
    private volatile double xVel = 0, yVel = 0;

    // ===================== DEBUG (kyle-debug branch only) =====================
    // Catches the "Busy : true but zero drive power" hang: reports, ONCE each, the first NaN that
    // reaches the drivetrain and the first long run of all-zero wheel powers while Pedro is busy,
    // with Pedro's own debug dump. Output goes to the sim console (System.out).
    public static Follower debugFollower;   // the auto sets this right after it builds its Follower
    private static boolean nanReported = false, zeroReported = false;
    private static int zeroLoops = 0;
    /** Call once per OpMode, right after building the Follower (also re-arms the one-time reports). */
    public static void attachDebug(Follower f) { debugFollower = f; nanReported = false; zeroReported = false; zeroLoops = 0; }
    private static boolean bad(double d) { return Double.isNaN(d) || Double.isInfinite(d); }
    private static boolean bad(Vector v) { return v != null && (bad(v.getXComponent()) || bad(v.getYComponent())); }
    private static String v(Vector v) { return v == null ? "null" : "(" + v.getXComponent() + ", " + v.getYComponent() + ")"; }
    private String dump(Vector corrective, Vector heading, Vector pathing, double robotHeading) {
        StringBuilder s = new StringBuilder();
        s.append(" | corrective=").append(v(corrective)).append(" heading=").append(v(heading)).append(" drive=").append(v(pathing))
         .append(" robotHeading=").append(robotHeading).append(" maxPower=").append(getMaxPowerScaling());
        if (debugFollower != null) {
            try {
                s.append(" | busy=").append(debugFollower.isBusy()).append(" path#=").append(debugFollower.getCurrentPathNumber())
                 .append(" t=").append(debugFollower.getCurrentTValue()).append(" pose=").append(debugFollower.getPose())
                 .append(" vel=").append(v(debugFollower.getVelocity()));
                for (String part : debugFollower.debug()) s.append("\n   ").append(String.valueOf(part).replace('\n', ' '));
            } catch (Throwable t) { s.append(" | (debug dump failed: ").append(t).append(")"); }
        }
        return s.toString();
    }
    // =========================================================================

    public MecanumDrivetrainSubsystem(HardwareMap hardwareMap) {
        leftFront  = hardwareMap.get(DcMotor.class, "front_left_motor");
        rightFront = hardwareMap.get(DcMotor.class, "front_right_motor");
        leftBack   = hardwareMap.get(DcMotor.class, "back_left_motor");
        rightBack  = hardwareMap.get(DcMotor.class, "back_right_motor");

        // Left-side motors are mounted mirror-image, so reverse them (same as TeleOp).
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
    }

    // Pedro sums three control vectors (field-frame) into a movement command; we rotate that
    // into robot-frame forward/strafe/turn using the current heading, then mix into wheel powers.
    @Override
    public double[] calculateDrive(Vector corrective, Vector heading, Vector pathing, double robotHeading) {
        if (!nanReported && (bad(corrective) || bad(heading) || bad(pathing) || bad(robotHeading))) {
            nanReported = true;
            System.out.println("DEBUG_NAN first NaN/Infinity into the drivetrain (it becomes 0 power)" + dump(corrective, heading, pathing, robotHeading));
        }
        double[] out = calculateDriveInner(corrective, heading, pathing, robotHeading);
        boolean allZero = true;
        for (double p : out) if (!Double.isNaN(p) && Math.abs(p) >= 1e-9) allZero = false;   // NaN counts as zero: safe() turns it into 0
        zeroLoops = (allZero && debugFollower != null && debugFollower.isBusy()) ? zeroLoops + 1 : 0;
        if (zeroLoops == 50 && !zeroReported) {
            zeroReported = true;
            System.out.println("DEBUG_ZERO 50 loops of zero (or NaN) wheel power while Pedro is busy" + dump(corrective, heading, pathing, robotHeading));
        }
        return out;
    }

    private double[] calculateDriveInner(Vector corrective, Vector heading, Vector pathing, double robotHeading) {
        double fieldX = 0, fieldY = 0, turn = 0;
        if (corrective != null) { fieldX += corrective.getXComponent(); fieldY += corrective.getYComponent(); }
        if (pathing != null)    { fieldX += pathing.getXComponent();    fieldY += pathing.getYComponent(); }

        double cos = Math.cos(robotHeading);
        double sin = Math.sin(robotHeading);

        if (heading != null) {
            // Pedro's heading vector points along the robot's heading with magnitude = PID
            // output; project onto the forward unit vector to recover the signed value.
            double pidOutput = heading.getXComponent() * cos + heading.getYComponent() * sin;
            turn = -pidOutput;   // our mecanum mix uses turn>0 = CW; Pedro's positive = CCW
        }

        // Project the field-frame vector onto the robot's forward/right axes. This is the standard
        // real-robot FTC/Pedro convention: forward=(cos,sin), right=(sin,-cos). The same math runs
        // unchanged on a real robot -- the sim's driveBody strafe sign was fixed to match reality,
        // so this no longer needs the inverted sign it briefly carried.
        double forward     = fieldX * cos + fieldY * sin;
        double strafeRight = fieldX * sin - fieldY * cos;

        double fl = forward + strafeRight + turn;
        double fr = forward - strafeRight - turn;
        double bl = forward - strafeRight + turn;
        double br = forward + strafeRight - turn;

        double maxPow = Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br)));
        if (maxPow > 1.0) { fl /= maxPow; fr /= maxPow; bl /= maxPow; br /= maxPow; }

        double scale = getMaxPowerScaling();
        return new double[] { fl * scale, fr * scale, bl * scale, br * scale };
    }

    @Override
    public void runDrive(double[] drivePowers) {
        if (drivePowers == null || drivePowers.length < 4) return;
        leftFront.setPower(safe(drivePowers[0]));
        rightFront.setPower(safe(drivePowers[1]));
        leftBack.setPower(safe(drivePowers[2]));
        rightBack.setPower(safe(drivePowers[3]));
    }

    private double safe(double p) { return Double.isNaN(p) || Double.isInfinite(p) ? 0.0 : p; }

    @Override
    public void breakFollowing() {
        leftFront.setPower(0); rightFront.setPower(0); leftBack.setPower(0); rightBack.setPower(0);
    }

    @Override public void updateConstants() { /* constants don't change at runtime */ }
    @Override public void startTeleopDrive() { breakFollowing(); }
    @Override public void startTeleopDrive(boolean brakeMode) { startTeleopDrive(); }
    @Override public double xVelocity() { return xVel; }
    @Override public double yVelocity() { return yVel; }
    @Override public void setXVelocity(double v) { this.xVel = v; }
    @Override public void setYVelocity(double v) { this.yVel = v; }
    @Override public double getVoltage() { return 12.0; }

    @Override
    public String debugString() {
        return "MecanumDrivetrainSubsystem[FL=" + leftFront.getPower() + " FR=" + rightFront.getPower()
                + " BL=" + leftBack.getPower() + " BR=" + rightBack.getPower() + "]";
    }

    // -- Simulator path visualization (optional, silent no-op on a real robot) --

    /** Register the Follower so the simulator can draw its planned path. */
    public static void registerForVisualization(HardwareMap hardwareMap, Follower follower) {
        try {
            Class<?> registryClass = Class.forName("sim.FollowerRegistry");
            java.lang.reflect.Method method = registryClass.getMethod("register", int.class, Follower.class);
            int robotIdx = (int) hardwareMap.getClass().getMethod("getRobotIndex").invoke(hardwareMap);
            method.invoke(null, robotIdx, follower);
        } catch (Throwable ignored) {
            // Not running in the simulator -- visualization unavailable.
        }
    }

    /** Stop drawing the path (call during OpMode cleanup). */
    public static void unregisterVisualization(HardwareMap hardwareMap) {
        try {
            Class<?> registryClass = Class.forName("sim.FollowerRegistry");
            java.lang.reflect.Method method = registryClass.getMethod("unregister", int.class);
            int robotIdx = (int) hardwareMap.getClass().getMethod("getRobotIndex").invoke(hardwareMap);
            method.invoke(null, robotIdx);
        } catch (Throwable ignored) {
            // Not running in the simulator -- nothing to clean up.
        }
    }
}
