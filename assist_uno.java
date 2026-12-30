package org.firstinspires.ftc.teamcode;

// CAP:FILE version=3
// CAP:PLAY-BEGIN  -- written by the Capture tab's "Export Play" button. Change it there, not by hand.
// title: Ambush Keis
// start: Lined up with down tipped cell
// does: 1. Wait for 10 seconds then shoot at the hive cell which starts tipped down.
// does: 2. Park
// points.leave: 1
// points.pollen: 4
// points.park: 1
// CAP:PLAY-END
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

// Captured with the simulator's Path Capture tool (Capture tab). Runs unmodified on the sim or the real robot.
//
// ======================== KEEPING YOUR OWN CODE ========================
// You can re-open this file in the Capture tab (Load Capture), move or add poses, change speeds, and
// Save again. Saving REBUILDS this file from the captured path. Your own code survives that ONLY here:
//
//  1) STUDENT-CODE blocks -- wrap your code in these two marker lines, almost anywhere in the file:
//         // STUDENT-CODE-BEGIN
//         robot.extractor.deploy();
//         robot.update();
//         // STUDENT-CODE-END
//     WHERE THEY WORK:
//       * inside runOpMode(), between any two statements: during INIT (before waitForStart), right after
//         START (e.g. a preload shot before the first path), INSIDE a path's while-loop (runs every loop
//         while that path drives -- e.g. run the intake on the way), between paths, or at the end;
//       * at class level, outside runOpMode(): your own fields, constants and helper methods.
//     HOW THEY MOVE: a block stays directly after the line it follows now. Moving a pose, changing a
//       speed or adding poses/actions at the end does not change that line. If the line is gone (e.g.
//       you re-captured the path), the block goes to the nearest earlier line that still exists and
//       Save tells you to check it.
//     NOT ALLOWED: inside a generated statement (e.g. in the middle of a pathBuilder() chain), a block
//       inside another block, or a BEGIN without its END (Save refuses until it is fixed).
//  2) CAP:ACTION blocks -- the lines between "// CAP:ACTION seq=N button=X" and "// CAP:ACTION-END seq=N"
//     (made where you pressed A/B/X/Y while capturing) are kept too. No extra markers needed there.
//  3) Kept automatically: import lines you add, and your tuning in the FollowerConstants block.
//
// SPEED and per-pose speeds are set in the Capture tab (Load Capture reads them back from this file).
// Everything else is regenerated. If Save would throw away or reset anything, the Capture tab first
// lists it and lets you Cancel, Save as a new name, or Save anyway.
// DON'T edit, move or delete the "// CAP:..." lines or the numbers in "new Pose(...)" -- move poses
// in the Capture tab instead. Without its CAP: lines this file can't be re-opened there.
//
// Coordinates: inches from the field center, seen from YOUR drivers (red or blue -- the field is the same
// from both sides): +X = their right, +Y = away from them, heading in degrees counter-clockwise from +X
// (90 = facing away from the drivers). On blue, place the robot on the mirror-image spot. TeleOp and
// auto-aim use the same frame, so the pose this auto ends at can be handed straight to TeleOp.
@Autonomous(name = "assist_uno", group = "Captured")
public class assist_uno extends LinearOpMode {

    // Default max power (0..1) for every leg without its own speed. Set it in the Capture tab.
    private static final double SPEED = 1.0;

    @Override
    public void runOpMode() throws InterruptedException {
        Robot robot = new Robot(hardwareMap);
        // STUDENT-CODE-BEGIN   power log
        robot.power.attach(this);   // power log: OpMode name, gamepad 1, START time
        // STUDENT-CODE-END

        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap);
        MecanumDrivetrainSubsystem drivetrain = new MecanumDrivetrainSubsystem(hardwareMap);

        FollowerConstants constants = new FollowerConstants()
                .translationalPIDFCoefficients(new PIDFCoefficients(0.3, 0, 0.03, 0))
                .headingPIDFCoefficients(new PIDFCoefficients(2.0, 0, 0.1, 0))
                .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.02, 0, 0.0005, 0.6, 0))
                .mass(13.0)
                .forwardZeroPowerAcceleration(30)
                .lateralZeroPowerAcceleration(50)
                .centripetalScaling(0.0005)
                .holdPointTranslationalScaling(0.45)
                .holdPointHeadingScaling(0.35);

        Follower follower = new Follower(constants, localizer, drivetrain);

        // CAP:POSE seq=1 kind=init id=6lrz3
        Pose pose1 = new Pose(-64.21, -11.58, Math.toRadians(-0.0));
        // CAP:POSE seq=3 kind=pose id=eunu1
        Pose pose2 = new Pose(-43.09, -13.24, Math.toRadians(31.4));
        // CAP:POSE seq=4 kind=pose id=eb8ph
        Pose pose3 = new Pose(-50.12, -58.21, Math.toRadians(83.5));

        PathChain chain2 = follower.pathBuilder()
                .addPath(new BezierLine(pose1, pose2))
                .setLinearHeadingInterpolation(pose1.getHeading(), pose2.getHeading())
                .addPath(new BezierLine(pose2, pose3))
                .setLinearHeadingInterpolation(pose2.getHeading(), pose3.getHeading())
                .build();

        Pose startPose = pose1;
        // this is the ONLY absolute position source we have (no AprilTags yet) -- it MUST
        // match wherever the robot is physically placed on the field before the match starts.
        follower.setStartingPose(startPose);
        follower.update();   // sync the localizer/PoseTracker once before reading getPose() below
        // Auto-aim: tell Localization the same start pose so AutoAim knows where we are, and aim
        // the turret every loop. (Added because this package has AutoAim.java.)
        robot.localization.setPose(startPose.getX(), startPose.getY(), Math.toDegrees(startPose.getHeading()));
        AutoAim aim = new AutoAim();

        telemetry.addData("Status", "Captured auto ready. Hold the robot on the start position, then press START.");
        telemetry.addData("Declared start (x,y,h)", "(%.1f, %.1f, %.1f deg)", startPose.getX(), startPose.getY(), Math.toDegrees(startPose.getHeading()));
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        follower.update();
        // A real Pinpoint's setPosition() needs a few I2C update cycles to report the
        // declared start pose, so settle the localizer before following. No "drive to
        // start" correction: with no absolute sensor the declared start IS ground truth,
        // and driving to it only chased localizer lag -- causing a spurious lunge + spin.
        for (int i = 0; i < 10 && opModeIsActive(); i++) { follower.update(); sleep(20); }
        Pose actualStart = follower.getPose();
        telemetry.addData("Actual pose at START", "(%.1f, %.1f, %.1f deg)", actualStart.getX(), actualStart.getY(), Math.toDegrees(actualStart.getHeading()));
        telemetry.update();
        aim.aim(robot.localization, robot.turret);   // aim from the start pose before anything else
        robot.update();

        robot.update();
        aim.aim(robot.localization, robot.turret);   // final aim from where we stopped (the servo holds it)
        robot.update();
        // CAP:ACTION seq=2 button=X id=xkao0
        // ── Captured action: Button X pressed here ──
        // TODO: call your subsystem here, e.g. robot.intake.forward(); or robot.intake.reverse();
        // To shoot here, see the lesson "Actions in Autonomous: Make It Shoot".
robot.flywheel.toggle();                                  // flywheel ON (default target RPM)
        for (int i = 0; i < 500 && opModeIsActive(); i++) {       // ~10 s: let it spin up
            follower.update();                                    // hold our spot
            robot.update();                                       // make the flywheel actually spin
            sleep(20);
        }
        robot.intake.forward();
        robot.feeder.feed();                                     // same as holding X
        for (int i = 0; i < 10 && opModeIsActive(); i++) {       // ~5 s: shoot
            follower.update();
            robot.update();
            sleep(20);
        }
        //robot.flywheel.toggle();                                  // flywheel OFF
        robot.feeder.stop();                                     // indexer OFF
        robot.update();
        
        // CAP:ACTION-END seq=2

        follower.followPath(chain2, SPEED, true);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            aim.aim(robot.localization, robot.turret);   // keep the turret on the hive while driving
            robot.update();
            saveForTeleOp(follower);
            telemetry.addData("Phase", "Chain 2");
            telemetryPose(follower, -50.12, -58.21, 83.5);
        }

        drivetrain.breakFollowing();
        robot.intake.off();

        Pose finalPose = follower.getPose();
        saveForTeleOp(follower);
        telemetry.addData("Status", "COMPLETE");
        telemetry.addData("Final pose (x,y,h)", "(%.1f, %.1f, %.1f deg)", finalPose.getX(), finalPose.getY(), Math.toDegrees(finalPose.getHeading()));
        telemetry.update();
    }

    // Hand the robot's position to TeleOp (lesson "Auto -> TeleOp: Keep Your Place"). The SDK's blackboard survives from one OpMode
    // to the next, so TeleOp starts out knowing where auto left the robot. Saved every loop, not just at the
    // end, because the match timer can stop auto partway through a path.
    private void saveForTeleOp(Follower follower) {
        Pose p = follower.getPose();
        blackboard.put("autoPose", new double[] { p.getX(), p.getY(), Math.toDegrees(p.getHeading()) });
    }

    // shared per-loop telemetry: coordinate legend + tracked pose vs the active target + error
    private void telemetryPose(Follower follower, double tx, double ty, double thDeg) {
        Pose p = follower.getPose();
        double hDeg = Math.toDegrees(p.getHeading());
        telemetry.addData("Coords", "inches from field center, +X = your drivers' right, +Y = away from them, heading deg CCW+");
        telemetry.addData("Pinpoint pose (x,y,h)", "(%.1f, %.1f, %.1f)", p.getX(), p.getY(), hDeg);
        telemetry.addData("Target pose  (x,y,h)", "(%.1f, %.1f, %.1f)", tx, ty, thDeg);
        telemetry.addData("Error (dx,dy,dh)", "(%.1f, %.1f, %.1f)", tx - p.getX(), ty - p.getY(), thDeg - hDeg);
        telemetry.addData("Busy", follower.isBusy());
        telemetry.update();
    }
}
