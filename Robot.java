package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;

/*
 * ============================================================================
 *  Robot  --  the container that owns every subsystem
 * ============================================================================
 *
 *  Instead of every OpMode building the drive, intake, and shooter separately,
 *  we build them ONCE here. An OpMode just writes:
 *
 *        Robot robot = new Robot(hardwareMap);
 *
 *  ...and instantly has the whole robot. TeleOp and Autonomous share the exact
 *  same subsystems, so a mechanism a student writes works everywhere.
 *
 *  THE SCHEDULER LIVES HERE. Robot holds a List of every Subsystem. Its
 *  update() walks that list and calls update() on each one. The main loop
 *  calls robot.update() once per cycle, so every mechanism advances its own
 *  state by one small slice -- on ONE thread, no multithreading required.
 * ============================================================================
 */
public class Robot {

    // The subsystems. `public` so an OpMode can call e.g. robot.drive.driveFieldCentric(...).
    // `final` means once built in the constructor, the reference never changes.
    public final Drivebase drive;


    // ===============================================
    // Intake : Field
    // Do not remove this comment
    // A later lesson builds the Intake subsystem here
    // ===============================================
    public final Intake intake;
    //turret : Field
    public final Turret turret;
        // ===============================================
    // Indexer : Field
    // Do not remove this comment
    // A later lesson builds the Indexer subsystem here
    // ===============================================
   // public final Indexer indexer;
    public final Feeder feeder;
    // ===============================================
    // Flywheel : Field
    // Do not remove this comment
    // A later lesson builds the Flywheel subsystem here
    // ===============================================
    public final Flywheel flywheel;

    // with the other subsystem fields:
    public final Extractor extractor;

    
    // ===============================================
    // Hood : Field
    // Do not remove this comment
    // A later lesson builds the Hood subsystem here
    // ===============================================
   // public final Hood hood;

    // ===============================================
    // Localization : Field
    // Do not remove this comment
    // A later lesson adds the Localization subsystem here
    // ===============================================
    public final Localization localization;

    // Battery current + voltage logger (Floodgate + hub currents). Telemetry + CSV on the robot; off in the sim.
    public final PowerLogger power;

    // The scheduler's to-do list: every subsystem that needs update() called each loop.
    private final List<Subsystem> subsystems = new ArrayList<>();

    /*
     * CONSTRUCTOR -- runs once when you write `new Robot(hardwareMap)`. It builds every
     * subsystem (handing each the hardwareMap so it can find its motors/servos) and adds
     * them all to the scheduler list. hardwareMap is the robot's "phone book": ask it for a
     * device by name (the same name shown in the Driver Hub configuration) and it hands back
     * that motor, servo, or sensor.
     */
    public Robot(HardwareMap hardwareMap) {
        // BULK CACHING (AUTO): each hub sends ALL its motor encoders, digital and analog inputs in ONE
        // reply, and the SDK reuses that reply until something is read twice. Without it, every
        // getVelocity()/getCurrentPosition()/analog read is its own ~2-3 ms trip to the hub.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive = new Drivebase(hardwareMap);
        subsystems.add(drive);

        // ===============================================
        // Intake : Setup
        // Do not remove this comment
        // Add your Intake construction below
        // ===============================================
        intake = new Intake(hardwareMap);
        subsystems.add(intake);
            // with the other subsystem fields:
         // in the constructor, with the other subsystems:
            turret = new Turret(hardwareMap);
            subsystems.add(turret);


    // in the constructor, with the other subsystems:
    extractor = new Extractor(hardwareMap);
    subsystems.add(extractor);
        
        // ===============================================
        // Indexer : Setup
        // Do not remove this comment
        // Add your Indexer construction below
        // ===============================================
        feeder = new Feeder(hardwareMap);
        subsystems.add(feeder);

        // ===============================================
        // Flywheel : Setup
        // Do not remove this comment
        // Add your Flywheel construction below
        // ===============================================
        flywheel = new Flywheel(hardwareMap);
        subsystems.add(flywheel);

        // ===============================================
        // Hood : Setup
        // Do not remove this comment
        // Add your Hood construction below
        // ===============================================
       // hood = new Hood(hardwareMap);
       // subsystems.add(hood);

        // ===============================================
        // Localization : Setup
        // Do not remove this comment
        // A later lesson wires up the Localization subsystem here
        // ===============================================
        localization = new Localization(hardwareMap);
        subsystems.add(localization);

        power = new PowerLogger(hardwareMap);
    }

    /*
     * update()  --  THE SCHEDULER. Call this ONCE at the top of every loop. It gives every
     * subsystem a turn to do its small slice of work. Because each update() returns quickly
     * (no waiting), all mechanisms make progress "at the same time" on one thread.
     */
    public void update() {
        for (Subsystem subsystem : subsystems) {
            subsystem.update();
        }
        power.update(this);
    }
}
