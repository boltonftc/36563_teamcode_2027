package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/*
 * ============================================================================
 *  PowerLogger v3  --  battery current/voltage + driver inputs + robot state (CSV)
 * ============================================================================
 *
 *  Every loop: the goBILDA Floodgate current-sense analog input, gamepad 1, the commanded drive /
 *  intake / feeder / flywheel values, flywheel RPM, the robot's pose and Pinpoint speed, and each drive
 *  wheel's encoder speed (wheel vs. ground speed shows wheel slip). A few times a second:
 *  each REV hub's own input current and the battery voltage. Shown on telemetry and written to
 *  /sdcard/FIRST/power_logs/power_<date>_<time>.csv on the Control Hub.
 *
 *  Use:   Robot robot = new Robot(hardwareMap);
 *         robot.power.attach(this);          // OpMode name, gamepad 1, and the START time
 *  Autos can label legs with PowerLogger.mark("Chain 3").
 *
 *  Robot turns on bulk caching, so the wheel encoders and the Floodgate come from one bulk read per hub.
 *  Everything else is a value the code already has (no extra hub reads), so the added cost is
 *  formatting ~200 bytes per row. Hub currents and battery voltage are separate hub round trips,
 *  so only ONE of them is read per slow tick (~15 reads/s total). The file is buffered and flushed
 *  every 0.5 s, so a brownout loses at most ~0.5 s. The simulator models the hubs, battery and
 *  Floodgate too, so this logs there as well (to SIM_LOG_DIR, since a sim has no /sdcard).
 *
 *  Pull the files:  adb connect 192.168.43.1:5555   then   adb pull /sdcard/FIRST/power_logs
 *  (or GET LOGS in the simulator: Robot (USB) for the real robot, Simulator for sim runs).
 * ============================================================================
 */
public class PowerLogger {

    // ---- settings ----
    public static boolean ENABLED = true;                      // master switch for the CSV file
    public static String FLOODGATE_NAME = "floodgate_current"; // Analog Input name in the robot configuration
    public static double FLOODGATE_OFFSET_V = 0.0;             // volts at 0 A        (calibrate)
    public static double FLOODGATE_AMPS_PER_V = 24.24;         // 80 A / 3.3 V nominal (calibrate)
    public static long SLOW_READ_MS = 66;                       // one slow channel per tick -> each ~5 Hz
    public static long FLUSH_MS = 500;
    public static long MAX_FILE_BYTES = 20L * 1024 * 1024;     // stop writing a file past 20 MB
    public static int KEEP_FILES = 30;                          // delete older logs beyond this many
    public static final String LOG_DIR = "/sdcard/FIRST/power_logs";
    public static final String SIM_LOG_DIR = "/files/power_logs";   // the simulator's disk (no /sdcard there)
    public static final String VERSION = "PowerLogger v3";
    // Drive wheel encoder -> wheel surface speed. goBILDA 5203 312 RPM = 537.7 ticks per motor turn.
    // WHEEL_TURNS_PER_MOTOR_TURN: 1.0 direct drive; 1.5 for a 24T motor pulley driving a 16T wheel pulley.
    public static double DRIVE_TICKS_PER_MOTOR_REV = 537.7;
    public static double WHEEL_TURNS_PER_MOTOR_TURN = 1.5;   // 24T motor pulley -> 16T wheel pulley (312 RPM motors, 468 RPM wheels)
    public static double WHEEL_DIAMETER_IN = 104.0 / 25.4;

    // ---- values other code hands us (cheap static hand-offs, no hub reads) ----
    private static final double[] driveCmd = new double[4];    // FL FR BL BR as last commanded
    private static String phase = "";

    /** Drivebase (TeleOp) and MecanumDrivetrainSubsystem (Pedro autos) report the powers they command. */
    public static void setDrive(double fl, double fr, double bl, double br) {
        driveCmd[0] = fl; driveCmd[1] = fr; driveCmd[2] = bl; driveCmd[3] = br;
    }

    /** Label what the robot is doing (e.g. "Chain 3", "shoot"); written to the phase column. */
    public static void mark(String label) {
        phase = label == null ? "" : label.replace(',', ';');
    }

    // Low-battery guard state from Drivebase (blank columns until a guard reports in).
    private static double driveScale = Double.NaN;
    private static boolean driveLimited = false;

    /** Drivebase's low-battery guard reports the drive power multiplier (1.0 or less) and whether it is limiting. */
    public static void setDriveScale(double scale, boolean limited) {
        driveScale = scale;
        driveLimited = limited;
    }

    private static PowerLogger last;                            // previous run's logger, closed on the next run

    private final List<LynxModule> hubs;
    private final AnalogInput floodgate;
    private final VoltageSensor battery;
    private final double[] hubAmps;
    private final double[] wheelTps = new double[4];
    private double floodgateV = Double.NaN, floodgateA = Double.NaN, batteryV = Double.NaN;

    private LinearOpMode opMode;
    private String opModeName;
    private BufferedWriter out;
    private boolean opened;
    private String fileName = "";
    private long bytes, rows;
    private int slowIndex;
    private long startNs, lastNs, lastSlowMs, lastFlushMs, opStartNs;
    private String status;
    private final StringBuilder row = new StringBuilder(320);

    public PowerLogger(HardwareMap hardwareMap) {
        if (last != null) last.close();
        last = this;
        phase = "init";   // becomes "run" at START unless the OpMode marks its own phases
        driveScale = Double.NaN;
        driveLimited = false;
        Arrays.fill(driveCmd, 0.0);

        hubs = new ArrayList<>();
        // Control Hub (parent) first so the columns are always CH, then Expansion Hub
        for (LynxModule h : hardwareMap.getAll(LynxModule.class)) if (h.isParent()) hubs.add(h);
        for (LynxModule h : hardwareMap.getAll(LynxModule.class)) if (!h.isParent()) hubs.add(h);
        hubAmps = new double[hubs.size()];
        Arrays.fill(hubAmps, Double.NaN);

        AnalogInput fg = null;
        try { fg = hardwareMap.get(AnalogInput.class, FLOODGATE_NAME); } catch (Exception e) { /* not configured */ }
        floodgate = fg;

        List<VoltageSensor> vs = hardwareMap.getAll(VoltageSensor.class);
        battery = vs.isEmpty() ? null : vs.get(0);

        opModeName = callerOpModeName();
        startNs = lastNs = System.nanoTime();
        if (hubs.isEmpty()) status = "off (no REV hubs found)";
        else if (!ENABLED)  status = "off (PowerLogger.ENABLED = false)";
        else                status = "starting";
    }

    /** Call right after `new Robot(hardwareMap)`: gives the log the OpMode name, gamepad 1 and the START time. */
    public void attach(LinearOpMode op) {
        opMode = op;
        if (op != null && !op.getClass().getSimpleName().isEmpty()) opModeName = op.getClass().getSimpleName();
    }

    private void openFile() {
        opened = true;
        try {
            File dir = new File(LOG_DIR);
            dir.mkdirs();
            if (!dir.isDirectory()) { dir = new File(SIM_LOG_DIR); dir.mkdirs(); }   // simulator
            pruneOldFiles(dir);
            Date now = new Date();
            fileName = "power_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(now) + ".csv";
            out = new BufferedWriter(new FileWriter(new File(dir, fileName)), 1 << 16);
            write("# " + VERSION + " opmode=" + opModeName
                    + " start=" + new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss", Locale.US).format(now)
                    + " epoch_ms=" + now.getTime()
                    + " floodgate=" + (floodgate != null) + " amps_per_v=" + FLOODGATE_AMPS_PER_V + " offset_v=" + FLOODGATE_OFFSET_V
                    + " ticks_per_motor_rev=" + DRIVE_TICKS_PER_MOTOR_REV + " wheel_per_motor=" + WHEEL_TURNS_PER_MOTOR_TURN
                    + " wheel_dia_in=" + num(new StringBuilder(), WHEEL_DIAMETER_IN, 3) + "\n");
            StringBuilder h = new StringBuilder("t_s,op_t,dt_ms,floodgate_v,floodgate_a");
            for (int i = 0; i < hubs.size(); i++) h.append(',').append(hubColumn(i)).append("_a");
            h.append(",hub_sum_a,battery_v,slow_read")
             .append(",g1_lx,g1_ly,g1_rx,g1_ry,g1_lt,g1_rt,g1_btn")
             .append(",cmd_fl,cmd_fr,cmd_bl,cmd_br,intake,feeder,fly_on,fly_target,fly_cmd,fly_rpm")
             .append(",x,y,heading,vx,vy,omega,whl_fl,whl_fr,whl_bl,whl_br,drive_scale,drive_limited,phase\n");
            write(h.toString());
            status = "logging " + fileName;
        } catch (Exception e) {
            out = null;
            status = "off (could not open file: " + e.getMessage() + ")";
        }
    }

    private String hubColumn(int i) {
        return hubs.get(i).isParent() ? "control_hub" : "expansion_hub" + (i > 1 ? String.valueOf(i) : "");
    }

    /** Call once per loop (Robot.update() does this). */
    public void update(Robot robot) {
        if (hubs.isEmpty()) return;
        try {
            if (ENABLED && !opened) openFile();
            long now = System.nanoTime();
            double dtMs = (now - lastNs) / 1e6;
            lastNs = now;
            long nowMs = now / 1_000_000L;
            if (opStartNs == 0 && opMode != null && opMode.isStarted()) {
                opStartNs = now;
                if (phase.equals("init")) phase = "run";
            }

            if (floodgate != null) {
                floodgateV = floodgate.getVoltage();
                floodgateA = (floodgateV - FLOODGATE_OFFSET_V) * FLOODGATE_AMPS_PER_V;
            }

            // one slow read per tick, rotating: hub 0, hub 1, ..., battery voltage
            String slow = "";
            if (nowMs - lastSlowMs >= SLOW_READ_MS) {
                lastSlowMs = nowMs;
                int channels = hubs.size() + (battery != null ? 1 : 0);
                int c = slowIndex++ % channels;
                if (c < hubs.size()) { hubAmps[c] = hubs.get(c).getCurrent(CurrentUnit.AMPS); slow = hubColumn(c); }
                else                 { batteryV = battery.getVoltage(); slow = "battery"; }
            }

            if (out == null) return;
            StringBuilder r = row;
            r.setLength(0);
            num(r, (now - startNs) / 1e9, 3).append(',');
            if (opStartNs != 0) num(r, (now - opStartNs) / 1e9, 3);
            r.append(',');
            num(r, dtMs, 1).append(',');
            num(r, floodgateV, 3).append(',');
            num(r, floodgateA, 2);
            for (double a : hubAmps) num(r.append(','), a, 2);
            num(r.append(','), hubSum(), 2);
            num(r.append(','), batteryV, 2).append(',').append(slow);

            Gamepad g = opMode != null ? opMode.gamepad1 : null;
            if (g != null) {
                num(r.append(','), g.left_stick_x, 2);  num(r.append(','), g.left_stick_y, 2);
                num(r.append(','), g.right_stick_x, 2); num(r.append(','), g.right_stick_y, 2);
                num(r.append(','), g.left_trigger, 2);  num(r.append(','), g.right_trigger, 2);
                r.append(',').append(buttons(g));
            } else {
                r.append(",,,,,,,");
            }

            for (double p : driveCmd) num(r.append(','), p, 2);
            if (robot != null) {
                Intake.State s = robot.intake.getState();
                num(r.append(','), s == Intake.State.FORWARD ? 1.0 : s == Intake.State.REVERSE ? -0.5 : 0.0, 2);
                num(r.append(','), robot.feeder.isFeeding() ? 1.0 : -0.2, 2);
                boolean on = robot.flywheel.isSpinning();
                r.append(',').append(on ? 1 : 0);
                num(r.append(','), robot.flywheel.getTarget(), 0);
                num(r.append(','), on ? robot.flywheel.getPower() : 0.0, 3);
                num(r.append(','), robot.flywheel.getLastRpm(), 0);
                num(r.append(','), robot.localization.getXInches(), 1);
                num(r.append(','), robot.localization.getYInches(), 1);
                num(r.append(','), robot.localization.getHeadingDegrees(), 1);
                num(r.append(','), robot.localization.getVelXInchesPerSec(), 1);
                num(r.append(','), robot.localization.getVelYInchesPerSec(), 1);
                num(r.append(','), robot.localization.getTurnRateDegPerSec(), 0);
                robot.drive.getWheelTicksPerSecond(wheelTps);
                double inPerTick = Math.PI * WHEEL_DIAMETER_IN * WHEEL_TURNS_PER_MOTOR_TURN / DRIVE_TICKS_PER_MOTOR_REV;
                for (double v : wheelTps) num(r.append(','), v * inPerTick, 1);
            } else {
                r.append(",,,,,,,,,,,,,,,,");
            }
            num(r.append(','), driveScale, 2);
            r.append(',');
            if (!Double.isNaN(driveScale)) r.append(driveLimited ? 1 : 0);
            r.append(',').append(phase).append('\n');

            write(r);
            rows++;
            if (nowMs - lastFlushMs >= FLUSH_MS) { lastFlushMs = nowMs; out.flush(); }
            if (bytes > MAX_FILE_BYTES) { close(); status = "stopped (file reached size limit)"; }
        } catch (Exception e) {
            close();
            status = "off (error: " + e.getMessage() + ")";
        }
    }

    /** Adds a few telemetry lines. Safe to call every loop. */
    public void addTelemetry(Telemetry telemetry) {
        if (hubs.isEmpty()) return;   // keep the sim's telemetry uncluttered
        telemetry.addData("Floodgate", floodgate == null ? "not configured (" + FLOODGATE_NAME + ")"
                : String.format(Locale.US, "%.3f V  =  %.1f A", floodgateV, floodgateA));
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < hubs.size(); i++) s.append(hubColumn(i)).append(' ').append(String.format(Locale.US, "%.2f A  ", hubAmps[i]));
        telemetry.addData("Hub current", s.toString() + String.format(Locale.US, "(sum %.2f A)", hubSum()));
        telemetry.addData("Battery", "%.2f V", batteryV);
        telemetry.addData("Power log", out == null ? status : status + String.format(Locale.US, "  (%d rows, %d KB)", rows, bytes / 1024));
    }

    /** Flushes and closes the file. Call after the OpMode loop; a new PowerLogger also closes the previous one. */
    public void close() {
        if (out == null) return;
        try { out.flush(); out.close(); } catch (Exception ignored) { }
        out = null;
        status = "closed " + fileName;
    }

    public double getFloodgateAmps() { return floodgateA; }
    public double getBatteryVolts()  { return batteryV; }

    private double hubSum() {
        double s = 0;
        for (double a : hubAmps) { if (Double.isNaN(a)) return Double.NaN; s += a; }
        return s;
    }

    // Buttons packed into one hex number: bit 0 A, 1 B, 2 X, 3 Y, 4 LB, 5 RB, 6 up, 7 down, 8 left,
    // 9 right, 10 back, 11 start, 12 left-stick button, 13 right-stick button.
    private static String buttons(Gamepad g) {
        int b = (g.a ? 1 : 0) | (g.b ? 2 : 0) | (g.x ? 4 : 0) | (g.y ? 8 : 0)
              | (g.left_bumper ? 16 : 0) | (g.right_bumper ? 32 : 0)
              | (g.dpad_up ? 64 : 0) | (g.dpad_down ? 128 : 0) | (g.dpad_left ? 256 : 0) | (g.dpad_right ? 512 : 0)
              | (g.back ? 1024 : 0) | (g.start ? 2048 : 0)
              | (g.left_stick_button ? 4096 : 0) | (g.right_stick_button ? 8192 : 0);
        return Integer.toHexString(b);
    }

    private void write(CharSequence s) throws java.io.IOException {
        out.append(s);
        bytes += s.length();
    }

    // Fixed-point number formatting without String.format (which is slow on Android). NaN -> empty.
    private static StringBuilder num(StringBuilder sb, double v, int decimals) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return sb;
        long scale = decimals == 0 ? 1 : decimals == 1 ? 10 : decimals == 2 ? 100 : 1000;
        long x = Math.round(Math.abs(v) * scale);
        if (v < 0 && x != 0) sb.append('-');
        sb.append(x / scale);
        if (decimals > 0) {
            sb.append('.');
            long frac = x % scale;
            for (long d = scale / 10; d > 0; d /= 10) { sb.append((char) ('0' + (frac / d) % 10)); }
        }
        return sb;
    }

    // Name of the OpMode that built the Robot (used if attach() isn't called).
    private static String callerOpModeName() {
        for (StackTraceElement e : new Throwable().getStackTrace()) {
            String c = e.getClassName();
            if (c.startsWith("org.firstinspires.ftc.teamcode.") && !c.endsWith(".PowerLogger") && !c.endsWith(".Robot")) {
                return c.substring(c.lastIndexOf('.') + 1);
            }
        }
        return "unknown";
    }

    private static void pruneOldFiles(File dir) {
        File[] files = dir.listFiles();
        if (files == null || files.length < KEEP_FILES) return;
        Arrays.sort(files, new Comparator<File>() {
            @Override public int compare(File a, File b) { return Long.compare(b.lastModified(), a.lastModified()); }
        });
        for (int i = KEEP_FILES - 1; i < files.length; i++) {
            if (files[i].getName().startsWith("power_") && files[i].getName().endsWith(".csv")) files[i].delete();
        }
    }
}
