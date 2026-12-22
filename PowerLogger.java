package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.AnalogInput;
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
 *  PowerLogger  --  battery current + voltage logging (telemetry + CSV file)
 * ============================================================================
 *
 *  Reads the goBILDA Floodgate's current-sense output (analog port, every loop) plus each REV
 *  hub's own input current and the battery voltage (a few times a second), shows them on
 *  telemetry and writes a CSV to /sdcard/FIRST/power_logs/ on the Control Hub.
 *
 *  Pull the files to a laptop on the robot's WiFi:
 *      adb connect 192.168.43.1:5555
 *      adb pull /sdcard/FIRST/power_logs
 *
 *  Cost: the Floodgate read is one hub round trip per loop; hub currents and battery voltage are
 *  each a separate round trip, so only ONE of them is read per slow tick (~15 reads/s total).
 *  File writes go to a memory buffer flushed every 0.5 s, so a brownout loses at most ~0.5 s.
 *  In the simulator there are no REV hubs, so this switches itself off and does nothing.
 * ============================================================================
 */
public class PowerLogger {

    // ---- settings ----
    public static boolean ENABLED = true;                    // master switch for the CSV file
    public static String FLOODGATE_NAME = "floodgate_current"; // Analog Input name in the robot configuration
    public static double FLOODGATE_OFFSET_V = 0.0;           // volts at 0 A        (calibrate)
    public static double FLOODGATE_AMPS_PER_V = 24.24;       // 80 A / 3.3 V nominal (calibrate)
    public static long SLOW_READ_MS = 66;                     // one slow channel per tick -> each ~5 Hz
    public static long FLUSH_MS = 500;
    public static long MAX_FILE_BYTES = 20L * 1024 * 1024;   // stop writing a file past 20 MB
    public static int KEEP_FILES = 30;                        // delete older logs beyond this many
    public static final String LOG_DIR = "/sdcard/FIRST/power_logs";

    private static PowerLogger last;                          // previous run's logger, closed on the next run

    private final List<LynxModule> hubs;
    private final AnalogInput floodgate;
    private final VoltageSensor battery;
    private final double[] hubAmps;
    private double floodgateV = Double.NaN, floodgateA = Double.NaN, batteryV = Double.NaN;

    private BufferedWriter out;
    private String fileName = "";
    private long bytes, rows;
    private int slowIndex;
    private long startNs, lastNs, lastSlowMs, lastFlushMs;
    private String status;

    public PowerLogger(HardwareMap hardwareMap) {
        if (last != null) last.close();
        last = this;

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

        startNs = lastNs = System.nanoTime();
        if (hubs.isEmpty()) { status = "off (no REV hubs - simulator)"; return; }
        if (!ENABLED)       { status = "off (PowerLogger.ENABLED = false)"; return; }
        openFile();
    }

    private void openFile() {
        try {
            File dir = new File(LOG_DIR);
            dir.mkdirs();
            pruneOldFiles(dir);
            fileName = "power_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv";
            out = new BufferedWriter(new FileWriter(new File(dir, fileName)), 1 << 16);
            StringBuilder h = new StringBuilder("t_s,dt_ms,floodgate_v,floodgate_a");
            for (int i = 0; i < hubs.size(); i++) h.append(',').append(hubColumn(i)).append("_a");
            h.append(",hub_sum_a,battery_v,slow_read\n");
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
    public void update() {
        if (hubs.isEmpty()) return;
        try {
            long now = System.nanoTime();
            double dtMs = (now - lastNs) / 1e6;
            lastNs = now;
            long nowMs = now / 1_000_000L;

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

            if (out != null) {
                StringBuilder r = new StringBuilder(96);
                r.append(fmt((now - startNs) / 1e9, 3)).append(',').append(fmt(dtMs, 1)).append(',')
                 .append(fmt(floodgateV, 3)).append(',').append(fmt(floodgateA, 2));
                for (double a : hubAmps) r.append(',').append(fmt(a, 2));
                r.append(',').append(fmt(hubSum(), 2)).append(',').append(fmt(batteryV, 2)).append(',').append(slow).append('\n');
                write(r.toString());
                rows++;
                if (nowMs - lastFlushMs >= FLUSH_MS) { lastFlushMs = nowMs; out.flush(); }
                if (bytes > MAX_FILE_BYTES) { close(); status = "stopped (file reached size limit)"; }
            }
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

    private void write(String s) throws java.io.IOException {
        out.write(s);
        bytes += s.length();
    }

    private static String fmt(double v, int decimals) {
        if (Double.isNaN(v)) return "";
        return String.format(Locale.US, "%." + decimals + "f", v);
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
