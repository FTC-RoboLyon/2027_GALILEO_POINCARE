/*******************************************************************************
 *
 * File        : FtcTrajectory.java (v1.1)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Trajectory exported by PathPlanner FTC (time-sampled CSV): parsing, staleness check
 *               by CRC-32, time interpolation, acceleration conditioning, wheel-speed check.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.trajectory;

import java.io.BufferedReader;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.charset.Charset;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.zip.CRC32;

/**
 * Immutable-by-design container of a time-parameterized holonomic trajectory (one row every dt seconds).
 *
 * <h2>Why a sampled CSV?</h2>
 * PathPlanner already solves the hard problem (spline geometry + time-optimal velocity profile under the robot's
 * limits). Its FTC export writes the result as samples, so the robot only has to INTERPOLATE at the elapsed time:
 * O(1) per loop, deterministic, and identical to what was previewed in PathPlanner. No path generation runs on
 * the Control Hub during a match.
 *
 * <h2>File format (spec "PathPlanner FTC trajectory following", 22/10)</h2>
 * Header lines "# key=value", then a column-name line, then data rows with columns
 * t, x, y, theta, vx, vy, omega, ax, ay, alpha (s, m, rad, m/s, rad/s, m/s^2, rad/s^2). FTC FIELD frame (origin at
 * the field centre); velocities and accelerations are field-frame; constant step dt_s; theta in ]-pi, pi].
 * Keys used: format, version, path_crc32, settings_crc32, mecanum, wheels_m, max_wheel_speed_mps, start_pose,
 * end_pose, total_time_s, dt_s.
 *
 * <p>Tolerant reading: columns are found by NAME, separator ',' ';' or tab, numbers extracted from header values
 * whatever the brackets ("x,y,theta" or "[x y theta]"). Every anomaly throws an IOException whose (French,
 * operator-facing) message says what to fix: always at init, never inside the control loop.</p>
 *
 * <h2>Staleness protection</h2>
 * The exporter stores the CRC-32 of the source .path and of settings.json. {@link #verify} recomputes them from
 * the files shipped with the APK: if someone edited a path (or the robot settings) without re-exporting, the
 * trajectory is REFUSED instead of silently driving an old path.
 */
public final class FtcTrajectory
{
    public static final String[] COLUMNS = {"t", "x", "y", "theta", "vx", "vy", "omega", "ax", "ay", "alpha"};

    /** Interpolated sample (field frame, same units as the columns). */
    public static final class Sample
    {
        public double x, y, theta, vx, vy, omega, ax, ay, alpha;
    }

    private final Map<String, String> header;
    private final double[][] c; // c[col][row], columns in COLUMNS order (column-major: cache-friendly per signal)
    private final int n;
    private final double dt, totalTime;
    private final double[] startPose, endPose, wheels;
    private final double maxWheelSpeed;
    private final boolean mecanum;

    private FtcTrajectory(Map<String, String> header, double[][] c, int n) throws IOException
    {
        this.header = header;
        this.c = c;
        this.n = n;
        if (!"pathplanner-ftc-trajectory".equals(header.get("format")))
            throw new IOException("format=" + header.get("format") + " : attendu pathplanner-ftc-trajectory");
        if (!"1".equals(header.get("version")))
            throw new IOException("version=" + header.get("version") + " : ce lecteur ne connait que la version 1");
        if (n < 2) throw new IOException("moins de 2 lignes de donnees");
        dt = number("dt_s", c[0][1] - c[0][0]);
        totalTime = number("total_time_s", c[0][n - 1]);
        startPose = numbers("start_pose", 3);
        endPose = numbers("end_pose", 3);
        wheels = header.containsKey("wheels_m") ? numbers("wheels_m", 8) : null;
        maxWheelSpeed = number("max_wheel_speed_mps", Double.NaN);
        mecanum = !header.containsKey("mecanum") || "true".equalsIgnoreCase(header.get("mecanum"));
        for (int i = 1; i < n; i++)
            if (!(c[0][i] > c[0][i - 1])) throw new IOException("colonne t non strictement croissante a la ligne " + (i + 1));
        if (Math.abs(c[0][n - 1] - totalTime) > dt) throw new IOException("total_time_s=" + totalTime + " mais derniere ligne t=" + c[0][n - 1]);
    }

    /**
     * G1: trajectory built in memory (on-the-fly generator, PoseTrajectoryGenerator). c[col][row] in COLUMNS order;
     * same checks as when reading a CSV. The arrays are copied (the caller may reuse them).
     */
    public static FtcTrajectory fromArrays(Map<String, String> header, double[][] c) throws IOException
    {
        if (c == null || c.length != COLUMNS.length) throw new IOException("tableaux : " + COLUMNS.length + " colonnes attendues");
        double[][] copy = new double[COLUMNS.length][];
        for (int k = 0; k < COLUMNS.length; k++) copy[k] = c[k].clone();
        return new FtcTrajectory(new HashMap<>(header), copy, copy[0].length);
    }

    /**
     * Parses a PathPlanner FTC CSV export.
     *
     * @throws IOException with an operator-readable message on any format problem
     */
    public static FtcTrajectory parse(InputStream in) throws IOException
    {
        BufferedReader r = new BufferedReader(new InputStreamReader(in, Charset.forName("UTF-8")));
        Map<String, String> header = new HashMap<>();
        int[] colIndex = null;
        List<double[]> rows = new ArrayList<>();
        String line;
        int lineNo = 0;
        while ((line = r.readLine()) != null)
        {
            lineNo++;
            String l = line.trim();
            if (l.isEmpty()) continue;
            if (l.startsWith("#"))
            {
                String kv = l.substring(1).trim();
                int eq = kv.indexOf('=');
                if (eq > 0) header.put(kv.substring(0, eq).trim().toLowerCase(Locale.ROOT), kv.substring(eq + 1).trim());
                continue;
            }
            String[] f = l.split("\\s*[,;\\t]\\s*");
            if (colIndex == null)
            {
                colIndex = new int[COLUMNS.length];
                for (int k = 0; k < COLUMNS.length; k++)
                {
                    colIndex[k] = -1;
                    for (int j = 0; j < f.length; j++) if (f[j].trim().equalsIgnoreCase(COLUMNS[k])) colIndex[k] = j;
                    if (colIndex[k] < 0) throw new IOException("colonne '" + COLUMNS[k] + "' absente de la ligne d'en-tete : " + l);
                }
                continue;
            }
            double[] row = new double[COLUMNS.length];
            for (int k = 0; k < COLUMNS.length; k++)
            {
                try
                {
                    row[k] = Double.parseDouble(f[colIndex[k]].trim());
                }
                catch (RuntimeException e)
                {
                    throw new IOException("ligne " + lineNo + " colonne " + COLUMNS[k] + " illisible : " + l);
                }
            }
            rows.add(row);
        }
        if (colIndex == null) throw new IOException("aucune ligne de colonnes (t,x,y,theta,...)");
        double[][] c = new double[COLUMNS.length][rows.size()];
        for (int i = 0; i < rows.size(); i++) for (int k = 0; k < COLUMNS.length; k++) c[k][i] = rows.get(i)[k];
        return new FtcTrajectory(header, c, rows.size());
    }

    /** Throws IOException if the .path or settings.json no longer match this export (stale export in the APK). */
    public void verify(byte[] pathFileUtf8, byte[] settingsUtf8) throws IOException
    {
        String p = crc32Hex(pathFileUtf8), s = crc32Hex(settingsUtf8);
        if (!p.equalsIgnoreCase(header.getOrDefault("path_crc32", "")))
            throw new IOException("PERIME : CRC du .path " + p + " != " + header.get("path_crc32") + " (refaire Export FTC puis l'APK)");
        if (!s.equalsIgnoreCase(header.getOrDefault("settings_crc32", "")))
            throw new IOException("PERIME : CRC de settings.json " + s + " != " + header.get("settings_crc32") + " (refaire Export FTC puis l'APK)");
    }

    /** CRC-32 of the UTF-8 bytes with every '\r' removed (same as the exporter: Windows/Unix line endings give the same CRC). */
    public static String crc32Hex(byte[] utf8)
    {
        ByteArrayOutputStream b = new ByteArrayOutputStream(utf8.length);
        for (byte x : utf8) if (x != '\r') b.write(x);
        CRC32 crc = new CRC32();
        crc.update(b.toByteArray());
        return String.format(Locale.ROOT, "%08X", crc.getValue());
    }

    /**
     * Linear interpolation at time t (s) since the start. After the end: last pose, zero velocities and accelerations
     * (the follower then hands over to the go-to-pose controller). The heading is interpolated along the SHORTEST
     * arc so that crossing +/-pi does not produce a full turn. {@code out} is filled and returned (no allocation).
     */
    public Sample sample(double t, Sample out)
    {
        double tc = Math.max(0, Math.min(t, totalTime));
        int i = Math.max(0, Math.min((int) Math.floor((tc - c[0][0]) / dt), n - 2));
        while (i < n - 2 && c[0][i + 1] < tc) i++;   // direct index from t/dt, then local search: robust if the step is not exactly dt
        while (i > 0 && c[0][i] > tc) i--;
        double span = c[0][i + 1] - c[0][i];
        double f = span > 1e-9 ? Math.max(0, Math.min(1, (tc - c[0][i]) / span)) : 1;
        out.x = lerp(1, i, f);
        out.y = lerp(2, i, f);
        out.theta = wrap(c[3][i] + f * angleDiff(c[3][i + 1], c[3][i]));
        out.vx = lerp(4, i, f); out.vy = lerp(5, i, f); out.omega = lerp(6, i, f);
        out.ax = lerp(7, i, f); out.ay = lerp(8, i, f); out.alpha = lerp(9, i, f);
        if (t >= totalTime) { out.vx = out.vy = out.omega = out.ax = out.ay = out.alpha = 0; }
        return out;
    }

    private double lerp(int col, int i, double f) { return c[col][i] + f * (c[col][i + 1] - c[col][i]); }

    /** a - b wrapped to ]-pi, pi]. */
    public static double angleDiff(double a, double b) { return wrap(a - b); }

    /** Wraps to ]-pi, pi] (IEEEremainder gives [-pi, pi]; -pi is mapped to +pi to match the exporter). */
    public static double wrap(double a)
    {
        double r = Math.IEEEremainder(a, 2 * Math.PI);
        return r <= -Math.PI ? r + 2 * Math.PI : r;
    }

    /**
     * Maximum wheel speed over the whole trajectory for a symmetric mecanum base with lever = (track + wheelbase)/2.
     * Each sample's field velocity is rotated into the robot frame (rotation by -theta), then the inverse mecanum
     * kinematics (see MecanumKinematics) gives the four wheel speeds. Used to refuse a path the motors cannot follow.
     */
    public double maxWheelSpeedOf(double lever)
    {
        double max = 0;
        for (int i = 0; i < n; i++)
        {
            double th = c[3][i], co = Math.cos(th), si = Math.sin(th);
            double vx = co * c[4][i] + si * c[5][i], vy = -si * c[4][i] + co * c[5][i], w = c[6][i] * lever;
            max = Math.max(max, Math.max(Math.max(Math.abs(vx - vy - w), Math.abs(vx + vy + w)), Math.max(Math.abs(vx + vy - w), Math.abs(vx - vy + w))));
        }
        return max;
    }

    private double number(String key, double def) throws IOException
    {
        String v = header.get(key);
        if (v == null) return def;
        double[] d = parseNumbers(v);
        if (d.length < 1) throw new IOException(key + "=" + v + " : nombre illisible");
        return d[0];
    }

    private double[] numbers(String key, int count) throws IOException
    {
        String v = header.get(key);
        if (v == null) throw new IOException("cle d'en-tete absente : " + key);
        double[] d = parseNumbers(v);
        if (d.length != count) throw new IOException(key + "=" + v + " : " + count + " nombres attendus, " + d.length + " lus");
        return d;
    }

    /** Any decimal number, optionally signed, with optional exponent. */
    private static final Pattern NUM = Pattern.compile("[-+]?(?:\\d+\\.?\\d*|\\.\\d+)(?:[eE][-+]?\\d+)?");

    static double[] parseNumbers(String s)
    {
        Matcher m = NUM.matcher(s);
        List<Double> out = new ArrayList<>();
        while (m.find()) out.add(Double.parseDouble(m.group()));
        double[] d = new double[out.size()];
        for (int i = 0; i < d.length; i++) d[i] = out.get(i);
        return d;
    }

    /**
     * F7: PathPlanner exports contain acceleration SPIKES in sharp corners (up to 49 m/s^2 for 10-30 ms on "Square",
     * 23/10), physically impossible (about 8 m/s^2 max for a mecanum base). Multiplied by kA in the feedforward they
     * produced full-power jerks and made the power check refuse the path.
     *
     * <p>Fix: ax, ay, alpha are SMOOTHED by a centred moving average over windowS (a low-pass filter that preserves the
     * mean acceleration, hence the velocity change), then the linear norm is CLIPPED to maxAccel (direction kept) and
     * |alpha| to maxAlpha. Positions and velocities are NOT modified: the trajectory geometry and timing stay exactly
     * those of PathPlanner; only the feedforward acceleration term is made physical.</p>
     *
     * @return {raw maximum acceleration (m/s^2), number of clipped samples}
     */
    public double[] conditionAccelerations(double windowS, double maxAccel, double maxAlpha)
    {
        // G1: the same trajectory object may be reused (REPEAT): condition it only ONCE (idempotent)
        if (conditionResult != null) return conditionResult.clone();
        double rawMax = 0;
        for (int i = 0; i < n; i++) rawMax = Math.max(rawMax, Math.hypot(c[7][i], c[8][i]));
        int half = (int) Math.round(windowS / dt / 2); // half-width of the window in samples
        if (half > 0)
            for (int col = 7; col <= 9; col++)
            {
                double[] src = c[col].clone();
                for (int i = 0; i < n; i++)
                {
                    int a = Math.max(0, i - half), b = Math.min(n - 1, i + half);
                    double s = 0;
                    for (int k = a; k <= b; k++) s += src[k];
                    c[col][i] = s / (b - a + 1);
                }
            }
        int clipped = 0;
        for (int i = 0; i < n; i++)
        {
            double a = Math.hypot(c[7][i], c[8][i]);
            if (a > maxAccel) { c[7][i] *= maxAccel / a; c[8][i] *= maxAccel / a; clipped++; }
            if (Math.abs(c[9][i]) > maxAlpha) { c[9][i] = Math.signum(c[9][i]) * maxAlpha; clipped++; }
        }
        conditioned = String.format(Locale.ROOT, "accelerations lissees %.2f s, ecretees a %.1f m/s2 : max brut %.1f m/s2, %d echantillon(s) ecrete(s)",
                windowS, maxAccel, rawMax, clipped);
        conditionResult = new double[] {rawMax, clipped};
        return conditionResult.clone();
    }

    private double[] conditionResult = null;
    private String conditioned = "accelerations brutes (non conditionnees)";
    /** Human-readable summary of the conditioning (logged and shown in reports). */
    public String getConditioningInfo() { return conditioned; }

    public double getDt() { return dt; }
    public double getTotalTime() { return totalTime; }
    public int size() { return n; }
    public double[] getStartPose() { return startPose.clone(); }
    public double[] getEndPose() { return endPose.clone(); }
    /** FL x,y, FR x,y, BL x,y, BR x,y (m) as declared in PathPlanner, or null if absent. */
    public double[] getWheels() { return wheels == null ? null : wheels.clone(); }
    public double getMaxWheelSpeed() { return maxWheelSpeed; }
    public boolean isMecanum() { return mecanum; }
    public String header(String key) { return header.get(key); }
    public double timeAt(int row) { return c[0][row]; }
    public double value(int col, int row) { return c[col][row]; }
}
