package org.firstinspires.ftc.teamcode.calibration;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.LoopProfiler;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FTC.hardware.HubBulkCache;
import org.firstinspires.ftc.LyonLib.FTC.logging.GeneralTelemetry;
import org.firstinspires.ftc.LyonLib.FTC.utils.VoltageCompensator;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.RobotParams;
import org.firstinspires.ftc.teamcode.logging.LogFactory;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Date;
import java.util.Deque;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Distance -> wheel speed table bench. Uses the MATCH shooter code (Shooter: compensated feedforward, fire gate,
 * anti-pinch, intake following the feeder through the Intake mechanism), so the speeds found here are the speeds the
 * match code will reproduce. No drivetrain: the robot is placed by hand on each floor mark, facing the goal.
 *
 * <h2>Distance</h2>
 * Horizontal distance from the CENTRE OF THE GOAL (its projection on the floor) to the CENTRE OF THE ROBOT (odometry
 * reference point), in metres. Same definition later for the odometry-driven speed.
 *
 * <h2>Gamepad 1</h2>
 * <ul>
 *   <li>D-pad up / down: distance +/- 0.25 m (loads the saved speed of that distance, or an interpolation).</li>
 *   <li>D-pad right / left: speed +/- 50 RPM.</li>
 *   <li>Right bumper: wheel ON / OFF (stays at speed between volleys). L2 held: automatic fire (gated, as in match).</li>
 *   <li>Score of each ball, by hand: Cross (a) = IN, Square (x) = SHORT, Circle (b) = LONG. Left bumper = undo the
 *       last score.</li>
 *   <li>Triangle (y): SAVE the proposed speed for this distance in the table.</li>
 * </ul>
 * The proposal is the CENTRE of the widest band of consecutive speeds (50 RPM apart) that each scored at least
 * GOOD_RATE over at least MIN_BALLS balls: the middle of the window leaves the most margin both ways.
 *
 * <h2>Outputs</h2>
 * Telemetry (table and Java line to copy), WPILOG session "ShooterDist" (keys {@code Dist/...}, event {@code Dist}
 * per ball and per save, plus the {@code Mech/Shooter/...} and {@code Mech/Intake/...} keys), and the file
 * {@value #CSV_PATH} (one line per save, appended).
 */
@TeleOp(name = "Calib - Distance shooter", group = "calibration")
public class ShooterDistanceCalibration extends LinearOpMode
{
    public static final String CSV_PATH = "/sdcard/FIRST/lyonlib/shooter_table.csv";
    private static final double DIST_STEP = 0.25, DIST_MIN = 0.50, DIST_MAX = 5.00, DIST_START = 1.50;
    private static final int RPM_STEP = 50, RPM_START = 3000;
    /** A speed is "good" when it scored at least GOOD_RATE over at least MIN_BALLS balls. */
    private static final double GOOD_RATE = 0.8;
    private static final int MIN_BALLS = 5;
    private static final double TELEMETRY_PERIOD_S = 0.1;
    private static final int IN = 0, SHORT = 1, LONG = 2;
    private static final String[] KIND = {"DEDANS", "COURT", "LONG"};

    private RealtimeLogger log;
    private LoopProfiler profiler;
    private HubBulkCache bulk;
    private VoltageCompensator vc;
    private Shooter shooter;
    private Intake intake;

    private int distCm = (int) Math.round(DIST_START * 100);
    private int testRpm = RPM_START;
    private boolean wheelOn = false;
    /** Scores: distance (cm) -> speed (RPM) -> {in, short, long}. */
    private final Map<Integer, TreeMap<Integer, int[]>> scores = new TreeMap<>();
    /** Undo stack: {distCm, rpm, kind}. */
    private final Deque<int[]> history = new ArrayDeque<>();
    /** Saved table: distance (cm) -> speed (RPM). */
    private final TreeMap<Integer, Integer> table = new TreeMap<>();
    private final TreeMap<Integer, String> tableInfo = new TreeMap<>();
    private int shotsBase = 0;
    private double lastShow = 0;
    private String logInfo = "", lastMsg = "";

    private boolean pUp, pDn, pR, pL, pRb, pLb, pA, pB, pX, pY;

    @Override
    public void runOpMode()
    {
        RobotParams params = RobotParams.loadDefault();
        RobotConfig cfg = RobotConfig.from(params);
        LogFactory.Session session = LogFactory.open(params, "ShooterDist");
        log = session.logger;
        logInfo = session.describe();
        profiler = new LoopProfiler("Loop", cfg.safetyLoopMaxMs);
        for (String w : cfg.warnings) log.event("Config", "AVERT : " + w);
        bulk = HubBulkCache.enable(hardwareMap);
        vc = new VoltageCompensator(hardwareMap);
        String intakeProblem = null;

        try
        {
            shooter = new Shooter();
            shooter.init(hardwareMap, cfg, log);
            try { Intake in = new Intake(); in.init(hardwareMap, cfg, log); intake = in; }
            catch (RuntimeException e) { intakeProblem = e.getMessage(); log.event("Dist", "intake absent : " + intakeProblem); }
            log.event("Dist", "init, journal : " + logInfo);
            log.flush();

            telemetry.addLine("Banc distance prete. Robot sur une marque, face au panier, personne devant.");
            if (intakeProblem != null) telemetry.addLine("!! INTAKE ABSENT : " + intakeProblem);
            telemetry.addLine(String.format(Locale.ROOT, "Batterie %.2f V | journal : %s", vc.getVoltage(), logInfo));
            telemetry.update();
            waitForStart();
            log.event("State", "START");

            while (opModeIsActive())
            {
                double now = System.nanoTime() * 1e-9;
                profiler.startCycle();
                log.beginCycle();
                bulk.clear();

                handleButtons();
                boolean fire = gamepad1.left_trigger > 0.5;
                shooter.command(testRpm, wheelOn, fire);
                shooter.periodic(now);
                if (intake != null) intake.periodic(now);   // after the shooter: same-loop intake command

                int[] c = cell(distCm, testRpm);
                log.log("Dist/DistanceM", distCm / 100.0);
                log.log("Dist/TestRpm", testRpm);
                log.log("Dist/WheelOn", wheelOn);
                log.log("Dist/Fire", fire);
                log.logInt("Dist/In", c[IN]);
                log.logInt("Dist/Short", c[SHORT]);
                log.logInt("Dist/Long", c[LONG]);
                GeneralTelemetry.logMatch(log, GeneralTelemetry.MatchPhase.TELEOP, vc.getVoltage());
                GeneralTelemetry.logGamepad(log, "Gamepad1", gamepad1);
                profiler.endCycle(log);
                log.flush();

                show(now, intakeProblem);
                idle();
            }
        }
        finally
        {
            if (shooter != null) shooter.stop();
            if (intake != null) intake.stop();
            bulk.disable();
            log.event("Dist", "TABLE FINALE " + javaLine());
            log.event("State", "STOP");
            log.flush();
            session.close();
        }
    }

    // ------------------------------------------------------------------ buttons

    private void handleButtons()
    {
        boolean up = gamepad1.dpad_up, dn = gamepad1.dpad_down, r = gamepad1.dpad_right, l = gamepad1.dpad_left;
        boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper;
        boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;

        if (up && !pUp) setDistance(distCm + (int) Math.round(DIST_STEP * 100));
        if (dn && !pDn) setDistance(distCm - (int) Math.round(DIST_STEP * 100));
        if (r && !pR) setRpm(testRpm + RPM_STEP);
        if (l && !pL) setRpm(testRpm - RPM_STEP);
        if (rb && !pRb) { wheelOn = !wheelOn; log.event("Dist", "roue " + (wheelOn ? "ON" : "OFF")); }
        if (a && !pA) score(IN);
        if (x && !pX) score(SHORT);
        if (b && !pB) score(LONG);
        if (lb && !pLb) undo();
        if (y && !pY) save();

        pUp = up; pDn = dn; pR = r; pL = l; pRb = rb; pLb = lb; pA = a; pB = b; pX = x; pY = y;
    }

    private void setDistance(int cm)
    {
        int min = (int) Math.round(DIST_MIN * 100), max = (int) Math.round(DIST_MAX * 100);
        distCm = Math.max(min, Math.min(max, cm));
        Integer start = startRpmFor(distCm);
        if (start != null) testRpm = start;
        shotsBase = shooter.shots();
        msg(String.format(Locale.ROOT, "distance %.2f m, vitesse de depart %d", distCm / 100.0, testRpm));
    }

    private void setRpm(int rpm)
    {
        testRpm = Math.max(500, Math.min((int) Shooter.MAX_RPM, rpm));
        shotsBase = shooter.shots();
        msg("vitesse " + testRpm + " tr/min");
    }

    private void score(int kind)
    {
        int[] c = cell(distCm, testRpm);
        c[kind]++;
        history.push(new int[]{distCm, testRpm, kind});
        int n = c[IN] + c[SHORT] + c[LONG];
        log.log("Dist/Ball/DistanceM", distCm / 100.0);
        log.log("Dist/Ball/TargetRpm", testRpm);
        log.log("Dist/Ball/MeasuredRpm", shooter.rpm());
        log.logInt("Dist/Ball/Kind", kind);
        msg(String.format(Locale.ROOT, "balle %.2f m %d tr/min : %s (%d/%d dedans, %d court, %d long)",
                distCm / 100.0, testRpm, KIND[kind], c[IN], n, c[SHORT], c[LONG]));
    }

    private void undo()
    {
        if (history.isEmpty()) { msg("rien a annuler"); return; }
        int[] h = history.pop();
        int[] c = cell(h[0], h[1]);
        if (c[h[2]] > 0) c[h[2]]--;
        msg(String.format(Locale.ROOT, "annule : %s a %.2f m %d tr/min", KIND[h[2]], h[0] / 100.0, h[1]));
    }

    private void save()
    {
        Proposal p = propose(distCm);
        int rpm = p != null ? p.rpm : testRpm;
        String info = p != null ? p.describe() : "pas de proposition : vitesse courante, " + rateText(cell(distCm, testRpm));
        table.put(distCm, rpm);
        tableInfo.put(distCm, info);
        log.log("Dist/Saved/DistanceM", distCm / 100.0);
        log.log("Dist/Saved/Rpm", rpm);
        msg(String.format(Locale.ROOT, "TABLE %.2f m -> %d tr/min (%s)", distCm / 100.0, rpm, info));
        log.event("Dist", "TABLE " + javaLine());
        appendCsv(rpm, p);
    }

    // ------------------------------------------------------------------ analysis

    private int[] cell(int dCm, int rpm)
    {
        TreeMap<Integer, int[]> m = scores.get(dCm);
        if (m == null) { m = new TreeMap<>(); scores.put(dCm, m); }
        int[] c = m.get(rpm);
        if (c == null) { c = new int[3]; m.put(rpm, c); }
        return c;
    }

    private static int balls(int[] c) { return c[IN] + c[SHORT] + c[LONG]; }

    private static boolean good(int[] c) { int n = balls(c); return n >= MIN_BALLS && c[IN] >= GOOD_RATE * n; }

    private static String rateText(int[] c)
    {
        int n = balls(c);
        return n == 0 ? "0 balle" : String.format(Locale.ROOT, "%d/%d dedans (%.0f %%), %d court, %d long", c[IN], n, 100.0 * c[IN] / n, c[SHORT], c[LONG]);
    }

    private static final class Proposal
    {
        int rpm, low, high, in, n; boolean window;
        String describe()
        {
            return window ? String.format(Locale.ROOT, "fenetre %d-%d, %d/%d dedans", low, high, in, n)
                    : String.format(Locale.ROOT, "PROVISOIRE meilleure vitesse testee, %d/%d dedans", in, n);
        }
    }

    /** Centre of the widest band of consecutive good speeds; else the best tested speed (>= 3 balls); else null. */
    private Proposal propose(int dCm)
    {
        TreeMap<Integer, int[]> m = scores.get(dCm);
        if (m == null) return null;
        Proposal best = null;
        Integer runStart = null, prev = null; int runIn = 0, runN = 0;
        List<Integer> keys = new ArrayList<>(m.keySet());
        keys.add(Integer.MAX_VALUE);   // sentinel closes the last band
        for (Integer k : keys)
        {
            int[] c = k == Integer.MAX_VALUE ? null : m.get(k);
            boolean g = c != null && good(c);
            boolean consecutive = g && prev != null && k - prev == RPM_STEP;
            if (runStart != null && !consecutive)
            {
                int width = prev - runStart;
                if (best == null || width > best.high - best.low || (width == best.high - best.low && runIn * best.n > best.in * runN))
                {
                    best = new Proposal();
                    best.low = runStart; best.high = prev; best.in = runIn; best.n = runN; best.window = true;
                    best.rpm = (int) (Math.round((runStart + prev) / 2.0 / 25.0) * 25);
                }
                runStart = null; runIn = 0; runN = 0;
            }
            if (g)
            {
                if (runStart == null) runStart = k;
                runIn += c[IN]; runN += balls(c);
                prev = k;
            }
            else prev = null;
        }
        if (best != null) return best;
        for (Map.Entry<Integer, int[]> e : m.entrySet())
        {
            int[] c = e.getValue(); int n = balls(c);
            if (n < 3) continue;
            if (best == null || c[IN] * best.n > best.in * n)
            { best = new Proposal(); best.rpm = e.getKey(); best.low = best.high = e.getKey(); best.in = c[IN]; best.n = n; }
        }
        return best;
    }

    /** Saved speed of this distance, else linear interpolation / extrapolation of the table (>= 2 points), rounded to
     *  50 RPM, else null (keep the current speed). */
    private Integer startRpmFor(int dCm)
    {
        if (table.containsKey(dCm)) return table.get(dCm);
        if (table.size() < 2) return null;
        Map.Entry<Integer, Integer> lo = table.floorEntry(dCm), hi = table.ceilingEntry(dCm);
        if (lo == null) { lo = table.firstEntry(); hi = table.higherEntry(lo.getKey()); }
        else if (hi == null) { hi = table.lastEntry(); lo = table.lowerEntry(hi.getKey()); }
        double f = (dCm - lo.getKey()) / (double) (hi.getKey() - lo.getKey());
        double rpm = lo.getValue() + f * (hi.getValue() - lo.getValue());
        return (int) (Math.round(rpm / RPM_STEP) * RPM_STEP);
    }

    private String advice(int[] c)
    {
        int n = balls(c);
        if (n < 3) return "tire au moins " + MIN_BALLS + " balles a cette vitesse";
        if (good(c)) return "BONNE vitesse : cherche les bords de la fenetre (+50 jusqu'aux LONGS, puis -50 jusqu'aux COURTS)";
        if (c[SHORT] > c[LONG]) return "trop de COURTS : monte (+50, D-pad droite)";
        if (c[LONG] > c[SHORT]) return "trop de LONGS : descends (-50, D-pad gauche)";
        return n < MIN_BALLS ? "tire encore quelques balles" : "dispersion gauche / droite ? verifie l'orientation du robot";
    }

    private String javaLine()
    {
        StringBuilder sb = new StringBuilder("{");
        for (Map.Entry<Integer, Integer> e : table.entrySet())
        {
            if (sb.length() > 1) sb.append(", ");
            sb.append(String.format(Locale.ROOT, "{%.2f, %d}", e.getKey() / 100.0, e.getValue()));
        }
        return sb.append("}").toString();
    }

    private void appendCsv(int rpm, Proposal p)
    {
        File f = new File(CSV_PATH);
        boolean header = !f.exists();
        try (FileWriter w = new FileWriter(f, true))
        {
            if (header) w.write("date,distance_m,rpm,low_rpm,high_rpm,in,balls,window,battery_v,journal\n");
            String date = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.ROOT).format(new Date());
            w.write(String.format(Locale.ROOT, "%s,%.2f,%d,%d,%d,%d,%d,%s,%.2f,%s%n", date, distCm / 100.0, rpm,
                    p != null ? p.low : rpm, p != null ? p.high : rpm, p != null ? p.in : 0, p != null ? p.n : 0,
                    p != null && p.window, vc.getVoltage(), logInfo));
        }
        catch (IOException | RuntimeException e) { log.event("Dist", "CSV non ecrit : " + e.getMessage()); }
    }

    private void msg(String m) { lastMsg = m; log.event("Dist", m); }

    // ------------------------------------------------------------------ telemetry

    private void show(double now, String intakeProblem)
    {
        if (now - lastShow < TELEMETRY_PERIOD_S) return;
        lastShow = now;
        int[] c = cell(distCm, testRpm);
        String state = !wheelOn && gamepad1.left_trigger <= 0.5 ? "arret" : shooter.ready() ? "PRET" : "monte";
        telemetry.addLine(String.format(Locale.ROOT, "DIST %.2f m | cible %d | mesure %.0f tr/min | %s | batt %.2f V",
                distCm / 100.0, testRpm, shooter.rpm(), state, shooter.batteryVolts()));
        if (intakeProblem != null) telemetry.addLine("!! INTAKE ABSENT : " + intakeProblem);
        telemetry.addLine(String.format(Locale.ROOT, "Ici : %s | tirs detectes %d", rateText(c), shooter.shots() - shotsBase));
        telemetry.addLine("Conseil : " + advice(c));
        TreeMap<Integer, int[]> m = scores.get(distCm);
        if (m != null)
            for (Map.Entry<Integer, int[]> e : m.entrySet())
                if (balls(e.getValue()) > 0)
                    telemetry.addLine(String.format(Locale.ROOT, "  %s%d : %s", e.getKey() == testRpm ? ">" : " ", e.getKey(), rateText(e.getValue())));
        Proposal p = propose(distCm);
        telemetry.addLine(p == null ? "Proposition : aucune" : "Proposition : " + p.rpm + " tr/min (" + p.describe() + ")");
        telemetry.addLine("TABLE : " + javaLine());
        telemetry.addLine("> " + lastMsg);
        telemetry.addLine("D-pad H/B dist +/-0,25 | D-pad D/G +/-50 | R1 roue | L2 tir | A dedans X court B long | L1 annule | Y enregistre");
        telemetry.update();
    }
}
