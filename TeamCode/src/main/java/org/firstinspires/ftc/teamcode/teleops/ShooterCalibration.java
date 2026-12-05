package org.firstinspires.ftc.teamcode.calibration;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.LoopProfiler;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FTC.hardware.HubBulkCache;
import org.firstinspires.ftc.LyonLib.FTC.logging.GeneralTelemetry;
import org.firstinspires.ftc.LyonLib.FTC.utils.VoltageCompensator;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.RobotParams;
import org.firstinspires.ftc.teamcode.logging.LogFactory;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;

import java.util.Locale;

/**
 * Shooter calibration bench, logged like the Mecanum TeleOp: one WPILOG per run (LogFactory, directory of the config,
 * session "ShooterCalib"), one cycle per loop (beginCycle ... flush), loop profiler, battery, gamepad 1, hub bulk
 * reads. Robot on blocks or on the floor, nobody in front of the shooter. No drivetrain.
 *
 * <h2>Gamepad 1</h2>
 * <ul>
 *   <li>Cross (a): MAX SPEED test. RUN_WITHOUT_ENCODER, power 1 for 3 s. Gives maxV and the PIDF of the FTC/REV
 *       "Motor PIDF Tuning Guide": F = 32767 / maxV, P = F / 10, I = P / 10. Use a FULL battery.</li>
 *   <li>Circle (b): STEP test at the target for 3 s (closed loop, selected gains): time to 95 %, overshoot, mean /
 *       spread of the error over the last second.</li>
 *   <li>Square (x): RECOVERY test. Wheel at the target; feed balls ONE BY ONE with D-pad up (hold it until the ball
 *       is out). Per ball: dip depth, recovery time (back inside 2 %), delay press -> ball. Triangle (y) ends it.</li>
 *   <li>Triangle (y) outside a test: cycles the gains MATCH MODEL (default: P 23, I 0, kF of the Shooter feedforward
 *       at the target and the battery) -&gt; team (33 / 21) -&gt; computed (after the max speed test).</li>
 *   <li>D-pad right / left: target +/- 100 RPM. Right / left bumper: kP x / : 1.5. D-pad up (outside a test): I on
 *       (= P / 10) / off. Computed gains only (run the max speed test first).</li>
 * </ul>
 *
 * <h2>Log keys</h2>
 * Every cycle: {@code Calib/Phase} (IDLE, MAX, STEP, SPINUP, RECOVERY), {@code Calib/TargetRpm}, {@code Calib/Rpm},
 * {@code Calib/ErrPct}, {@code Calib/Feeder}, {@code Calib/InDip}, {@code Calib/kP|kI|kF}, {@code Calib/UseCalcGains},
 * plus {@code General/...} (battery, mode, gamepad 1) and the loop profiler ({@code Loop/...}).
 * Per ball: {@code Calib/Ball/Index}, {@code DropRpm}, {@code RecoveryMs}, {@code FeedDelayMs}. Every result and every
 * gain change: event {@code Calib}. All speeds are MOTOR RPM (28 ticks per revolution), as in Shooter.
 */
@TeleOp(name = "Calib - Shooter", group = "calibration")
public class ShooterCalibration extends LinearOpMode
{
    private static final double TPR = Shooter.TICKS_PER_REV;
    private static final double TEAM_P = 33, TEAM_F = 21;
    private static final double TELEMETRY_PERIOD_S = 0.1;   // as the TeleOp: telemetry at 10 Hz, the loop runs faster
    /** Ball = speed more than DIP_START_RPM under the baseline; over when back within DIP_END_RPM (one hub step). */
    private static final double DIP_START_RPM = 130, DIP_END_RPM = 43;
    /** The dip is over only after this many consecutive loops back near the baseline (~50 ms). Tuned on WPILOG 112136. */
    private static final int DIP_END_LOOPS = 10;
    /** Baseline smoothing per loop (~5 ms loop -> time constant ~0.5 s). */
    private static final double BASE_ALPHA = 0.01;

    private DcMotorEx motor;
    private DcMotor feeder, intake;
    /** Intake power while feeding (your modified version logged -1 with the feeder). [H] check the direction. */
    // Intake: same command as the feeder, at every moment (as the team's version of this bench): Shooter.intakeFor().
    private RealtimeLogger log;
    private LoopProfiler profiler;
    private HubBulkCache bulk;
    private VoltageCompensator vc;

    private double targetRpm = 3000;
    private double maxV = 0;                     // ticks/s
    private double calcP = 0, calcI = 0, calcF = 0;
    /** Gains used by the tests: 0 = team (33 / 21), 1 = computed by the max speed test, 2 = MATCH model (P 23, I 0, kF
     *  from Shooter.feedforwardF at the target and the battery, as in the match code). Triangle cycles. */
    private int gainMode = 2;
    private static final String[] MODE_NAMES = {"equipe", "calcules", "MODELE match"};
    private double modelF = 0;
    private double feederCmd = 0;
    private boolean inDipLog = false;
    private double lastShow = 0;
    private String logInfo = "";

    private String resMax = "pas encore mesure", resStep = "pas encore mesure", resRec = "pas encore mesure";

    // edge detection
    private boolean pa, pb, px, py, pr, pl, prb, plb, pup;

    @Override
    public void runOpMode()
    {
        RobotParams params = RobotParams.loadDefault();
        RobotConfig cfg = RobotConfig.from(params);
        LogFactory.Session session = LogFactory.open(params, "ShooterCalib");
        log = session.logger;
        logInfo = session.describe();
        profiler = new LoopProfiler("Loop", cfg.safetyLoopMaxMs);
        for (String w : cfg.warnings) log.event("Config", "AVERT : " + w);
        bulk = HubBulkCache.enable(hardwareMap);
        vc = new VoltageCompensator(hardwareMap);

        try
        {
            motor = hardwareMap.get(DcMotorEx.class, Shooter.MOTOR);
            motor.setDirection(DcMotor.Direction.REVERSE);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            coast();
            feeder = hardwareMap.get(DcMotor.class, Shooter.FEEDER);
            feeder.setDirection(DcMotor.Direction.REVERSE);
            feeder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            feeder.setPower(0);
            try
            {
                intake = hardwareMap.get(DcMotor.class, "intakeMotor");
                intake.setDirection(DcMotor.Direction.FORWARD);          // as the Intake mechanism
                intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);     // do not inherit the mode of the last OpMode
                intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                intake.setPower(0);
            }
            catch (RuntimeException e) { intake = null; log.event("Calib", "intake absent : " + e.getMessage()); }
            log.event("Calib", "init, journal : " + logInfo);
            log.flush();

            telemetry.addLine("Calib shooter prete. Personne devant le shooter.");
            telemetry.addLine(String.format(Locale.ROOT, "Batterie %.2f V", vc.getVoltage()));
            telemetry.addLine("Journal : " + logInfo);
            telemetry.update();
            waitForStart();
            log.event("State", "START");

            while (opModeIsActive())
            {
                begin("IDLE");
                boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
                boolean r = gamepad1.dpad_right, l = gamepad1.dpad_left, rb = gamepad1.right_bumper, lb = gamepad1.left_bumper;
                end();   // close the IDLE cycle before a test opens its own cycles

                boolean ran = true;
                if (a && !pa) measureMax();
                else if (b && !pb) stepTest();
                else if (x && !px) recoveryTest();
                else
                {
                    ran = false;
                    if (y && !py)
                    {
                        gainMode = (gainMode + 1) % 3;
                        if (gainMode == 1 && calcF <= 0) gainMode = 2;   // computed gains need the max speed test
                        log.event("Calib", "gains : " + gains());
                    }
                }
                boolean up = gamepad1.dpad_up;
                if (ran) pup = true;   // a D-pad up still held at the end of a test (feeder) must not toggle I
                if (r && !pr) { targetRpm = Math.min(6000, targetRpm + 100); log.event("Calib", "cible " + (int) targetRpm); }
                if (l && !pl) { targetRpm = Math.max(100, targetRpm - 100); log.event("Calib", "cible " + (int) targetRpm); }
                boolean gainChanged = false;
                if (rb && !prb && calcF > 0) { calcP *= 1.5; if (calcI > 0) calcI = calcP / 10.0; gainChanged = true; }
                if (lb && !plb && calcF > 0) { calcP /= 1.5; if (calcI > 0) calcI = calcP / 10.0; gainChanged = true; }
                if (up && !pup && calcF > 0) { calcI = calcI > 0 ? 0 : calcP / 10.0; gainChanged = true; }
                if (gainChanged) log.event("Calib", "gains : " + gains());
                pa = a; pb = b; px = x; py = y; pr = r; pl = l; prb = rb; plb = lb; pup = up;

                show(null, ran);
                idle();
            }
        }
        finally
        {
            if (feeder != null) feeder.setPower(0);
            if (intake != null) intake.setPower(0);
            if (motor != null) coast();
            bulk.disable();
            log.event("State", "STOP");
            log.flush();
            session.close();
        }
    }

    // ------------------------------------------------------------------ cycle logging

    /** Opens a log cycle: bulk cache cleared, one velocity read, every per-cycle signal logged. Returns ticks/s. */
    private double begin(String phase)
    {
        profiler.startCycle();
        log.beginCycle();
        bulk.clear();
        double v = motor.getVelocity();
        double rpm = v * 60.0 / TPR;
        boolean closedLoop = !"IDLE".equals(phase) && !"MAX".equals(phase);
        double target = closedLoop ? targetRpm : 0;
        log.log("Calib/Phase", phase);
        log.log("Calib/TargetRpm", target);
        log.log("Calib/Rpm", rpm);
        log.log("Calib/ErrPct", target > 0 ? 100.0 * (rpm - target) / target : 0);
        log.log("Calib/Feeder", feederCmd);
        log.log("Calib/Intake", intakeCmd);
        log.log("Calib/InDip", inDipLog);
        log.log("Calib/kP", curP());
        log.log("Calib/kI", curI());
        log.log("Calib/kF", curF());
        log.logInt("Calib/GainMode", gainMode);
        GeneralTelemetry.logMatch(log, GeneralTelemetry.MatchPhase.TELEOP, vc.getVoltage());
        GeneralTelemetry.logGamepad(log, "Gamepad1", gamepad1);
        return v;
    }

    /** Commits the cycle. */
    private void end()
    {
        profiler.endCycle(log);
        log.flush();
    }

    private double intakeCmd = 0;

    /** Feeder and intake together: the intake gets the same command as the feeder (Shooter.intakeFor). */
    private void setFeeder(double p)
    {
        feederCmd = p; feeder.setPower(p);
        intakeCmd = Shooter.intakeFor(p);
        if (intake != null) intake.setPower(intakeCmd);
    }

    // ------------------------------------------------------------------ tests

    private void measureMax()
    {
        coast();
        log.event("Calib", "MAX debut, batterie " + fmt(vc.getVoltage()) + " V");
        double v0 = vc.getVoltage();
        motor.setPower(1.0);
        double t0 = now(), vmax = 0;
        while (opModeIsActive() && now() - t0 < 3.0)
        {
            double v = begin("MAX");
            vmax = Math.max(vmax, v);
            end();
            show(String.format(Locale.ROOT, "MESURE VITESSE MAX... %.0f tr/min", v * 60 / TPR), false);
        }
        coast();
        if (vmax <= 0) { resMax = "ECHEC : vitesse nulle (sens du moteur ? branchement ?)"; log.event("Calib", "MAX " + resMax); return; }
        maxV = vmax;
        calcF = 32767.0 / maxV;
        calcP = calcF / 10.0;
        calcI = calcP / 10.0;
        gainMode = 1;
        resMax = String.format(Locale.ROOT,
                "maxV %.0f ticks/s = %.0f tr/min (batterie %.2f V)%n   -> F %.2f  P %.2f  I %.3f  (equipe : P %.0f F %.0f)%n   cible %.0f tr/min = %.0f %% du max",
                maxV, maxV * 60 / TPR, v0, calcF, calcP, calcI, TEAM_P, TEAM_F, targetRpm, 100 * targetTicks() / maxV);
        log.log("Calib/Result/MaxTicksPerS", maxV);
        log.log("Calib/Result/MaxRpm", maxV * 60 / TPR);
        log.log("Calib/Result/MaxBatteryV", v0);
        log.event("Calib", "MAX " + resMax.replace("\n", " "));
        log.flush();
    }

    private void stepTest()
    {
        startVelocity();
        log.event("Calib", "ECHELON debut, cible " + (int) targetRpm + ", " + gains());
        double target = targetTicks();
        double t0 = now(), t95 = -1, vpeak = 0;
        double sum = 0, sum2 = 0; int n = 0;
        while (opModeIsActive() && now() - t0 < 3.0)
        {
            double v = begin("STEP");
            double t = now() - t0;
            if (t95 < 0 && v >= 0.95 * target) t95 = t;
            vpeak = Math.max(vpeak, v);
            if (t >= 2.0) { double e = v - target; sum += e; sum2 += e * e; n++; }
            end();
            show(String.format(Locale.ROOT, "ECHELON... %.0f / %.0f tr/min", v * 60 / TPR, targetRpm), false);
        }
        coast();
        double mean = n > 0 ? sum / n : 0;
        double sd = n > 1 ? Math.sqrt(Math.max(0, sum2 / n - mean * mean)) : 0;
        double overPct = 100 * Math.max(0, vpeak - target) / target;
        resStep = String.format(Locale.ROOT,
                "%s : 95%% en %s, depassement %.1f %%, erreur finale %+.0f tr/min (ecart-type %.0f)",
                gains(), t95 < 0 ? "JAMAIS" : String.format(Locale.ROOT, "%.2f s", t95),
                overPct, mean * 60 / TPR, sd * 60 / TPR);
        log.log("Calib/Result/StepT95S", t95);
        log.log("Calib/Result/StepOvershootPct", overPct);
        log.log("Calib/Result/StepFinalErrRpm", mean * 60 / TPR);
        log.log("Calib/Result/StepStdRpm", sd * 60 / TPR);
        log.event("Calib", "ECHELON " + resStep);
        log.flush();
    }

    private void recoveryTest()
    {
        startVelocity();
        log.event("Calib", "RECUPERATION debut, cible " + (int) targetRpm + ", " + gains());
        double target = targetTicks();
        // wait until at speed (inside 2 % for 0.3 s, at most 4 s)
        double t0 = now(), inSince = -1;
        while (opModeIsActive() && now() - t0 < 4.0)
        {
            double v = begin("SPINUP");
            end();
            if (Math.abs(v - target) <= 0.02 * target) { if (inSince < 0) inSince = now(); if (now() - inSince > 0.3) break; }
            else inSince = -1;
            show("MONTEE EN VITESSE...", false);
        }
        int count = 0; double sumDrop = 0, sumRec = 0, maxDrop = 0, maxRec = 0;
        boolean inDip = false; double tDip = 0, vMin = 0, lastDelay = -1; int okLoops = 0;
        // Ball detection relative to the wheel's OWN steady speed (baseline), not to the target: with a steady offset
        // of a few % and the hub's 20 ticks/s (42.9 RPM) steps, a target-relative threshold counted noise as balls.
        double base = motor.getVelocity();
        final double dipStart = DIP_START_RPM * TPR / 60.0, dipEnd = DIP_END_RPM * TPR / 60.0;
        boolean py2 = true, pUp = false;
        double tPress = -1, sumDelay = 0, maxDelay = 0; int nDelay = 0, noBall = 0;
        while (opModeIsActive())
        {
            double v = begin("RECOVERY");
            double t = now();
            boolean yNow = gamepad1.y;
            if (yNow && !py2) { end(); break; }
            py2 = yNow;
            boolean upNow = gamepad1.dpad_up;
            setFeeder(upNow ? Shooter.FEED_POWER : 0);
            if (upNow && !pUp)
            {
                if (tPress > 0) { noBall++; log.event("Calib", "appui sans balle (" + noBall + ")"); }
                tPress = t;
            }
            pUp = upNow;
            if (!inDip) base += BASE_ALPHA * (v - base);          // slow average of the speed between balls
            if (!inDip && v < base - dipStart)
            {
                inDip = true; tDip = t; vMin = v; lastDelay = -1; okLoops = 0;
                if (tPress > 0) { lastDelay = t - tPress; sumDelay += lastDelay; maxDelay = Math.max(maxDelay, lastDelay); nDelay++; tPress = -1; }
            }
            if (inDip)
            {
                vMin = Math.min(vMin, v);
                okLoops = v >= base - dipEnd ? okLoops + 1 : 0;
                if (okLoops >= DIP_END_LOOPS)
                {
                    inDip = false; count++;
                    double drop = (base - vMin) * 60 / TPR, rec = t - tDip;
                    sumDrop += drop; sumRec += rec; maxDrop = Math.max(maxDrop, drop); maxRec = Math.max(maxRec, rec);
                    log.logInt("Calib/Ball/Index", count);
                    log.log("Calib/Ball/DropRpm", drop);
                    log.log("Calib/Ball/RecoveryMs", 1000 * rec);
                    log.log("Calib/Ball/FeedDelayMs", lastDelay >= 0 ? 1000 * lastDelay : -1);
                    log.event("Calib", String.format(Locale.ROOT, "balle %d : chute %.0f tr/min, recup %.0f ms, delai appui %.0f ms",
                            count, drop, 1000 * rec, lastDelay >= 0 ? 1000 * lastDelay : -1));
                }
            }
            inDipLog = inDip;
            log.log("Calib/BaselineRpm", base * 60 / TPR);
            end();

            String live = String.format(Locale.ROOT, "RECUPERATION : D-pad haut = 1 balle, Triangle = fin%n   %.0f / %.0f tr/min, balles detectees %d",
                    v * 60 / TPR, targetRpm, count);
            if (count > 0) live += String.format(Locale.ROOT, "%n   chute moy %.0f tr/min (max %.0f), recup moy %.0f ms (max %.0f)",
                    sumDrop / count, maxDrop, 1000 * sumRec / count, 1000 * maxRec);
            if (nDelay > 0) live += String.format(Locale.ROOT, "%n   delai appui -> balle moy %.0f ms (max %.0f), appuis sans balle %d",
                    1000 * sumDelay / nDelay, 1000 * maxDelay, noBall);
            show(live, false);
        }
        setFeeder(0);
        inDipLog = false;
        coast();
        resRec = count == 0 ? "aucune balle detectee (chute < 130 tr/min)" : String.format(Locale.ROOT,
                "%s, %.0f tr/min, %d balles : chute moy %.0f tr/min (%.1f %%), max %.0f ; recup moy %.0f ms, max %.0f ms ; delai appui->balle moy %.0f ms, max %.0f, sans balle %d",
                gains(), targetRpm, count, sumDrop / count, 100 * (sumDrop / count) / targetRpm, maxDrop,
                1000 * sumRec / count, 1000 * maxRec, nDelay > 0 ? 1000 * sumDelay / nDelay : 0, 1000 * maxDelay, noBall);
        if (count > 0)
        {
            log.log("Calib/Result/RecBalls", count);
            log.log("Calib/Result/RecMeanDropRpm", sumDrop / count);
            log.log("Calib/Result/RecMaxDropRpm", maxDrop);
            log.log("Calib/Result/RecMeanMs", 1000 * sumRec / count);
            log.log("Calib/Result/RecMaxMs", 1000 * maxRec);
            log.log("Calib/Result/FeedDelayMeanMs", nDelay > 0 ? 1000 * sumDelay / nDelay : -1);
            log.log("Calib/Result/PressesWithoutBall", noBall);
        }
        log.event("Calib", "RECUPERATION " + resRec);
        log.flush();
    }

    // ------------------------------------------------------------------ helpers

    private void startVelocity()
    {
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        modelF = Shooter.feedforwardF(targetTicks(), vc.getVoltage());
        motor.setVelocityPIDFCoefficients(curP(), curI(), 0, curF());
        motor.setVelocity(targetTicks());
    }

    private void coast()
    {
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
    }

    private double targetTicks() { return targetRpm * TPR / 60.0; }

    private String gains()
    {
        if (gainMode == 1) return String.format(Locale.ROOT, "P %.2f I %.3f F %.2f", calcP, calcI, calcF);
        if (gainMode == 2) return String.format(Locale.ROOT, "MODELE P %.0f I 0 F %.2f (cible, batterie)", MODEL_P,
                Shooter.feedforwardF(targetTicks(), vc.getVoltage()));
        return String.format(Locale.ROOT, "equipe P %.0f F %.0f", TEAM_P, TEAM_F);
    }

    private static final double MODEL_P = 23;
    private double curP() { return gainMode == 1 ? calcP : gainMode == 2 ? MODEL_P : TEAM_P; }
    private double curI() { return gainMode == 1 ? calcI : 0; }
    private double curF()
    {
        if (gainMode == 1) return calcF;
        if (gainMode == 2) return modelF > 0 ? modelF : Shooter.feedforwardF(targetTicks(), vc.getVoltage());
        return TEAM_F;
    }

    private static String fmt(double v) { return String.format(Locale.ROOT, "%.2f", v); }

    private static double now() { return System.nanoTime() * 1e-9; }

    /** Telemetry at 10 Hz (as the TeleOp), or at once when {@code force}. */
    private void show(String live, boolean force)
    {
        double t = now();
        if (!force && t - lastShow < TELEMETRY_PERIOD_S) return;
        lastShow = t;
        telemetry.addLine(String.format(Locale.ROOT, "Cible %.0f tr/min | gains : %s | batterie %.2f V", targetRpm, gains(), vc.getVoltage()));
        telemetry.addLine("A vitesse max  B echelon  X recup  Y gains  D-pad G/D cible  bumpers kP x/: 1,5  D-pad haut I on/off");
        telemetry.addLine(intake != null ? String.format(Locale.ROOT, "Feeder %+.1f  intake %+.1f", feederCmd, intakeCmd)
                : "!! INTAKE ABSENT (nom 'intakeMotor' ?) : les balles n'arriveront pas au feeder");
        if (live != null) telemetry.addLine(">> " + live);
        telemetry.addLine("MAX   : " + resMax);
        telemetry.addLine("ECHEL : " + resStep);
        telemetry.addLine("RECUP : " + resRec);
        telemetry.addLine(String.format(Locale.ROOT, "Boucle %.1f ms (max %.1f) | journal : %s",
                profiler.getLastPeriodMs(), profiler.getMaxPeriodMs(), logInfo));
        telemetry.update();
    }
}
