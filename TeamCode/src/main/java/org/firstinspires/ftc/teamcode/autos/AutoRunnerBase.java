/*******************************************************************************
 *
 * File        : AutoRunnerBase.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : Shared logic of the COMPETITION autonomous (AutoCompetition) and of the test tool
 *               (AutoSequence): choice at INIT, re-localization X, checks, execution, campaign report,
 *               pose hand-off to the TeleOp.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.autos;

import org.firstinspires.ftc.LyonLib.FIRST.localization.PoseHandoff;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.CampaignReport;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.LyonLib.FIRST.config.ParamStore;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.LoopProfiler;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.SequenceCatalog;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.SequenceRunner;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.SimMecanumPlant;
import org.firstinspires.ftc.LyonLib.FIRST.utils.EdgeDetector;
import org.firstinspires.ftc.teamcode.config.ConfigLock;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.RobotParams;
import org.firstinspires.ftc.LyonLib.FTC.hardware.HubBulkCache;
import org.firstinspires.ftc.teamcode.mechanisms.MechanismSet;
import org.firstinspires.ftc.teamcode.logging.LogFactory;
import org.firstinspires.ftc.teamcode.safety.SafetyKit;
import org.firstinspires.ftc.teamcode.subsystems.RobotFactory;
import org.firstinspires.ftc.LyonLib.FTC.trajectory.FtcTrajectoryAssets;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Operator flow: INIT (robot STILL: the IMU calibrates), D-pad UP/DOWN chooses the routine, place the robot on the
 * jig at the displayed start pose, X = re-localization, wait for "PRET", START. STOP or any gamepad input = stop.
 * Changing the choice cancels the re-localization (press X again).
 *
 * <h2>Lifecycle (FTC iterative OpMode)</h2>
 * <ul>
 *   <li>{@code init()}: configuration snapshot + lock, WPILOG session, bulk reads, localizer (pose 0, robot still),
 *       motors, catalog of routines.</li>
 *   <li>{@code init_loop()}: menu navigation; on X the localizer is reset to the routine's start pose; the routine
 *       is (re)built and checked by {@link AutoBuilder}; telemetry shows "PRET" or the refusal reason.</li>
 *   <li>{@code loop()}: every cycle reads the pose (feeding wheel speeds first if the EKF is selected), calls
 *       {@code SequenceRunner.step}, applies the powers (or the SimMecanumPlant in dry-run mode, motors forced to 0),
 *       stores the pose for the TeleOp, logs and profiles the loop.</li>
 *   <li>{@code stop()}: motors 0, campaign report line, log closed, bulk caching disabled.</li>
 * </ul>
 * Starting is refused (robot stays still) if the routine is not ready, if X was not pressed, or if the robot was
 * moved after X.
 */
public abstract class AutoRunnerBase extends OpMode
{
    /** true: match autonomous (never a dry run, battery judged under load). */
    protected abstract boolean competition();
    protected abstract String title();

    private RobotParams params;
    private RobotConfig cfg;
    private LogFactory.Session session;
    private RealtimeLogger log;
    private LoopProfiler profiler;
    private HubBulkCache bulk;
    private RobotFactory.Localization loc;
    private final DcMotorEx[] m = new DcMotorEx[4];
    private boolean simulate;
    private SimMecanumPlant plant;
    private AutoBuilder builder;
    private MechanismSet mech;   // C1: game mechanisms, created BEFORE the routines (they register the named commands)

    private AutoBuilder.Built built;
    private String refusal = null, configProblem = null;
    private List<SequenceCatalog.Entry> catalog = new ArrayList<>();
    private int sel = 0;
    private final EdgeDetector eUp = new EdgeDetector(), eDown = new EdgeDetector(), eX = new EdgeDetector();
    private boolean recaled = false, started = false, reported = false;
    private double battery = 12.0, lastNow = Double.NaN;
    private long lastBatteryNs = 0, lastTelemetryNs = 0;
    private String reportLine = "";
    /** C1 (competition): problems found at INIT or at START that are displayed instead of refusing the run. */
    private final List<String> initWarnings = new ArrayList<>();
    private String lastError = null;     // C1: last exception caught in loop() (competition only)
    private int errorCount = 0;

    @Override
    public void init()
    {
        params = RobotParams.loadDefault();
        cfg = RobotConfig.from(params);
        simulate = !competition() && cfg.followSimulate;
        session = LogFactory.open(params, title().replace(' ', '_') + (simulate ? "_Sim" : ""));
        log = session.logger;
        profiler = new LoopProfiler("Loop", cfg.safetyLoopMaxMs);
        if (!ConfigLock.allowMotion(cfg, telemetry, ConfigLock.Kind.AUTONOMOUS))
        {
            // C1: in a match an invalid file is reported, not blocking (the values in effect are those read)
            if (competition()) initWarnings.add("configuration invalide : valeurs du fichier utilisees telles quelles");
            else configProblem = "configuration invalide (lancer Tool - ConfigCheck)";
        }

        String[] names = {cfg.frontLeftName, cfg.frontRightName, cfg.rearLeftName, cfg.rearRightName};
        boolean[] rev = {cfg.frontLeftReversed, cfg.frontRightReversed, cfg.rearLeftReversed, cfg.rearRightReversed};
        for (int i = 0; i < 4; i++)
        {
            m[i] = hardwareMap.get(DcMotorEx.class, names[i]);
            m[i].setDirection(rev[i] ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            m[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m[i].setPower(0);
        }
        bulk = HubBulkCache.enable(hardwareMap);
        loc = RobotFactory.buildLocalization(hardwareMap, cfg, log, competition()); // C1: fail-soft sensor init in a match
        loc.init(new Pose2d(), System.nanoTime() * 1e-9); // robot STILL (IMU calibration)
        if (loc.pinpoint.GetInitWarning() != null) initWarnings.add(loc.pinpoint.GetInitWarning()); // C1: shown, not blocking
        PoseHandoff.clear();

        mech = new MechanismSet(hardwareMap, cfg, log);
        builder = new AutoBuilder(hardwareMap, cfg, log, competition());
        catalog = builder.catalog();
        if (catalog.isEmpty() && configProblem == null)
            configProblem = "aucun autonome ni chemin trouve (assets pathplanner/ ni " + FtcTrajectoryAssets.SDCARD_DIR + ")";
        sel = SequenceCatalog.indexOf(catalog, cfg.autoSequence);
        if (!catalog.isEmpty()) select(catalog.get(sel));
        log.event("State", "INIT " + title() + (simulate ? " (A VIDE)" : ""));
    }

    private void select(SequenceCatalog.Entry e)
    {
        built = builder.build(e);
        recaled = false;
        plant = null;
        if (built.problem == null && simulate)
        {
            plant = new SimMecanumPlant(built.startPose);
            plant.kS = Math.max(0.0, cfg.ffKS); plant.kV = cfg.ffKV; plant.lever = builder.lever;
            plant.lateralEfficiency = 1.0 / cfg.followStrafeGain; // P2: dry run sees the measured strafing loss
            if (cfg.ffKA > 0) plant.tau = cfg.ffKA / cfg.ffKV;
            recaled = true;
        }
    }

    private String problem()
    {
        if (configProblem != null) return configProblem;
        if (built == null) return "aucun autonome";
        return built.problem;
    }

    /**
     * Current pose. With the EKF, the wheel speeds (motor encoders, ticks/s * circumference / ticks per rev = m/s) are
     * fed to the filter BEFORE its update (prediction input). In dry-run mode the simulated pose is returned, but the
     * real sensors are still read so their health keeps being checked.
     */
    private Pose2d currentPose(double now)
    {
        if (loc.isEkf())
        {
            double k = cfg.wheelCircumference / cfg.wheelTicksPerRev;
            loc.feedWheelSpeeds(m[0].getVelocity() * k, m[1].getVelocity() * k, m[2].getVelocity() * k, m[3].getVelocity() * k);
        }
        Pose2d real = loc.localizer.Update(now);
        return simulate && plant != null ? plant.pose() : real;
    }

    private void readBattery()
    {
        if (System.nanoTime() - lastBatteryNs > 200_000_000L) { battery = SafetyKit.batteryVoltage(hardwareMap); lastBatteryNs = System.nanoTime(); }
    }

    @Override
    public void init_loop()
    {
        bulk.clear();
        double now = System.nanoTime() * 1e-9;
        if (!catalog.isEmpty())
        {
            boolean up = eUp.rising(gamepad1.dpad_up), down = eDown.rising(gamepad1.dpad_down);
            if (up || down)
            {
                sel = (sel + (down ? 1 : catalog.size() - 1)) % catalog.size();
                select(catalog.get(sel));
            }
        }
        Pose2d p = currentPose(now);
        readBattery();
        String problem = problem();
        if (problem == null && !simulate && eX.rising(gamepad1.x))
        {
            loc.localizer.ResetPos(built.startPose);
            recaled = true;
            log.event("Auto", "recalage sur la pose de depart " + fmt(built.startPose));
            p = built.startPose;
        }
        refusal = problem != null ? problem : !recaled ? "poser le robot au gabarit puis CARRE" : built.seq.precheck(p, battery, loc.pinpoint.IsReady());
        if (recaled && !simulate && refusal != null && refusal.startsWith("pose")) recaled = false;
        if (competition() && problem == null && refusal != null) refusal = "AVERTISSEMENT (l'autonome partira quand meme) : " + refusal;

        if (System.nanoTime() - lastTelemetryNs > 100_000_000L)
        {
            lastTelemetryNs = System.nanoTime();
            telemetry.addLine("=== " + title() + (simulate ? " (A VIDE, moteurs coupes)" : "") + " ===");
            telemetry.addLine("D-pad HAUT/BAS : choisir (" + (catalog.isEmpty() ? 0 : sel + 1) + "/" + catalog.size() + ")");
            for (int k = Math.max(0, sel - 2); k < Math.min(catalog.size(), sel + 3); k++)
                telemetry.addLine((k == sel ? " >> " : "    ") + catalog.get(k).display());
            if (built != null && built.problem == null)
            {
                double dur = AutoBuilder.plannedDuration(built, cfg.followTimeScale);
                telemetry.addLine(String.format(Locale.ROOT, "Depart %s | chemins %.1f s%s", fmt(built.startPose), dur,
                        competition() && dur > 30 ? "  ATTENTION > 30 s" : ""));
                int shown = 0;
                for (String n : built.notes) { if (++shown > 8) { telemetry.addLine("  ..."); break; } telemetry.addLine("  " + n); }
            }
            telemetry.addLine(String.format(Locale.ROOT, "Pose lue %s | batterie %.2f V%s", fmt(p), battery,
                    battery < cfg.safetyBatteryMinRun ? " (FAIBLE)" : ""));
            if (competition())
            {
                for (String w : initWarnings) telemetry.addLine("! " + w);
                if (built != null) for (String w : built.warnings) telemetry.addLine("! " + w);
                for (String w : mech.problems()) telemetry.addLine("! " + w);
                telemetry.addLine(problem != null ? "IMPOSSIBLE : " + problem
                        : refusal == null ? ">>> PRET : START" : refusal);
            }
            else telemetry.addLine(refusal == null ? ">>> PRET : START. Toute touche de la manette ARRETE le robot." : "PAS PRET : " + refusal);
            telemetry.update();
        }
    }

    @Override
    public void loop()
    {
        if (!competition()) { loopBody(); return; }
        // C1: last safety net of the match autonomous. Any exception outside the sequence (sensor read, I2C, logging,
        // telemetry) is caught: motors at zero for this cycle, error displayed and logged, the next cycle runs normally.
        try { loopBody(); }
        catch (RuntimeException ex)
        {
            errorCount++;
            String e = ex.getClass().getSimpleName() + " : " + ex.getMessage();
            for (DcMotorEx d : m) if (d != null) d.setPower(0);
            try { if (!e.equals(lastError)) log.event("Error", "Auto : " + e); log.flush(); } catch (RuntimeException ignored) { }
            lastError = e;
            telemetry.addLine("! ERREUR x" + errorCount + " : " + e);
            telemetry.update();
        }
    }

    private void loopBody()
    {
        profiler.startCycle();
        log.beginCycle();
        bulk.clear();
        double now = System.nanoTime() * 1e-9;
        Pose2d pose = currentPose(now);
        readBattery();
        boolean anyInput = SafetyKit.anyInput(gamepad1, gamepad2, cfg.safetyInputAbortThreshold);
        boolean sensorOk = loc.pinpoint.IsReady();
        double[] power = new double[4];
        SequenceRunner seq = built == null ? null : built.seq;

        if (!started)
        {
            started = true;
            if (competition() && problem() == null)
            {
                // C1: a match autonomous ALWAYS starts when a routine exists. No X: the robot is assumed to be on the
                // start pose (the team placed it there). Any other pre-check result is only displayed and logged.
                if (!recaled)
                {
                    loc.localizer.ResetPos(built.startPose);
                    pose = built.startPose.copy();
                    initWarnings.add("pas de recalage (CARRE) : pose supposee = depart " + fmt(built.startPose));
                }
                String why = seq.precheck(pose, battery, sensorOk);
                if (why != null) initWarnings.add("au depart : " + why);
                for (String w : initWarnings) log.event("Warning", "Auto : " + w);
                refusal = null;
                seq.start(now, pose);
            }
            else
            {
                String why = problem() != null ? problem() : !recaled ? "pas de recalage (CARRE)" : seq.precheck(pose, battery, sensorOk);
                refusal = why;
                if (why != null) log.event("Auto", "REFUS au depart : " + why);
                else seq.start(now, pose);
            }
        }
        if (refusal == null && seq != null)
        {
            if (competition())
            {
                // C1: an unexpected exception (sensor, I2C, mechanism action) must not end the autonomous: this cycle is
                // skipped with the motors at zero, the error is displayed and logged, and the next cycle tries again.
                try { power = seq.step(now, pose, battery, anyInput, sensorOk, profiler.getLastPeriodMs()); }
                catch (RuntimeException ex)
                {
                    errorCount++;
                    String e = ex.getClass().getSimpleName() + " : " + ex.getMessage();
                    if (!e.equals(lastError)) log.event("Error", "Auto : " + e);
                    lastError = e;
                    power = new double[4];
                }
            }
            else power = seq.step(now, pose, battery, anyInput, sensorOk, profiler.getLastPeriodMs());
        }
        if (simulate)
        {
            if (plant != null && !Double.isNaN(lastNow)) plant.step(power, Math.min(0.05, now - lastNow), battery);
            for (DcMotorEx d : m) d.setPower(0); // motors ALWAYS off in dry-run mode
        }
        else for (int i = 0; i < 4; i++) m[i].setPower(power[i]);
        mech.periodic(now); // mechanisms run every loop (their named commands are driven by the sequence)
        lastNow = now;
        if (!simulate) PoseHandoff.store(pose, title()); // last stored pose = end pose, even on STOP

        if (!reported && seq != null && (seq.getPhase() == SequenceRunner.Phase.DONE || seq.getPhase() == SequenceRunner.Phase.STOPPED || refusal != null))
        {
            reported = true;
            report(seq.getPhase() == SequenceRunner.Phase.STOPPED ? seq.getMessage() : refusal);
        }

        if (simulate) log.logPose("Follow/SimPose", pose); // sensor poses are logged by the localizer (single owner)
        log.log("Follow/Simulate", simulate);
        log.log("Power/BatteryV", battery);
        if (cfg.hasMotorEncoders)
        {
            double k = cfg.wheelCircumference / cfg.wheelTicksPerRev;
            log.log("Follow/WheelMeasMps", new double[] {m[0].getVelocity() * k, m[1].getVelocity() * k, m[2].getVelocity() * k, m[3].getVelocity() * k});
        }
        if (System.nanoTime() - lastTelemetryNs > 100_000_000L)
        {
            lastTelemetryNs = System.nanoTime();
            telemetry.addLine("=== " + title() + " : " + (built == null ? "-" : built.entry.label) + (simulate ? " (A VIDE)" : "") + " === " + (seq == null ? "-" : seq.getPhase()));
            telemetry.addLine(refusal != null ? "REFUS : " + refusal : seq.getMessage());
            if (seq != null)
            {
                List<SequenceRunner.PathResult> rs = seq.getResults();
                for (int i = Math.max(0, rs.size() - 4); i < rs.size(); i++)
                {
                    SequenceRunner.PathResult r = rs.get(i);
                    telemetry.addLine(String.format(Locale.ROOT, "%s %s : suivi max %.0f mm, travers %.0f mm | final %.1f mm %.2f deg",
                            r.name, r.result, r.maxErrMm, r.maxCrossMm, r.finalMm, r.finalDeg));
                }
                if (seq.getLapCount() > 0) telemetry.addLine("Tour " + Math.max(0, seq.getLap()) + "/" + seq.getLapCount());
            }
            telemetry.addLine(reportLine);
            if (competition())
            {
                // C1: everything that went wrong, without ever stopping
                if (built != null && built.safety.getWarningCount() > 0) telemetry.addLine("! securite : " + built.safety.getLastWarning());
                if (seq != null) { List<String> w = seq.getWarnings(); if (!w.isEmpty()) telemetry.addLine("! " + w.size() + " etape(s) en echec, derniere : " + w.get(w.size() - 1)); }
                for (String w : initWarnings) telemetry.addLine("! " + w);
                if (lastError != null) telemetry.addLine("! ERREUR x" + errorCount + " : " + lastError);
                for (String w : mech.problems()) telemetry.addLine("! " + w);
            }
            telemetry.addLine(String.format(Locale.ROOT, "Pose %s | batterie %.2f V", fmt(pose), battery));
            telemetry.update();
        }
        profiler.endCycle(log);
        log.flush();
    }

    private void report(String remark)
    {
        if (built == null || built.seq == null) return;
        int run = CampaignReport.append(params.reportDir(), ParamStore.stamp(), built.entry.display(), cfg.followTimeScale, battery, built.seq, remark);
        reportLine = run > 0 ? "essai n " + run + " ajoute a reports/campagne.csv" + (simulate ? " (A VIDE)" : "") : "ECHEC d'ecriture de campagne.csv";
        log.event("Auto", reportLine);
    }

    @Override
    public void stop()
    {
        for (DcMotorEx d : m) if (d != null) d.setPower(0);
        if (mech != null) mech.stop();
        if (bulk != null) bulk.disable();
        if (!reported && started && built != null && built.seq != null) report("STOP du Driver Station");
        log.event("State", "STOP " + (built == null || built.seq == null ? "" : built.seq.getPhase() + " " + built.seq.getMessage()));
        session.close();
    }

    static String fmt(Pose2d p)
    {
        return String.format(Locale.ROOT, "(%.3f ; %.3f ; %.1f deg)", p.xMeters, p.yMeters, Math.toDegrees(p.headingRadians));
    }
}
