/*******************************************************************************
 *
 * File        : TurretCalibration.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : Turret calibration bench (12/12/2026): motor direction, encoder direction, reduction measured
 *               between the stops, kP of the PidRBL. Logged like the Mecanum TeleOp. No drivetrain.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.calibration;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.LoopProfiler;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FIRST.utils.EdgeDetector;
import org.firstinspires.ftc.LyonLib.FTC.hardware.HubBulkCache;
import org.firstinspires.ftc.LyonLib.FTC.logging.GeneralTelemetry;
import org.firstinspires.ftc.LyonLib.FTC.utils.VoltageCompensator;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.RobotParams;
import org.firstinspires.ftc.teamcode.logging.LogFactory;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;

import java.util.Locale;

/**
 * Turret calibration, logged like the Mecanum TeleOp: one WPILOG per run (LogFactory, session "TurretCalib"), one
 * cycle per loop (beginCycle ... flush), loop profiler, battery, gamepad 1, hub bulk reads. It drives the turret
 * through the MATCH class {@link Turret} (calibration mode: settings changeable at runtime), so what is tested here
 * is the match code. Robot powered on with the turret in the robot axis (0, against its stop).
 *
 * <h2>Gamepad 1</h2>
 * <ul>
 *   <li>D-pad right / left HELD: open loop +{@link #CAL_POWER} / -{@link #CAL_POWER} (release = stop). No limit: the
 *       operator watches the turret.</li>
 *   <li>Square (x): invert the MOTOR direction. Circle (b): invert the ENCODER direction.</li>
 *   <li>L1: "the turret is against the PI stop now": measures the reduction (ticks between the stops) and applies it.</li>
 *   <li>SHARE held 1 s: zero here (turret in the robot axis).</li>
 *   <li>Cross (a) / Triangle (y): go to 0 / PI with the PidRBL (as in a match). D-pad up / down: kP + / - {@link #KP_STEP}.
 *       R1: maximum power 0.2 -> 0.3 -> 0.4 -> 0.5 (speed limit; the overshoot must stay under the margin).</li>
 * </ul>
 *
 * <h2>Log keys</h2>
 * {@code Calib/Kp}, {@code Calib/MotorReversed}, {@code Calib/EncoderReversed}, {@code Calib/Reduction},
 * {@code Calib/Manual}, plus {@code Mech/Turret/...} (angle, speed, target, power, stall), {@code General/...} and
 * {@code Loop/...}. Every setting change and every move result: event {@code Calib}.
 */
@TeleOp(name = "Calib - Tourelle", group = "calibration")
public class TurretCalibration extends LinearOpMode
{
    /** Open-loop power of the D-pad (low: the turret may reach a stop). */
    public static final double CAL_POWER = 0.2;
    public static final double KP_STEP = 0.25, KP_MIN = 0.25, KP_MAX = 5.0;
    private static final double[] MAX_POWERS = {0.2, 0.3, 0.4, 0.5};
    /** Move result: "reached" within REACHED_DEG, result reported RESULT_AFTER_S after the button. */
    private static final double REACHED_DEG = 2.0, RESULT_AFTER_S = 2.0;

    @Override
    public void runOpMode()
    {
        RobotParams params = RobotParams.loadDefault();
        RobotConfig cfg = RobotConfig.from(params);
        LogFactory.Session session = LogFactory.open(params, "TurretCalib");
        RealtimeLogger log = session.logger;
        LoopProfiler profiler = new LoopProfiler("Loop", cfg.safetyLoopMaxMs);
        HubBulkCache bulk = HubBulkCache.enable(hardwareMap);
        VoltageCompensator vc = new VoltageCompensator(hardwareMap);
        Turret turret = new Turret(true);

        EdgeDetector eSq = new EdgeDetector(), eCi = new EdgeDetector(), eL1 = new EdgeDetector();
        EdgeDetector eR1 = new EdgeDetector();
        EdgeDetector eUp = new EdgeDetector(), eDown = new EdgeDetector(), eA = new EdgeDetector(), eY = new EdgeDetector();
        long backSinceNs = -1;
        long lastTelemetryNs = 0;
        String encVerdict = "(maintenir D-pad droite)";
        String measured = "pas encore mesuree";
        String result = "aucun essai";
        // current move (Cross / Triangle)
        double moveT0 = -1, moveStart = 0, moveTarget = 0, overshoot = 0, reachedAt = -1;

        try
        {
            turret.init(hardwareMap, cfg, log);
            log.event("Calib", "init, journal : " + session.describe());
            log.flush();
            while (opModeInInit())
            {
                bulk.clear();
                telemetry.addLine("=== CALIB TOURELLE ===");
                telemetry.addLine("Tourelle DANS L'AXE du robot (butee 0) avant PLAY.");
                telemetry.addLine(String.format(Locale.ROOT, "Ticks encodeur %d (0 = zero pris a l'allumage)", turret.getRawTicks()));
                telemetry.addLine(String.format(Locale.ROOT, "Batterie %.2f V", vc.getVoltage()));
                telemetry.addLine("Journal : " + session.describe());
                telemetry.update();
                sleep(50);
            }
            log.event("State", "START");

            while (opModeIsActive())
            {
                double now = System.nanoTime() * 1e-9;
                profiler.startCycle();
                log.beginCycle();
                bulk.clear();

                // ---- 1-2. Directions ----
                if (eSq.rising(gamepad1.x))
                {
                    turret.setMotorReversed(!turret.isMotorReversed());
                    log.event("Calib", "MOTOR_REVERSED = " + turret.isMotorReversed());
                }
                if (eCi.rising(gamepad1.b))
                {
                    turret.setEncoderReversed(!turret.isEncoderReversed());
                    log.event("Calib", "ENCODER_REVERSED = " + turret.isEncoderReversed());
                    encVerdict = "(refaire l'essai D-pad droite)";
                }
                double manual = gamepad1.dpad_right ? CAL_POWER : gamepad1.dpad_left ? -CAL_POWER : Double.NaN;
                if (!Double.isNaN(manual)) { turret.setManualPower(manual); moveT0 = -1; }
                else if (Double.isNaN(turret.getTargetRad())) turret.setManualPower(Double.NaN);
                if (gamepad1.dpad_right && Math.abs(turret.getSpeedRadS()) > Math.toRadians(5))
                    encVerdict = turret.getSpeedRadS() > 0 ? "OK (l'angle augmente)" : "INVERSE : appuie Rond";

                // ---- 3. Reduction between the stops ----
                if (eL1.rising(gamepad1.left_bumper))
                {
                    double r = 2.0 * Math.abs(turret.getRawTicks()) / Turret.TICKS_PER_MOTOR_REV; // ticks for PI = half a turn
                    if (r >= 5 && r <= 200)
                    {
                        turret.setReduction(r);
                        measured = String.format(Locale.ROOT, "%.2f (code %.2f, ecart %+.0f %%)", r, Turret.REDUCTION, (r / Turret.REDUCTION - 1) * 100);
                        log.event("Calib", "reduction mesuree " + measured + ", ticks " + turret.getRawTicks());
                    }
                    else measured = String.format(Locale.ROOT, "REFUSEE (%.2f) : zero fait en butee 0 ? tourelle en butee PI ?", r);
                }

                // SHARE held 1 s: zero here
                if (gamepad1.back)
                {
                    if (backSinceNs < 0) backSinceNs = System.nanoTime();
                    else if (backSinceNs != Long.MAX_VALUE && System.nanoTime() - backSinceNs > 1_000_000_000L)
                    {
                        turret.zeroHere();
                        moveT0 = -1;
                        backSinceNs = Long.MAX_VALUE;
                    }
                }
                else backSinceNs = -1;

                // ---- 4. kP and moves ----
                if (eUp.rising(gamepad1.dpad_up)) { turret.setKp(Math.min(KP_MAX, turret.getKp() + KP_STEP)); log.event("Calib", "kP = " + turret.getKp()); }
                if (eDown.rising(gamepad1.dpad_down)) { turret.setKp(Math.max(KP_MIN, turret.getKp() - KP_STEP)); log.event("Calib", "kP = " + turret.getKp()); }
                if (eR1.rising(gamepad1.right_bumper))
                {
                    int i = 0;
                    while (i < MAX_POWERS.length && MAX_POWERS[i] <= turret.getMaxPower() + 1e-9) i++;
                    turret.setMaxPower(MAX_POWERS[i % MAX_POWERS.length]);
                    log.event("Calib", "MAX_POWER = " + turret.getMaxPower());
                }
                boolean goFront = eA.rising(gamepad1.a), goBack = eY.rising(gamepad1.y);
                if (goFront || goBack)
                {
                    turret.goTo(goFront ? Turret.FRONT_RAD : Turret.BACK_RAD);
                    moveT0 = now;
                    moveStart = turret.getAngleRad();
                    moveTarget = turret.getTargetRad();
                    overshoot = 0;
                    reachedAt = -1;
                }

                turret.periodic(now);

                if (moveT0 >= 0)
                {
                    double err = turret.getAngleRad() - moveTarget;
                    double dir = Math.signum(moveTarget - moveStart);
                    overshoot = Math.max(overshoot, dir * err);
                    if (reachedAt < 0 && Math.abs(err) < Math.toRadians(REACHED_DEG)) reachedAt = now;
                    if (now - moveT0 >= RESULT_AFTER_S)
                    {
                        result = String.format(Locale.ROOT, "kP %.2f, Pmax %.1f -> %.0f deg : %s | depassement %.1f deg%s | erreur a %.0f s %.1f deg%s",
                                turret.getKp(), turret.getMaxPower(), Math.toDegrees(moveTarget),
                                reachedAt >= 0 ? String.format(Locale.ROOT, "a 2 deg en %.2f s", reachedAt - moveT0) : "2 deg JAMAIS atteint",
                                Math.toDegrees(overshoot), overshoot >= Turret.MARGIN_RAD ? " (BUTEE TOUCHEE : baisser Pmax)" : "", RESULT_AFTER_S, Math.toDegrees(err), turret.isStalled() ? " | BLOQUEE" : "");
                        log.event("Calib", result);
                        moveT0 = -1;
                    }
                }

                log.log("Calib/Kp", turret.getKp());
                log.log("Calib/MotorReversed", turret.isMotorReversed());
                log.log("Calib/EncoderReversed", turret.isEncoderReversed());
                log.log("Calib/Reduction", turret.getReduction());
                log.log("Calib/MaxPower", turret.getMaxPower());
                log.log("Calib/Manual", Double.isNaN(manual) ? 0.0 : manual);
                GeneralTelemetry.logMatch(log, GeneralTelemetry.MatchPhase.TELEOP, vc.getVoltage());
                GeneralTelemetry.logGamepad(log, "Gamepad1", gamepad1);

                long nowNs = System.nanoTime();
                if (nowNs - lastTelemetryNs >= 100_000_000L)
                {
                    lastTelemetryNs = nowNs;
                    telemetry.addLine(String.format(Locale.ROOT, "ANGLE %.1f deg | vitesse %+.0f deg/s | puissance %+.2f | ticks %d",
                            turret.getOrientationDeg(), Math.toDegrees(turret.getSpeedRadS()), turret.getPower(), turret.getRawTicks()));
                    if (turret.isStalled()) telemetry.addLine("! BLOQUEE : moteur coupe (rappuyer Croix / Triangle)");
                    telemetry.addLine("1. SENS MOTEUR : maintiens D-pad DROITE -> sens DIRECT (anti-horaire vu de dessus). Sinon CARRE.");
                    telemetry.addLine("2. SENS ENCODEUR (pendant D-pad droite) : " + encVerdict);
                    telemetry.addLine("3. REDUCTION : D-pad droite jusqu'a la butee PI, puis L1 : " + measured);
                    telemetry.addLine("   (SHARE 1 s = zero ici, tourelle dans l'axe)");
                    telemetry.addLine(String.format(Locale.ROOT, "4. kP %.2f (D-pad haut/bas) | Pmax %.1f (R1) | CROIX = 0, TRIANGLE = PI", turret.getKp(), turret.getMaxPower()));
                    telemetry.addLine("   " + result);
                    telemetry.addLine("A COPIER dans Turret.java :");
                    telemetry.addLine(String.format(Locale.ROOT, "  MOTOR_REVERSED = %s; ENCODER_REVERSED = %s;", turret.isMotorReversed(), turret.isEncoderReversed()));
                    telemetry.addLine(String.format(Locale.ROOT, "  KP = %.2f; MAX_POWER = %.1f; REDUCTION = %.2f;", turret.getKp(), turret.getMaxPower(), turret.getReduction()));
                    telemetry.addLine("  CALIBRATED = true;");
                    telemetry.addLine(String.format(Locale.ROOT, "Batterie %.2f V | boucle %.1f ms", vc.getVoltage(), profiler.getLastPeriodMs()));
                    telemetry.update();
                }

                profiler.endCycle(log);
                log.flush();
            }
        }
        finally
        {
            turret.stop();
            bulk.disable();
            log.event("State", "STOP");
            log.flush();
            session.close();
        }
    }
}
