/*******************************************************************************
 *
 * File        : MecanumTeleOp.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : COMPETITION field-centric mecanum TeleOp: fused pose, pose taken over from the autonomous,
 *               driver-forward re-zero, game mechanisms, WPILOG logging. Never stops on an error (C1).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.teleops;

import org.firstinspires.ftc.LyonLib.FIRST.localization.PoseHandoff;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.LyonLib.FIRST.drive.DriveIO;
import org.firstinspires.ftc.LyonLib.FIRST.drive.WheelIO;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.LoopProfiler;
import org.firstinspires.ftc.LyonLib.FTC.utils.VoltageCompensator;
import org.firstinspires.ftc.LyonLib.FIRST.localization.RobotLocalizer;


import org.firstinspires.ftc.LyonLib.FTC.logging.GeneralTelemetry;
import org.firstinspires.ftc.teamcode.config.ConfigLock;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.RobotParams;
import org.firstinspires.ftc.teamcode.logging.LogFactory;
import org.firstinspires.ftc.teamcode.subsystems.RobotFactory;
import org.firstinspires.ftc.LyonLib.FIRST.utils.EdgeDetector;
import org.firstinspires.ftc.LyonLib.FTC.localization.OTOS;
import org.firstinspires.ftc.LyonLib.FTC.hardware.HubBulkCache;
import org.firstinspires.ftc.teamcode.mechanisms.MechanismSet;
import org.firstinspires.ftc.teamcode.mechanisms.RobotPose;
import org.firstinspires.ftc.teamcode.mechanisms.BiobuzzField;

import org.firstinspires.ftc.LyonLib.FTC.localization.OdometryWithPinpoint;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainSubsystem;

/**
 * Field-centric mecanum TeleOp. Wires four {@link DcMotorWheelIO} into a
 * {@link MecanumDriveIO}, and the localization stack (Pinpoint dead-wheel
 * odometry + OTOS, fused by {@link RobotLocalizer} into the platform-agnostic
 * {@link DrivetrainSubsystem}).
 * The subsystem drives field-centric using the fused pose, and everything is
 * logged to a WPILOG on the Control Hub for AdvantageScope.
 *
 * <p>Loop order (LinearOpMode): bulk cache clear -&gt; drivetrain periodic (localizer update, then command) -&gt;
 * logging -&gt; telemetry at 10 Hz -&gt; flush. Field-centric "forward" = driverForward: taken from the autonomous end
 * pose if recent, adjustable at INIT (D-pad) and re-zeroed in match by holding BACK 0.5 s.</p>
 *
 */
@TeleOp(name = "Mecanum TeleOp", group = "drive")
public class MecanumTeleOp extends LinearOpMode {

    // T0.1: reference to the Pinpoint sensor to display ITS pose (pod direction check).
    private OdometryWithPinpoint odo;
    // S1: OTOS read and logged WITHOUT being fused (data for the fusion decision)
    private OTOS otosLog = null;
    // COMP: the jig-return trials (CROSS/CIRCLE) of the development build are removed: those buttons belong to the mechanisms.
    private long lastTelemetryNs = 0;


    private String lastError = null; // C1: last exception caught in the loop
    private int errorCount = 0;

    @Override
    public void runOpMode() {

        // T1 v2: configuration read ONCE (immutable snapshot), then robot assembled by RobotFactory.
        RobotParams params = RobotParams.loadDefault();
        RobotConfig cfg = RobotConfig.from(params);
        ConfigLock.allowMotion(cfg, telemetry, ConfigLock.Kind.TELEOP); // TeleOp allowed, warning if invalid
        DriveIO io = RobotFactory.buildDriveIO(hardwareMap, cfg);
        // T3b: hub bulk reads (one transaction instead of 8 per loop for the motor encoders)
        HubBulkCache bulk = HubBulkCache.enable(hardwareMap);

        // T2: non-blocking T-LOG logger (replaces the old synchronous logger; directory /sdcard/FIRST/lyonlib/logs)
        LogFactory.Session session = LogFactory.open(params, "MecanumTeleOp");
        RealtimeLogger logger = session.logger;
        LoopProfiler profiler = new LoopProfiler("Loop", cfg.safetyLoopMaxMs);
        for (String w : cfg.warnings) logger.event("Config", "AVERT : " + w);
        VoltageCompensator vc = new VoltageCompensator(hardwareMap); //not implemented yet

        RobotFactory.Localization loc = RobotFactory.buildLocalization(hardwareMap, cfg, logger, true); // C1: never stop at init
        RobotLocalizer localizer = loc.localizer;
        odo = loc.pinpoint;

        DrivetrainSubsystem drive = new DrivetrainSubsystem(io, localizer, logger, cfg);
        // C1: game mechanisms (shooter, intake...) declared in mechanisms/Mechanisms.java; same logger, failures isolated
        MechanismSet mech = new MechanismSet(hardwareMap, cfg, logger);
        drive.configureManualSuppliers(
                () -> -gamepad1.left_stick_y,   // avant
                () -> -gamepad1.left_stick_x,   // strafe gauche
                () -> -gamepad1.right_stick_x); // rotation CCW

        // Seed the field origin AND initialise the localization sensors (this
        // calibrates the OTOS IMU, so it must happen during init, not mid-match).
        // G2: take over the autonomous end pose (same app, younger than teleop.autoPoseMaxAgeS)
        Pose2d handed = cfg.teleopAutoPoseMaxAgeS > 0 ? PoseHandoff.take(cfg.teleopAutoPoseMaxAgeS) : null;
        Pose2d startPose = handed != null ? handed : new Pose2d(0.0, 0.0, 0.0);
        localizer.Init(startPose); // robot STILL (IMU calibration); start pose = autonomous end pose
        drive.resetPose(startPose);
        drive.setDriverForward(handed != null ? cfg.teleopDriverForwardRad : 0.0);
        logger.event("TeleOp", handed != null ? String.format(java.util.Locale.ROOT, "pose reprise de %s il y a %.1f s : %s", PoseHandoff.source(), PoseHandoff.ageS(), fmtPose(handed))
                : "pas de pose d'autonome : depart (0,0,0)");
        if (!cfg.fusionUsesOtos && cfg.logOtosWhenNotFused)
        {
            try
            {
                otosLog = RobotFactory.buildOtos(hardwareMap, cfg);
                otosLog.Init(new Pose2d()); // calibrates the OTOS IMU: robot STILL
                logger.event("Otos", "OTOS lu et journalise, NON fusionne (log.otosWhenNotFused=true)");
            }
            catch (Exception e)
            {
                otosLog = null;
                logger.event("Otos", "OTOS indisponible : " + e.getMessage());
            }
        }

        telemetry.addLine("Pinpoint READY a l'init : " + odo.WasReadyAfterInit() + " (attente " + odo.GetReadyWaitMs() + " ms)");
        // T-PIN: yaw scalar read before any write, value in effect, mode
        telemetry.addLine("Pinpoint " + odo.GetDeviceInfo() + " | yawScalar lu " + odo.GetYawScalarBefore()
                + " | en vigueur " + odo.GetYawScalarInEffect() + (odo.IsYawScalarWritten() ? " (CONFIG)" : " (USINE)"));
        logger.log("Odometry/Pinpoint/YawScalarBefore", odo.GetYawScalarBefore());
        logger.log("Odometry/Pinpoint/YawScalarInEffect", odo.GetYawScalarInEffect());
        logger.log("Odometry/Pinpoint/YawScalarMode", odo.IsYawScalarWritten() ? "CONFIG" : "FACTORY");
        logger.log("Odometry/Pinpoint/DeviceInfo", odo.GetDeviceInfo());
        logger.event("Pinpoint", "yawScalar lu avant init " + odo.GetYawScalarBefore() + ", en vigueur " + odo.GetYawScalarInEffect()
                + (odo.IsYawScalarWritten() ? " (ecrit depuis la configuration)" : " (usine, non ecrit)") + " ; " + odo.GetDeviceInfo());
        // G2: at INIT, D-pad left/right = rotate the driver's "forward" direction by 90 deg
        EdgeDetector eL = new EdgeDetector(), eR = new EdgeDetector();
        EdgeDetector eRed = new EdgeDetector(), eBlue = new EdgeDetector(); // BIOBUZZ: alliance colour
        while (opModeInInit())
        {
            if (eL.rising(gamepad1.dpad_left)) drive.setDriverForward(wrapRad(drive.getDriverForward() + Math.PI / 2));
            if (eR.rising(gamepad1.dpad_right)) drive.setDriverForward(wrapRad(drive.getDriverForward() - Math.PI / 2));
            // BIOBUZZ: alliance colour (shooter target, start pose): Circle/B = red, Square/X = blue
            if (eRed.rising(gamepad1.b)) BiobuzzField.setAlliance(BiobuzzField.Alliance.RED);
            if (eBlue.rising(gamepad1.x)) BiobuzzField.setAlliance(BiobuzzField.Alliance.BLUE);
            telemetry.addLine("COULEUR : " + (BiobuzzField.alliance() == BiobuzzField.Alliance.RED ? "ROUGE" : "BLEU")
                    + "   (Rond/B = rouge, Carre/X = bleu)");
            telemetry.addLine("Pinpoint READY a l'init : " + odo.WasReadyAfterInit());
            // C1: problems are displayed, the TeleOp always runs
            if (odo.GetInitWarning() != null) telemetry.addLine("! " + odo.GetInitWarning());
            if (!cfg.valid) telemetry.addLine("! configuration invalide : valeurs du fichier utilisees telles quelles");
            if (cfg.useClosedLoop && !cfg.hasMotorEncoders) telemetry.addLine("! boucle fermee sans encodeurs : BOUCLE OUVERTE forcee");
            for (String w : mech.problems()) telemetry.addLine("! " + w);
            telemetry.addLine(handed != null ? "Pose reprise de l'autonome : " + fmtPose(handed)
                    : "Pas de pose d'autonome : depart a la position initiale " + fmtPose(BiobuzzField.startPose())
                    + ", avant pilote = avant du robot au depart");
            telemetry.addLine(String.format(java.util.Locale.ROOT, "Avant pilote = cap terrain %.0f deg (D-pad gauche/droite : +-90)", Math.toDegrees(drive.getDriverForward())));
            telemetry.addLine("En match : CREATE maintenu 0,5 s = l'avant pilote devient l'avant actuel du robot");
            telemetry.addLine("Mecanum ready - press PLAY");
            telemetry.update();
            sleep(50);
        }
        // BIOBUZZ: without an autonomous pose, the robot starts at the start pose of its colour (BiobuzzField), in the
        // field frame of the shooter. Driver forward = the driver's own forward: the robot is at
        // DRIVER_VIEW_ROBOT_START_DEG (-90 deg) in the driver's view, so driver forward = robot start heading + 90 deg.
        if (handed == null)
        {
            Pose2d sp = BiobuzzField.startPose();
            drive.resetPose(sp);
            double driverFwd = sp.headingRadians - Math.toRadians(BiobuzzField.DRIVER_VIEW_ROBOT_START_DEG);
            drive.setDriverForward(wrapRad(driverFwd + drive.getDriverForward())); // keeps the D-pad +-90 of INIT
            logger.event("TeleOp", "position initiale " + BiobuzzField.alliance() + " : " + fmtPose(sp));
        }
        logger.event("TeleOp", "couleur " + BiobuzzField.alliance());
        logger.event("TeleOp", String.format(java.util.Locale.ROOT, "avant pilote = cap terrain %.1f deg", Math.toDegrees(drive.getDriverForward())));
        long backSinceNs = -1;

        drive.setWantedMode(DrivetrainSubsystem.DriveMode.FIELD_CENTRIC);
        drive.start();

        try {
            while (opModeIsActive()) {
              // C1: one exception (sensor, I2C, mechanism) must not end the TeleOp in a match: the cycle is abandoned,
              // the error is displayed and logged once per new message, and the next cycle runs normally.
              try {
                profiler.startCycle();
                logger.beginCycle();
                bulk.clear(); // T3b: MANDATORY in MANUAL mode, once per loop

                drive.periodic(); // updates the fused pose and drives the wheels
                RobotPose.publish(drive.getCurrentPose()); // shooter: distance to the goal
                // G2: BACK (SHARE) held 0.5 s: driver forward = current robot heading (robot turned with its back to the driver)
                if (gamepad1.back)
                {
                    if (backSinceNs < 0) backSinceNs = System.nanoTime();
                    else if (backSinceNs != Long.MAX_VALUE && System.nanoTime() - backSinceNs > 500_000_000L)
                    {
                        drive.setDriverForward(drive.getCurrentPose().headingRadians);
                        logger.event("TeleOp", String.format(java.util.Locale.ROOT, "avant pilote remis au cap actuel %.1f deg", Math.toDegrees(drive.getDriverForward())));
                        backSinceNs = Long.MAX_VALUE; // once per press
                    }
                }
                else backSinceNs = -1;
                profiler.mark("Drive");

                mech.teleop(gamepad1, gamepad2);          // driver/operator commands of every mechanism
                mech.periodic(System.nanoTime() * 1e-9);  // their control loops and logging
                profiler.mark("Mech");

                GeneralTelemetry.logMatch(logger, GeneralTelemetry.MatchPhase.TELEOP, vc.getVoltage());
                GeneralTelemetry.logGamepad(logger, "Gamepad1", gamepad1);
                GeneralTelemetry.logGamepad(logger, "Gamepad2", gamepad2); // operator: shooter, intake

                // Pinpoint / OTOS / fused poses: logged by the localizer itself (single owner)
                Pose2d pp = odo.GetLastEstimatedPos();
                Pose2d otosPose = null;
                if (otosLog != null)
                {
                    otosPose = otosLog.Update(); // OTOS outside the localization (log.otosWhenNotFused): the only case logged here
                    logger.logPose("Localization/OTOS/Pose", otosPose);
                }
                else if (loc.otos != null)
                {
                    otosPose = loc.otos.GetLastEstimatedPos(); // A7: already read by the localization, no extra I2C read
                }
                profiler.mark("Log");

                // T3b: telemetry at 10 Hz (building and sending the lines cost ~1 ms per loop)
                long nowNs = System.nanoTime();
                boolean showTelemetry = nowNs - lastTelemetryNs >= 100_000_000L;
                if (showTelemetry) {
                lastTelemetryNs = nowNs;
                double[] p = drive.getCurrentPose().toArray(); // [x, y, headingRad] in metres
                telemetry.addData("x (m)", "%.3f", p[0]);
                telemetry.addData("y (m)", "%.3f", p[1]);
                telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(p[2]));
                // T0.1: pose of the Pinpoint ALONE (before fusion) to check the pod directions.
                Pose2d po = odo.GetLastEstimatedPos();
                telemetry.addData("Pinpoint seul x/y (m)", "%.3f / %.3f", po.xMeters, po.yMeters);
                telemetry.addData("Pinpoint seul cap (deg)", "%.1f", Math.toDegrees(po.headingRadians));
                telemetry.addData("boucle (ms)", "%.1f (max %.1f)", profiler.getLastPeriodMs(), profiler.getMaxPeriodMs());
                for (String l : mech.statusLines()) telemetry.addLine(l);
                for (String w : mech.problems()) telemetry.addLine("! " + w);
                if (loc.deadWheel != null && loc.deadWheel.HasMonitor())
                    telemetry.addLine(String.format(java.util.Locale.ROOT, "Surveillance OTOS : %s | ecart %.0f mm / seuil %.0f mm | defauts %d / %d fenetres",
                            loc.deadWheel.IsHealthy() ? "OK" : "DEFAUT", loc.deadWheel.GetLastDiscrepancyM() * 1000,
                            loc.deadWheel.GetLastThresholdM() * 1000, loc.deadWheel.GetFaultCount(), loc.deadWheel.GetWindowCount()));
                else if (loc.isEkf()) telemetry.addLine("Localisation : filtre de Kalman (EKF, experimental)");
                telemetry.update();
                }
                profiler.mark("Telemetry");

                // Commit this cycle
                profiler.endCycle(logger);
                logger.flush();
              } catch (RuntimeException ex) {
                errorCount++;
                String e = ex.getClass().getSimpleName() + " : " + ex.getMessage();
                try { if (!e.equals(lastError)) logger.event("Error", "TeleOp : " + e); logger.flush(); } catch (RuntimeException ignored) { }
                lastError = e;
                telemetry.addLine("! ERREUR x" + errorCount + " : " + e);
                telemetry.update();
              }
            }
        } finally {
            // Always cut power and close the log cleanly, even on stop/exception.
            // T2.1 (N14): periodic() is no longer called here (it re-read sensors already stopped and logged a wrong
            // pose). Only the zero command is sent to the motors.
            drive.stop();
            io.stop();
            mech.stop();
            bulk.disable();
            logger.event("State", "STOP");
            session.close();
        }
    }

    private static double wrapRad(double a)
    {
        double r = Math.IEEEremainder(a, 2 * Math.PI);
        return r <= -Math.PI ? r + 2 * Math.PI : r;
    }

    private static String fmtPose(Pose2d p)
    {
        return String.format(java.util.Locale.ROOT, "(%.4f, %.4f, %.2f deg)", p.xMeters, p.yMeters, Math.toDegrees(p.headingRadians));
    }

    /** Return error: position (mm) and heading (deg, wrapped to [-180, 180]). */
    private static String fmtDelta(Pose2d a, Pose2d b)
    {
        double dx = b.xMeters - a.xMeters, dy = b.yMeters - a.yMeters;
        double dh = Math.toDegrees(Math.IEEEremainder(b.headingRadians - a.headingRadians, 2 * Math.PI));
        return String.format(java.util.Locale.ROOT, "%.0f mm (dx %.0f, dy %.0f), cap %.2f deg", Math.hypot(dx, dy) * 1000, dx * 1000, dy * 1000, dh);
    }
}
