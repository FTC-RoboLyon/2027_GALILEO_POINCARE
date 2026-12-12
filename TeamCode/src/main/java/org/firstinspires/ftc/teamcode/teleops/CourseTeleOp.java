/*******************************************************************************
 *
 * File        : CourseTeleOp.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : RACE TeleOp (drivetrain only): same field-centric driving as the match TeleOp, but the speed cap
 *               is raised to the full motor power. No mechanism is built (shooter, intake, feeder stay off).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.LyonLib.FIRST.drive.DriveIO;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.FIRST.localization.RobotLocalizer;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FTC.hardware.HubBulkCache;
import org.firstinspires.ftc.LyonLib.FTC.logging.GeneralTelemetry;
import org.firstinspires.ftc.LyonLib.FTC.utils.VoltageCompensator;
import org.firstinspires.ftc.teamcode.config.ConfigLock;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.RobotParams;
import org.firstinspires.ftc.teamcode.logging.LogFactory;
import org.firstinspires.ftc.teamcode.subsystems.RobotFactory;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainSubsystem;

/**
 * Race TeleOp (12/12/2026). Only the drivetrain runs.
 *
 * <p>The match TeleOp caps the base at limit.maxLinearSpeed = 1.274 m/s, i.e. 79 % power at full stick in open loop
 * (duty = ff.kS + ff.kV * v). Here limit.maxWheelSpeed and limit.maxLinearSpeed are raised IN MEMORY ONLY to
 * {@link #COURSE_MAX_SPEED}, the speed at which that duty reaches 100 %. robot.properties is NOT modified, so the match
 * TeleOp and the autonomous keep their values. Everything else is the match driving: field-centric, dead band and
 * squared sticks, mecanum desaturation (diagonal + rotation keep their direction), same rotation speed.
 */
@TeleOp(name = "Course (base seule)", group = "drive")
public class CourseTeleOp extends LinearOpMode {

    /** Race top speed (m/s): (1 - ff.kS) / ff.kV = (1 - 0.062) / 0.5687 = 1.65, i.e. 100 % power at full stick. */
    public static final double COURSE_MAX_SPEED = 1.65;

    private long lastTelemetryNs = 0;
    private String lastError = null;
    private int errorCount = 0;

    @Override
    public void runOpMode() {

        // Raised speed cap, in memory only (Param.trySet: bounds checked, nothing written to the file).
        RobotParams params = RobotParams.loadDefault();
        boolean wheelOk = params.maxWheelSpeed.trySet(COURSE_MAX_SPEED);
        boolean linearOk = wheelOk && params.maxLinearSpeed.trySet(COURSE_MAX_SPEED);
        RobotConfig cfg = RobotConfig.from(params);
        ConfigLock.allowMotion(cfg, telemetry, ConfigLock.Kind.TELEOP);
        double fullStickDuty = Math.min(1.0, cfg.ffKS + cfg.ffKV * cfg.maxLinearSpeed);

        DriveIO io = RobotFactory.buildDriveIO(hardwareMap, cfg);
        HubBulkCache bulk = HubBulkCache.enable(hardwareMap);

        LogFactory.Session session = LogFactory.open(params, "CourseTeleOp");
        RealtimeLogger logger = session.logger;
        for (String w : cfg.warnings) logger.event("Config", "AVERT : " + w);
        logger.event("Course", String.format(java.util.Locale.ROOT, "vitesse max %.3f m/s (roue %.3f), rotation %.3f rad/s, puissance a fond de stick %.0f %%",
                cfg.maxLinearSpeed, cfg.maxWheelSpeed, cfg.maxAngularSpeed, fullStickDuty * 100));
        VoltageCompensator vc = new VoltageCompensator(hardwareMap);

        RobotFactory.Localization loc = RobotFactory.buildLocalization(hardwareMap, cfg, logger, true);
        RobotLocalizer localizer = loc.localizer;

        DrivetrainSubsystem drive = new DrivetrainSubsystem(io, localizer, logger, cfg);
        drive.configureManualSuppliers(
                () -> -gamepad1.left_stick_y,   // avant
                () -> -gamepad1.left_stick_x,   // strafe gauche
                () -> -gamepad1.right_stick_x); // rotation CCW

        // The pose only gives the heading for field-centric driving: start at (0, 0, 0) = the robot's own frame.
        Pose2d startPose = new Pose2d(0.0, 0.0, 0.0);
        localizer.Init(startPose); // robot STILL (IMU calibration)
        drive.resetPose(startPose);

        // INIT: where the robot FRONT points, seen by the driver (D-pad). Default = as in a match (robot to the right).
        double robotViewDeg = -90.0;
        while (opModeInInit())
        {
            if (gamepad1.dpad_up) robotViewDeg = 0.0;      // front away from the driver
            if (gamepad1.dpad_left) robotViewDeg = 90.0;   // front to the driver's left
            if (gamepad1.dpad_right) robotViewDeg = -90.0; // front to the driver's right
            if (gamepad1.dpad_down) robotViewDeg = 180.0;  // front toward the driver
            telemetry.addLine("=== COURSE : BASE SEULE ===");
            if (!wheelOk || !linearOk)
                telemetry.addLine("! vitesse course REFUSEE : vitesse de match conservee");
            telemetry.addLine(String.format(java.util.Locale.ROOT, "Vitesse max %.2f m/s (match 1,27) | puissance a fond %.0f %%",
                    cfg.maxLinearSpeed, fullStickDuty * 100));
            telemetry.addLine("AVANT DU ROBOT vu du pilote : " + viewName(robotViewDeg));
            telemetry.addLine("  (D-pad : haut = dos au pilote, droite = vers sa droite, gauche = vers sa gauche, bas = vers lui)");
            double v = vc.getVoltage();
            telemetry.addLine(String.format(java.util.Locale.ROOT, "Batterie %.2f V%s", v, v < 12.8 ? "  ! CHANGER LA BATTERIE (moins de vitesse)" : ""));
            if (loc.pinpoint != null && loc.pinpoint.GetInitWarning() != null) telemetry.addLine("! " + loc.pinpoint.GetInitWarning());
            telemetry.addLine("Robot IMMOBILE jusqu'a PLAY");
            telemetry.update();
            sleep(50);
        }
        drive.setDriverForward(wrapRad(startPose.headingRadians - Math.toRadians(robotViewDeg)));
        logger.event("Course", String.format(java.util.Locale.ROOT, "avant robot vu du pilote %.0f deg, avant pilote = cap %.1f deg",
                robotViewDeg, Math.toDegrees(drive.getDriverForward())));

        long backSinceNs = -1;
        Pose2d lastPose = null;
        long lastPoseNs = 0;
        double maxSpeed = 0.0;

        drive.setWantedMode(DrivetrainSubsystem.DriveMode.FIELD_CENTRIC);
        drive.start();

        try {
            while (opModeIsActive()) {
              try {
                logger.beginCycle();
                bulk.clear(); // MANDATORY in MANUAL mode, once per loop

                drive.periodic(); // fused pose + wheels
                // SHARE/BACK held 0.5 s: driver forward = current robot heading (robot turned with its back to the driver)
                if (gamepad1.back)
                {
                    if (backSinceNs < 0) backSinceNs = System.nanoTime();
                    else if (backSinceNs != Long.MAX_VALUE && System.nanoTime() - backSinceNs > 500_000_000L)
                    {
                        drive.setDriverForward(drive.getCurrentPose().headingRadians);
                        logger.event("Course", String.format(java.util.Locale.ROOT, "avant pilote remis au cap actuel %.1f deg", Math.toDegrees(drive.getDriverForward())));
                        backSinceNs = Long.MAX_VALUE; // once per press
                    }
                }
                else backSinceNs = -1;

                GeneralTelemetry.logMatch(logger, GeneralTelemetry.MatchPhase.TELEOP, vc.getVoltage());
                GeneralTelemetry.logGamepad(logger, "Gamepad1", gamepad1);

                // Telemetry at 10 Hz, with the speed measured from the pose over the same 0.1 s window
                long nowNs = System.nanoTime();
                if (nowNs - lastTelemetryNs >= 100_000_000L) {
                    lastTelemetryNs = nowNs;
                    Pose2d p = drive.getCurrentPose();
                    double speed = 0.0;
                    if (lastPose != null && nowNs > lastPoseNs)
                        speed = Math.hypot(p.xMeters - lastPose.xMeters, p.yMeters - lastPose.yMeters) / ((nowNs - lastPoseNs) * 1e-9);
                    lastPose = p;
                    lastPoseNs = nowNs;
                    if (speed < 3.0) maxSpeed = Math.max(maxSpeed, speed); // 3 m/s: impossible, a pose jump
                    logger.log("Course/SpeedMps", speed);
                    telemetry.addLine("=== COURSE : BASE SEULE ===");
                    telemetry.addData("vitesse (m/s)", "%.2f   (max %.2f)", speed, maxSpeed);
                    telemetry.addData("batterie (V)", "%.2f", vc.getVoltage());
                    telemetry.addLine("SHARE maintenu 0,5 s = l'avant pilote devient l'avant actuel du robot");
                    telemetry.update();
                }

                logger.flush();
              } catch (RuntimeException ex) {
                errorCount++;
                String e = ex.getClass().getSimpleName() + " : " + ex.getMessage();
                try { if (!e.equals(lastError)) logger.event("Error", "Course : " + e); logger.flush(); } catch (RuntimeException ignored) { }
                lastError = e;
                telemetry.addLine("! ERREUR x" + errorCount + " : " + e);
                telemetry.update();
              }
            }
        } finally {
            drive.stop();
            io.stop();
            bulk.disable();
            logger.event("State", "STOP");
            session.close();
        }
    }

    private static String viewName(double deg)
    {
        if (deg == 0.0) return "DOS AU PILOTE (0 deg)";
        if (deg == 90.0) return "VERS SA GAUCHE (+90 deg)";
        if (deg == -90.0) return "VERS SA DROITE (-90 deg, comme en match)";
        return "VERS LE PILOTE (180 deg)";
    }

    private static double wrapRad(double a)
    {
        double r = Math.IEEEremainder(a, 2 * Math.PI);
        return r <= -Math.PI ? r + 2 * Math.PI : r;
    }
}
