/*******************************************************************************
 *
 * File        : DrivetrainSubsystem.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : Robot-agnostic drivetrain subsystem (TeleOp): DriveMode state machine, field-centric
 *               driving, GO_TO_POSE, pose source (localizer or wheel odometry).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.subsystems.drivetrain;

import org.firstinspires.ftc.LyonLib.FIRST.drive.DriveTelemetry;

import org.firstinspires.ftc.LyonLib.FIRST.control.GoToPoseController;
import org.firstinspires.ftc.LyonLib.FIRST.drive.DriveIO;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.ChassisSpeeds;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.FIRST.localization.RobotLocalizer;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.NoOpLogger;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FIRST.utils.UtilsRBL;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.function.DoubleSupplier;

/**
 * Robot-agnostic drivetrain subsystem. Talks only in ChassisSpeeds / Pose2d, so
 * it is identical for mecanum or swerve and for FRC or FTC.
 *
 * <p>Pose source: if a {@link RobotLocalizer} is supplied, it is the authoritative
 * field pose (fused dead-wheel odometry + OTOS + future AprilTag), and DriveIO's
 * wheel odometry is kept only as a diagnostic. With no Localizer, the subsystem
 * falls back to DriveIO wheel odometry.
 *
 * <p>A DriveMode state machine (wanted -> system) selects the behaviour. This
 * subsystem does NOT flush the logger — the OpMode flushes once per loop.
 */
public final class DrivetrainSubsystem
{

    public enum DriveMode
    {
        GO_TO_POSE,       // drive straight to a target pose with a PID
        ROBOT_CENTRIC,    // manual, axes are relative to the robot
        FIELD_CENTRIC,    // manual, axes are relative to the field
        DISABLE           // hold still
    }


    private final DriveIO io;
    private final DriveIO.DriveIOInputs inputs = new DriveIO.DriveIOInputs();
    private final RealtimeLogger logger;
    private final RobotLocalizer localizer;

    private double now;

    private DriveMode wantedMode = DriveMode.DISABLE;
    private DriveMode systemMode = DriveMode.DISABLE;

    private ChassisSpeeds lastCommanded = new ChassisSpeeds();

    // Manual axis suppliers, in [-1, 1]. Default to neutral.
    private DoubleSupplier forwardSupplier = () -> 0.0;
    private DoubleSupplier leftSupplier = () -> 0.0;
    private DoubleSupplier ccwSupplier = () -> 0.0;


    // T1 v2: immutable configuration snapshot (replaces DrivetrainConstants).
    private final RobotConfig cfg;


    // Target for GO_TO_POSE.
    private Pose2d targetPose = new Pose2d();
    // B1: GO_TO_POSE v2 (braking profile, acceleration limits, ARRIVED / TIMEOUT)
    private final GoToPoseController gotoCtrl;


    /** no Logging + fused pose from the RobotLocalizer (recommended). */
    public DrivetrainSubsystem(DriveIO io, RobotLocalizer localizer, RobotConfig cfg) {
        this(io, localizer, new NoOpLogger(), cfg);
    }

    /** Logging + fused pose from the RobotLocalizer (recommended). */
    public DrivetrainSubsystem(DriveIO io, RobotLocalizer localizer, RealtimeLogger logger, RobotConfig cfg)
    {
        this.io = io;
        this.localizer = localizer;
        this.logger = logger;
        this.cfg = cfg;
        GoToPoseController.Settings gs = new GoToPoseController.Settings();
        gs.vMax = cfg.gotoMaxSpeed;
        gs.aMax = cfg.gotoMaxAccel;
        gs.omegaMax = cfg.gotoMaxOmega;
        gs.alphaMax = cfg.gotoMaxAngularAccel;
        gs.kP = cfg.distanceKP; gs.kI = cfg.distanceKI; gs.kD = cfg.distanceKD;
        gs.kPh = cfg.headingKP; gs.kDh = cfg.headingKD;
        gs.frictionDistance = cfg.gotoStaticFrictionDistance;
        gs.vFriction = cfg.gotoStaticFrictionFraction * cfg.maxLinearSpeed;
        gs.omegaFriction = cfg.gotoStaticFrictionFraction * cfg.maxAngularSpeed;
        gs.tolPos = cfg.gotoTolPosition;
        gs.tolHeading = cfg.gotoTolHeadingRad;
        gs.settleTime = cfg.gotoSettleTime;
        gs.timeout = cfg.gotoTimeout;
        gotoCtrl = new GoToPoseController(gs);

        localizer.SetDrivetrainParameters(io.getDrivetrainKinematics(), io.getWheelInputs(),
                new Pose2d(cfg.processNoiseX, cfg.processNoiseY, cfg.processNoiseHeading));
        localizer.SetInitialUncertainty(cfg.p0Position, cfg.p0HeadingRad);
    }

    // ---- Configuration ----------------------------------------------------

    /** Wires the manual driving axes (read every loop in ROBOT_CENTRIC / FIELD_CENTRIC). */
    public void configureManualSuppliers(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier ccw)
    {
        this.forwardSupplier = forward;
        this.leftSupplier = left;
        this.ccwSupplier = ccw;
    }

    public void setWantedMode(DriveMode mode)
    {
        this.wantedMode = mode;
    }

    public DriveMode getSystemMode()
    {
        return systemMode;
    }

    /** Target pose for GO_TO_POSE. Switch the wanted mode separately. */
    public void setTargetPose(Pose2d target)
    {
        this.targetPose = target.copy();
        if (systemMode == DriveMode.GO_TO_POSE) gotoCtrl.start(this.targetPose, now); // B1: new target while already moving
    }

    /** B1: state of the GO_TO_POSE move (IDLE, RUNNING, ARRIVED, TIMEOUT). */
    public GoToPoseController.Status getGoToStatus() { return gotoCtrl.getStatus(); }
    public boolean isAtTarget() { return gotoCtrl.isArrived(); }
    public double getGoToDistance() { return gotoCtrl.getDistance(); }
    public double getGoToHeadingError() { return gotoCtrl.getHeadingError(); }

    /** Latest authoritative (fused) field pose. */
    public Pose2d getCurrentPose()
    {
        return inputs.currentPose;
    }

    public void resetPose(Pose2d newPose)
    {
        io.resetPose(newPose);
        localizer.ResetPos(newPose);
    }

    public void start()
    {
        // T0.1 (C4): in SECONDS, like Update(now = nanoTime*1e-9). Before: nanoseconds -> dt ~ -2e11 s on the first cycle.
        localizer.StartLocalizer(System.nanoTime() * 1e-9);
    }

    public void stop()
    {
        setWantedMode(DriveMode.DISABLE);
    }

    // T1 v2: UpdatePIDCoefs() removed (it re-read constants editable through FTC Dashboard: two sources of truth).
    // Live tuning, if ever needed, will go through a logged calibration OpMode.


    public void periodic()
    {
        io.updateInputs(inputs);

        now = System.nanoTime() * 1e-9;

        inputs.currentPose = localizer.Update(now);

        handleStateTransition();
        ChassisSpeeds output = computeOutput();

        io.applyChassisSpeeds(output);
        lastCommanded = output;

        logger.log("Drivetrain/WantedMode", wantedMode.name());
        logger.log("Drivetrain/SystemMode", systemMode.name());

        DriveTelemetry.logCommanded(logger, lastCommanded);
        DriveTelemetry.logInputs(logger, inputs, cfg.hasMotorEncoders);
    }


    /** Promotes wantedMode -> systemMode, running one-shot entry actions on change. */
    private void handleStateTransition()
    {
        if (wantedMode == systemMode)
            return;
        if (systemMode == DriveMode.GO_TO_POSE) gotoCtrl.stop(); // B1: leaving GO_TO_POSE -> controller back to IDLE

        switch (wantedMode)
        {
            case GO_TO_POSE:
            {
                gotoCtrl.start(targetPose, now); // B1
                break;
            }
            case ROBOT_CENTRIC:
            case FIELD_CENTRIC:
            case DISABLE:
            default:
                break;
        }
        systemMode = wantedMode;
    }

    /** Computes robot-relative speeds for the active mode. */
    private ChassisSpeeds computeOutput()
    {
        switch (systemMode)
        {
            case GO_TO_POSE:
                return goToPose();
            case ROBOT_CENTRIC:
                return robotCentric();
            case FIELD_CENTRIC:
                return fieldCentric();
            case DISABLE:
            default:
                return new ChassisSpeeds();
        }
    }

    // ---- Per-mode behaviours ---------------------------------------------

    private ChassisSpeeds robotCentric()
    {
        return new ChassisSpeeds(
                shape(forwardSupplier.getAsDouble()) * cfg.maxLinearSpeed,
                shape(leftSupplier.getAsDouble()) * cfg.maxLinearSpeed,
                shape(ccwSupplier.getAsDouble()) * cfg.maxAngularSpeed);
    }

    private ChassisSpeeds fieldCentric()
    {
        double vxField = shape(forwardSupplier.getAsDouble()) * cfg.maxLinearSpeed;
        double vyField = shape(leftSupplier.getAsDouble()) * cfg.maxLinearSpeed;
        double omega = shape(ccwSupplier.getAsDouble()) * cfg.maxAngularSpeed;
        // G2: "stick forward" = field direction driverForward (pose taken over from the autonomous, driver side)
        return fieldToRobot(vxField, vyField, omega, inputs.currentPose.headingRadians - driverForward);
    }

    // G2: FIELD direction that corresponds to "stick forward" in field-centric driving
    private double driverForward = 0.0;
    public void setDriverForward(double headingRad) { driverForward = headingRad; }
    public double getDriverForward() { return driverForward; }

    private ChassisSpeeds goToPose()
    {
        // B1: GoToPoseController (LyonLib) replaces the v1 law (distance PID without profile, tolerance or timeout:
        // defect M5). The command is computed in the field frame, then rotated to the robot frame.
        GoToPoseController.Command c = gotoCtrl.update(inputs.currentPose, now);
        logger.log("Drivetrain/GoTo/Status", gotoCtrl.getStatus().name());
        logger.log("Drivetrain/GoTo/DistanceM", gotoCtrl.getDistance());
        logger.log("Drivetrain/GoTo/HeadingErrorDeg", Math.toDegrees(gotoCtrl.getHeadingError()));
        logger.log("Drivetrain/GoTo/CmdVxField", c.vx);
        logger.log("Drivetrain/GoTo/CmdVyField", c.vy);
        logger.log("Drivetrain/GoTo/CmdOmega", c.omega);
        logger.log("Drivetrain/GoTo/ElapsedS", gotoCtrl.getElapsed(now));
        logger.logPose("Drivetrain/GoTo/Target", targetPose);
        return fieldToRobot(c.vx, c.vy, c.omega, inputs.currentPose.headingRadians);
    }

    // ---- Helpers ----------------------------------------------------------

    /**
     * Rotates a field-relative (vx, vy) into the robot frame for the given heading: rotation by -heading,
     * vxR = cos h vxF + sin h vyF, vyR = -sin h vxF + cos h vyF. omega is the same in both frames (planar motion).
     */
    private static ChassisSpeeds fieldToRobot(double vxField, double vyField, double omega, double headingRad)
    {
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);
        double vxRobot = cos * vxField + sin * vyField;
        double vyRobot = -sin * vxField + cos * vyField;
        return new ChassisSpeeds(vxRobot, vyRobot, omega);
    }

    /**
     * Stick shaping: dead band (teleop.deadband, removes stick drift around zero) then signed square. The square keeps
     * full speed at full stick but gives 4x finer control at half stick, which is what drivers need for precise
     * placement.
     */
    private double shape(double raw)
    {
        return UtilsRBL.squareKeepSign(UtilsRBL.applyDeadband(raw, cfg.teleopDeadband));
    }
}
