/*******************************************************************************
 *
 * File        : RobotFactory.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : Builds the drive and the localization from the configuration
 *               snapshot. Single place where hardware objects are assembled, so
 *               every OpMode gets the SAME robot with the SAME settings.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.FIRST.drive.DriveIO;
import org.firstinspires.ftc.LyonLib.FIRST.drive.MecanumDriveIO;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.MecanumKinematics;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.FIRST.localization.DeadWheelLocalizer;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DcMotorWheelIO;
import org.firstinspires.ftc.LyonLib.FIRST.drive.WheelIO;
import org.firstinspires.ftc.LyonLib.FIRST.localization.MecanumLocalizer;
import org.firstinspires.ftc.LyonLib.FIRST.localization.RobotLocalizer;
import org.firstinspires.ftc.teamcode.subsystems.localization.OTOS;
import org.firstinspires.ftc.teamcode.subsystems.localization.OdometryWithPinpoint;

/**
 * Assembles the robot from a {@link RobotConfig}. Behaviour identical to the
 * former code of MecanumTeleOp (same constructors, same values, same sensor
 * order: Pinpoint then OTOS), except that the OTOS is only added when
 * fusion.mode = PINPOINT_OTOS (default) ; fusion.estimator = DEADWHEEL (default) or EKF (experimental).
 */
public final class RobotFactory
{
    private RobotFactory() {}

    public static DriveIO buildDriveIO(HardwareMap hw, RobotConfig c)
    {
        MecanumKinematics kinematics = new MecanumKinematics(c.trackWidth, c.wheelBase);
        return new MecanumDriveIO(
                new DcMotorWheelIO(hw, c.frontLeftName, c.frontLeftReversed, c),
                new DcMotorWheelIO(hw, c.frontRightName, c.frontRightReversed, c),
                new DcMotorWheelIO(hw, c.rearLeftName, c.rearLeftReversed, c),
                new DcMotorWheelIO(hw, c.rearRightName, c.rearRightReversed, c),
                kinematics, c.maxWheelSpeed);
    }

    public static OdometryWithPinpoint buildPinpoint(HardwareMap hw, RobotConfig c)
    {
        OdometryWithPinpoint.OdometryPod forwardPod = new OdometryWithPinpoint.OdometryPod(
                c.forwardPodX, c.forwardPodY, c.forwardPodMountAngleRad,
                c.forwardPodWheelRadius, c.forwardPodEncoderResolution, c.forwardPodReversed);
        OdometryWithPinpoint.OdometryPod strafPod = new OdometryWithPinpoint.OdometryPod(
                c.strafPodX, c.strafPodY, c.strafPodMountAngleRad,
                c.strafPodWheelRadius, c.strafPodEncoderResolution, c.strafPodReversed);
        return new OdometryWithPinpoint(hw, c.pinpointName, forwardPod, strafPod,
                new Pose2d(c.odometryStdDevX, c.odometryStdDevY, c.odometryStdDevHeading), c.pinpointYawScalar,
                c.pinpointWriteYawScalar); // T-PIN: by default the factory calibration is kept
    }

    public static OTOS buildOtos(HardwareMap hw, RobotConfig c)
    {
        OTOS o = new OTOS(hw, c.otosName, c.otosX, c.otosY, c.otosHeadingOffsetRad,
                new Pose2d(c.otosStdDevX, c.otosStdDevY, c.otosStdDevHeading), c.otosAngularScalar);
        o.SetLinearScalar(c.otosLinearScalar); // S3: linear scale written then read back (default 1.0 = sensor default)
        return o;
    }

    /** The localization and direct access to each sensor (telemetry, logs, calibrations). */
    public static final class Localization
    {
        /** Localizer selected by fusion.estimator: DeadWheelLocalizer (DEADWHEEL, default) or MecanumLocalizer (EKF). */
        public final RobotLocalizer localizer;
        /** Same object as localizer in DEADWHEEL mode (gives access to the OTOS monitor); null with the EKF. */
        public final DeadWheelLocalizer deadWheel;
        public final OdometryWithPinpoint pinpoint;
        public final OTOS otos; // null if fusion.mode = PINPOINT_ONLY
        private final WheelIO.WheelIOInputs[] wheels; // EKF only: wheel speeds for the prediction

        Localization(RobotLocalizer localizer, DeadWheelLocalizer deadWheel, OdometryWithPinpoint pinpoint, OTOS otos, WheelIO.WheelIOInputs[] wheels)
        {
            this.localizer = localizer;
            this.deadWheel = deadWheel;
            this.pinpoint = pinpoint;
            this.otos = otos;
            this.wheels = wheels;
        }

        public boolean isEkf() { return wheels != null; }

        /**
         * EKF: wheel speeds (m/s, motor encoders), to be given on EVERY loop BEFORE localizer.Update.
         * No effect in DEADWHEEL mode. (In TeleOp, DrivetrainSubsystem plugs its own wheel inputs.)
         */
        public void feedWheelSpeeds(double fl, double fr, double rl, double rr)
        {
            if (wheels == null) return;
            wheels[0].velocityMetersPerSecond = fl;
            wheels[1].velocityMetersPerSecond = fr;
            wheels[2].velocityMetersPerSecond = rl;
            wheels[3].velocityMetersPerSecond = rr;
        }

        /** Init (robot STILL) then start of the filter clock (seconds). */
        public void init(Pose2d start, double nowS)
        {
            localizer.Init(start);
            localizer.StartLocalizer(nowS);
        }
    }

    public static Localization buildLocalization(HardwareMap hw, RobotConfig c, RealtimeLogger logger)
    {
        return buildLocalization(hw, c, logger, false);
    }

    /**
     * @param failSoft C1: true for match OpModes (TeleOp, competition autonomous): sensor init problems are reported
     *                 (OdometryWithPinpoint.GetInitWarning) instead of stopping the OpMode. Calibrations keep false.
     */
    public static Localization buildLocalization(HardwareMap hw, RobotConfig c, RealtimeLogger logger, boolean failSoft)
    {
        OdometryWithPinpoint pinpoint = buildPinpoint(hw, c);
        pinpoint.SetFailSoft(failSoft);
        OTOS otos = c.fusionUsesOtos ? buildOtos(hw, c) : null;

        if (c.fusionEkf)
        {
            // G2: extended Kalman filter, EXPERIMENTAL (prediction by the wheels, correction by Pinpoint then OTOS).
            MecanumLocalizer ekf = new MecanumLocalizer(logger);
            ekf.AddSensor(pinpoint, "Pinpoint");
            if (otos != null) ekf.AddSensor(otos, "OTOS");
            WheelIO.WheelIOInputs[] wheels = new WheelIO.WheelIOInputs[4];
            for (int i = 0; i < 4; i++) wheels[i] = new WheelIO.WheelIOInputs();
            ekf.SetDrivetrainParameters(new MecanumKinematics(c.trackWidth, c.wheelBase), wheels,
                    new Pose2d(c.processNoiseX, c.processNoiseY, c.processNoiseHeading));
            ekf.SetInitialUncertainty(c.p0Position, c.p0HeadingRad);
            if (logger != null) logger.event("Localization", "fusion.estimator = EKF (experimental)");
            return new Localization(ekf, null, pinpoint, otos, wheels);
        }

        // A7: dead wheels as primary, OTOS as monitor (and weighted fusion if fusion.otosWeight > 0).
        DeadWheelLocalizer.Settings st = new DeadWheelLocalizer.Settings();
        st.otosWeight = c.fusionOtosWeight;
        st.windowDistanceM = c.monitorWindowDistance;
        st.tolAbsM = c.monitorTolAbs;
        st.tolRel = c.monitorTolRel;
        DeadWheelLocalizer localizer = new DeadWheelLocalizer(pinpoint, otos, st, logger);
        return new Localization(localizer, localizer, pinpoint, otos, null);
    }
}
