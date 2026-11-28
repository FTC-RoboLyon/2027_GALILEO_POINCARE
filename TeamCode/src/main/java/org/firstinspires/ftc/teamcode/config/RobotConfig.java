/*******************************************************************************
 *
 * File        : RobotConfig.java (v1.3)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : IMMUTABLE snapshot of the configuration, taken once at OpMode
 *               init. The only object runtime code reads its settings from.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.config;

import java.util.Collections;
import java.util.List;

/**
 * Snapshot of every setting in effect, built ONCE at init from the file
 * ({@link #load()}). All fields are final primitives/strings: no file access,
 * no parsing, no allocation during the control loop, and nothing can change a
 * value behind the code's back while an OpMode runs.
 *
 * <p>Changing a setting = editing the file (or an accepted calibration), then
 * restarting the OpMode.
 *
 * <p>Derived values (circumference, radians) use the SAME expressions as the
 * former DrivetrainConstants, so results are bit-for-bit identical.
 * No Android / FTC SDK import.
 */
public final class RobotConfig
{
    // ---- Status ----
    public final boolean valid;
    public final String fileState, crc32, robotId, calibDate, filePath;
    public final List<String> issues;
    public final List<String> differencesFromDefaults;

    // ---- Hardware names ----
    public final String frontLeftName, frontRightName, rearLeftName, rearRightName;
    public final String pinpointName, otosName, voltageSensorName;

    // ---- Drive ----
    public final boolean frontLeftReversed, frontRightReversed, rearLeftReversed, rearRightReversed;
    public final boolean zeroPowerBrake, useClosedLoop, hasMotorEncoders;
    public final double wheelTicksPerRev, wheelRadius, wheelCircumference, trackWidth, wheelBase;
    public final double maxWheelSpeed, maxLinearSpeed, maxAngularSpeed;
    public final double ffKS, ffKV, ffKA, nominalVoltage;
    public final double distanceKP, distanceKI, distanceKD, headingKP, headingKI, headingKD;
    public final double gotoStaticFrictionDistance, gotoStaticFrictionFraction, teleopDeadband;
    public final double teleopAutoPoseMaxAgeS, teleopDriverForwardRad; // G2

    // ---- Odometry (radians for angles) ----
    public final double pinpointYawScalar;
    public final boolean pinpointWriteYawScalar;
    public final double forwardPodX, forwardPodY, forwardPodMountAngleRad, forwardPodWheelRadius, forwardPodEncoderResolution;
    public final boolean forwardPodReversed;
    public final double strafPodX, strafPodY, strafPodMountAngleRad, strafPodWheelRadius, strafPodEncoderResolution;
    public final boolean strafPodReversed;

    // ---- OTOS ----
    public final double otosX, otosY, otosHeadingOffsetRad, otosAngularScalar, otosLinearScalar;
    public final boolean fusionEkf; // G2 : fusion.estimator = EKF

    // ---- Fusion (current semantics) ----
    public final boolean fusionUsesOtos;
    public final double processNoiseX, processNoiseY, processNoiseHeading, p0Position, p0HeadingRad;
    public final double odometryStdDevX, odometryStdDevY, odometryStdDevHeading;
    public final double otosStdDevX, otosStdDevY, otosStdDevHeading;

    // ---- Logging / safety already consumed ----
    public final boolean logEnabled, logPoseAsDoubleArray;
    public final String logDir;
    public final double safetyLoopMaxMs;
    public final double safetyTestMaxPower, safetyTestMaxDuration, safetyGeofenceRadius, safetyPoseJumpMax;
    public final double safetyBatteryMinCalib, safetyBatteryMinRun, safetyBatteryLowHoldS;
    public final double safetyInputAbortThreshold, safetyScalarFinderMaxDuration;
    public final List<String> warnings;
    public final int cal03Turns;
    public final double cal03MaxDuration, cal03HeadingTolDeg, cal03MaxOffsetChange, cal03Power;
    public final boolean logOtosWhenNotFused;
    public final double fusionOtosWeight, monitorWindowDistance, monitorTolAbs, monitorTolRel;
    // B1: GO_TO_POSE v2
    public final double gotoMaxSpeed, gotoMaxOmega, gotoMaxAccel, gotoMaxAngularAccel, gotoTolPosition, gotoTolHeadingRad, gotoSettleTime, gotoTimeout;
    // F1: trajectory following and Cal05
    public final String followPathName;
    public final boolean followSimulate;
    public final String autoSequence, autoSequences;
    public final double genMaxSpeed, genMaxAccel, genMaxOmegaRad, genMaxAlphaRad; // G1
    public final double followAccelFilterS, followMaxAccel, followMaxAlpha;
    public final double followPowerMargin, followPlanningBatteryV, followBatteryMinUnderLoadV;
    public final double followStrafeGain;
    public final double followKPxy, followKPtheta, followTimeScale, followMaxWheelSpeed, followMaxPositionError, followMaxHeadingErrorRad;
    public final double cal05Rate, cal05MaxPower, cal05MaxDistance, cal05StepPower, cal05StepMaxS;
    public final double cal01Power, cal01PulseS; // G2

    /** Reads the file of the robot ONCE and returns the snapshot. Call in init only. */
    public static RobotConfig load()
    {
        return from(RobotParams.loadDefault());
    }

    /** Snapshot of an already loaded registry (used after a calibration commit, and by tests). */
    public static RobotConfig from(RobotParams p)
    {
        return new RobotConfig(p);
    }

    private RobotConfig(RobotParams p)
    {
        valid = p.store.isValid();
        fileState = p.store.getFileState().name();
        crc32 = p.store.checksum();
        robotId = p.robotId.get();
        calibDate = p.calibDate.get();
        filePath = p.store.getFile().getPath();
        issues = Collections.unmodifiableList(p.store.getIssues());
        differencesFromDefaults = Collections.unmodifiableList(p.store.differencesFromDefaults());

        frontLeftName = p.frontLeftName.get();
        frontRightName = p.frontRightName.get();
        rearLeftName = p.rearLeftName.get();
        rearRightName = p.rearRightName.get();
        pinpointName = p.pinpointName.get();
        otosName = p.otosName.get();
        voltageSensorName = p.voltageSensorName.get();

        frontLeftReversed = p.frontLeftReversed.value();
        frontRightReversed = p.frontRightReversed.value();
        rearLeftReversed = p.rearLeftReversed.value();
        rearRightReversed = p.rearRightReversed.value();
        zeroPowerBrake = p.zeroPowerBrake.value();
        useClosedLoop = p.useClosedLoop.value();
        hasMotorEncoders = p.hasMotorEncoders.value();
        wheelTicksPerRev = p.wheelTicksPerRev.value();
        wheelRadius = p.wheelRadius.value();
        wheelCircumference = 2.0 * Math.PI * wheelRadius; // same expression as before
        trackWidth = p.trackWidth.value();
        wheelBase = p.wheelBase.value();
        maxWheelSpeed = p.maxWheelSpeed.value();
        maxLinearSpeed = p.maxLinearSpeed.value();
        maxAngularSpeed = p.maxAngularSpeed.value();
        ffKS = p.ffKS.value();
        ffKV = p.ffKV.value();
        ffKA = p.ffKA.value();
        nominalVoltage = p.ffNominalVoltage.value();
        distanceKP = p.distanceKP.value();
        distanceKI = p.distanceKI.value();
        distanceKD = p.distanceKD.value();
        headingKP = p.headingKP.value();
        headingKI = p.headingKI.value();
        headingKD = p.headingKD.value();
        gotoStaticFrictionDistance = p.gotoStaticFrictionDistance.value();
        gotoStaticFrictionFraction = p.gotoStaticFrictionFraction.value();
        teleopDeadband = p.teleopDeadband.value();
        teleopAutoPoseMaxAgeS = p.teleopAutoPoseMaxAgeS.value();
        teleopDriverForwardRad = Math.toRadians(p.teleopDriverForwardDeg.value());

        pinpointYawScalar = p.pinpointYawScalar.value();
        pinpointWriteYawScalar = "CONFIG".equals(p.pinpointYawScalarMode.get());
        forwardPodX = p.forwardPodXOffset.value();
        forwardPodY = p.forwardPodYOffset.value();
        forwardPodMountAngleRad = Math.toRadians(p.forwardPodMountAngleDeg.value()); // as before: Math.toRadians(-1.0)
        forwardPodWheelRadius = p.forwardPodWheelRadius.value();
        forwardPodEncoderResolution = p.forwardPodEncoderResolution.value();
        forwardPodReversed = p.forwardPodReversed.value();
        strafPodX = p.strafPodXOffset.value();
        strafPodY = p.strafPodYOffset.value();
        strafPodMountAngleRad = Math.toRadians(p.strafPodMountAngleDeg.value());
        strafPodWheelRadius = p.strafPodWheelRadius.value();
        strafPodEncoderResolution = p.strafPodEncoderResolution.value();
        strafPodReversed = p.strafPodReversed.value();

        otosX = p.otosXOffset.value();
        otosY = p.otosYOffset.value();
        otosHeadingOffsetRad = Math.toRadians(p.otosHeadingOffsetDeg.value());
        otosAngularScalar = p.otosAngularScalar.value();
        otosLinearScalar = p.otosLinearScalar.value();
        fusionEkf = "EKF".equals(p.fusionEstimator.get());

        fusionUsesOtos = "PINPOINT_OTOS".equals(p.fusionMode.get());
        processNoiseX = p.processNoiseX.value();
        processNoiseY = p.processNoiseY.value();
        processNoiseHeading = p.processNoiseHeading.value();
        p0Position = p.p0Position.value();
        p0HeadingRad = p.p0HeadingDeg.value() * Math.PI / 180; // as before: 2*Math.PI/180
        odometryStdDevX = p.odometryStdDevX.value();
        odometryStdDevY = p.odometryStdDevY.value();
        odometryStdDevHeading = p.odometryStdDevHeading.value();
        otosStdDevX = p.otosStdDevX.value();
        otosStdDevY = p.otosStdDevY.value();
        otosStdDevHeading = p.otosStdDevHeading.value();

        logEnabled = p.logEnabled.value();
        logPoseAsDoubleArray = p.logPoseAsDoubleArray.value();
        logDir = p.logDir.get();
        safetyLoopMaxMs = p.safetyLoopMaxMs.value();
        safetyTestMaxPower = p.safetyTestMaxPower.value();
        safetyTestMaxDuration = p.safetyTestMaxDuration.value();
        safetyGeofenceRadius = p.safetyGeofenceRadius.value();
        safetyPoseJumpMax = p.safetyPoseJumpMax.value();
        safetyBatteryMinCalib = p.safetyBatteryMinCalib.value();
        safetyBatteryMinRun = p.safetyBatteryMinRun.value();
        safetyBatteryLowHoldS = p.safetyBatteryLowHoldS.value();
        safetyInputAbortThreshold = p.safetyInputAbortThreshold.value();
        safetyScalarFinderMaxDuration = p.safetyScalarFinderMaxDuration.value();
        warnings = Collections.unmodifiableList(p.store.getWarnings());
        cal03Turns = (int) Math.round(p.cal03Turns.value());
        cal03MaxDuration = p.cal03MaxDuration.value();
        cal03HeadingTolDeg = p.cal03HeadingTolDeg.value();
        cal03MaxOffsetChange = p.cal03MaxOffsetChange.value();
        cal03Power = p.cal03Power.value();
        logOtosWhenNotFused = p.logOtosWhenNotFused.value();
        fusionOtosWeight = p.fusionOtosWeight.value();
        monitorWindowDistance = p.monitorWindowDistance.value();
        monitorTolAbs = p.monitorTolAbs.value();
        monitorTolRel = p.monitorTolRel.value();
        gotoMaxSpeed = p.gotoMaxSpeed.value();
        gotoMaxOmega = p.gotoMaxOmega.value();
        gotoMaxAccel = p.maxLinearAccel.value();
        gotoMaxAngularAccel = p.maxAngularAccel.value();
        gotoTolPosition = p.gotoTolPosition.value();
        gotoTolHeadingRad = Math.toRadians(p.gotoTolHeadingDeg.value());
        gotoSettleTime = p.gotoSettleTime.value();
        gotoTimeout = p.gotoTimeout.value();
        followPathName = p.followPathName.get();
        followSimulate = p.followSimulate.value();
        autoSequence = p.autoSequence.get();
        autoSequences = p.autoSequences.get();
        genMaxSpeed = p.genMaxSpeed.value();
        genMaxAccel = p.genMaxAccel.value();
        genMaxOmegaRad = Math.toRadians(p.genMaxOmegaDeg.value());
        genMaxAlphaRad = Math.toRadians(p.genMaxAlphaDeg.value());
        followAccelFilterS = p.followAccelFilterS.value();
        followMaxAccel = p.followMaxAccel.value();
        followMaxAlpha = p.followMaxAlpha.value();
        followPowerMargin = p.followPowerMargin.value();
        followPlanningBatteryV = p.followPlanningBatteryV.value();
        followBatteryMinUnderLoadV = p.followBatteryMinUnderLoadV.value();
        followKPxy = p.followKPxy.value();
        followStrafeGain = p.followStrafeGain.value();
        followKPtheta = p.followKPtheta.value();
        followTimeScale = p.followTimeScale.value();
        followMaxWheelSpeed = p.followMaxWheelSpeed.value();
        followMaxPositionError = p.followMaxPositionError.value();
        followMaxHeadingErrorRad = Math.toRadians(p.followMaxHeadingErrorDeg.value());
        cal05Rate = p.cal05Rate.value();
        cal05MaxPower = p.cal05MaxPower.value();
        cal05MaxDistance = p.cal05MaxDistance.value();
        cal05StepPower = p.cal05StepPower.value();
        cal05StepMaxS = p.cal05StepMaxS.value();
        cal01Power = p.cal01Power.value();
        cal01PulseS = p.cal01PulseS.value();
    }

    /** One-line status for telemetry. */
    public String summary()
    {
        return "Config " + (valid ? "VALIDE" : "INVALIDE") + " | " + fileState + " | CRC " + crc32
                + " | ecarts/defauts " + differencesFromDefaults.size() + " | avertissements " + warnings.size();
    }
}
