/*******************************************************************************
 *
 * File        : MecanumLocalizer.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : EKF localizer whose prediction step uses the mecanum wheel kinematics
 *               (motor encoders). Experimental: fusion.estimator = EKF.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.localization;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.ChassisSpeeds;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.MecanumWheelSpeeds;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;

/**
 * Concrete EKF ({@link RobotLocalizer}) for a mecanum drivetrain: the PREDICTION step integrates the chassis
 * velocity obtained from the four motor encoders (forward kinematics) over dt with the exact pose exponential.
 *
 * <p>Limitation: driven mecanum wheels slip (rollers, accelerations), so this model is only a short-term guess;
 * the sensors (Pinpoint, OTOS) correct it at every loop. It requires motor encoders and measured standard
 * deviations (RobotParams refuses fusion.estimator = EKF otherwise). Not validated on the robot.</p>
 */
public class MecanumLocalizer extends RobotLocalizer{

    public MecanumLocalizer() {super();};

    public MecanumLocalizer(RealtimeLogger logger) {super(logger);}

    /** Prediction: pose(k+1) = pose(k) (+) twist(wheel speeds * dt). Also advances lastTimestamp. */
    protected Pose2d CalculatePosWithModel(double timestamp)
    {
        ChassisSpeeds chassisSpeeds = drivetrainKinematics.toChassisSpeeds(new MecanumWheelSpeeds(wheels[0].velocityMetersPerSecond,
                                                                                                  wheels[1].velocityMetersPerSecond,
                                                                                                  wheels[2].velocityMetersPerSecond,
                                                                                                  wheels[3].velocityMetersPerSecond));
        double dt = timestamp - lastTimestamp;

        double forwardDisplacement = chassisSpeeds.vx*dt;
        double strafeDisplacement = chassisSpeeds.vy*dt;
        double rotation = chassisSpeeds.omega*dt;

        lastTimestamp = timestamp;
        return EstimatedPos.exp(forwardDisplacement, strafeDisplacement, rotation);
    }
}