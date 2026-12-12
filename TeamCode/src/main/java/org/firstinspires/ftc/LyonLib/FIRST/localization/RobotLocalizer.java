/*******************************************************************************
 *
 * File        : RobotLocalizer.java (v1.1)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Extended Kalman filter (EKF) on the pose (x, y, heading): model prediction
 *               then one correction per sensor. Base class of every localizer.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.localization;


import java.util.ArrayList;
import java.util.Arrays;

import org.firstinspires.ftc.LyonLib.FIRST.drive.WheelIO;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.DrivetrainKinematics;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FIRST.utils.UtilsRBL;

/**
 * Extended Kalman Filter (EKF) on the robot pose state X = (x, y, theta), field frame. Base class of all localizers.
 *
 * <h2>One cycle ({@link #Update})</h2>
 * <ol>
 *   <li>Every sensor refreshes its own pose estimate ({@link LocalizationSensor#Update()}).</li>
 *   <li><b>Prediction</b>: X' = f(X, u) given by the subclass ({@link #CalculatePosWithModel}, e.g. wheel kinematics
 *       in {@link MecanumLocalizer}).</li>
 *   <li><b>Covariance prediction</b>: P' = F P F^T + Q, with the Jacobian
 *       <pre>
 *       F = | 1 0 A |      A = d x'/d theta,  B = d y'/d theta
 *           | 0 1 B |      Q = diag(modelProcessNoise)
 *           | 0 0 1 |
 *       </pre>
 *       The product is expanded by hand (only 9 terms, no matrix library on the Control Hub).</li>
 *   <li><b>Correction</b>, sequentially for each sensor ({@link #RunKalmanFilter}): H = diag(analysed axes),
 *       R = diag(stdDev^2), S = H P' H^T + R, K = P' H^T S^-1, X' += K (z - H X'), P' = (I - K H) P'.
 *       Processing sensors one after the other is equivalent to a joint update when their noises are
 *       independent, and avoids a 6x6 inversion.</li>
 * </ol>
 *
 * <h2>Status</h2>
 * The robot default is {@link DeadWheelLocalizer} (fusion.estimator = DEADWHEEL), which extends this class but
 * overrides Update (no wheel model). The EKF stays available (fusion.estimator = EKF, EXPERIMENTAL, not tested on
 * the robot) for a future Pinpoint + OTOS fusion; its standard deviations (fusion.*.stdDev*) are not measured yet
 * (teamcode/teleops/StdDevFinder is the tool kept for that). MegaTag2 cameras were removed from the release; they can
 * be added back with {@link #AddSensor}.
 *
 * <h2>Known limitations (documented, not changed in this prerelease)</h2>
 * <ul>
 *   <li>A and B are computed as if (dX, dY) were robot-frame increments. With field-frame increments the exact
 *       Jacobian is A = -dY, B = dX. Both agree at heading 0; at another heading the direction of the
 *       position/heading correlation is rotated by the heading. Effect limited to the cross-terms of P.</li>
 *   <li>Pinpoint and OTOS are RELATIVE sensors used here as absolute measurements: their errors accumulate and are
 *       not white noise per loop, which this filter assumes (see docs/ETUDE_OTOS.md for the recommended
 *       structure).</li>
 * </ul>
 */
public abstract class RobotLocalizer {
    private ArrayList<LocalizationSensor> sensors = new ArrayList<LocalizationSensor>();
    private ArrayList<String> sensorLogKeys = new ArrayList<String>(); // G2: log key "Localization/<name>/Pose" for each sensor

    protected Pose2d EstimatedPos = new Pose2d();
    /** P: covariance of the estimation error (x, y, theta); default sigma 2 cm / 2 deg. */
    private double[][] posErrorCovariance = {
            {0.02*0.02, 0,         0},
            {0,         0.02*0.02, 0},
            {0,         0,         (2*Math.PI/180)*(2*Math.PI/180)}
    };

    private boolean isInit;

    protected DrivetrainKinematics drivetrainKinematics;
    protected WheelIO.WheelIOInputs[] wheels;
    private Pose2d modelProcessNoise;

    protected RealtimeLogger logger;
    protected double lastTimestamp;

    public RobotLocalizer() {}

    public RobotLocalizer(RealtimeLogger logger)
    {
        this.logger = logger;
    }

    /**
     * Supplies the motion model inputs.
     *
     * @param drivetrainKinematics forward kinematics used by the prediction
     * @param wheels               wheel inputs array, refreshed by the caller every loop (shared reference)
     * @param modelProcessNoise    Q diagonal: variance added per loop on x, y (m^2) and theta (rad^2)
     */
    public void SetDrivetrainParameters(DrivetrainKinematics drivetrainKinematics, WheelIO.WheelIOInputs[] wheels, Pose2d modelProcessNoise)
    {
        this.wheels = wheels;
        this.drivetrainKinematics = drivetrainKinematics;
        this.modelProcessNoise = modelProcessNoise.copy();
    }

    /**
     * T1 v2 : initial covariance from the configuration (fusion.p0Position, fusion.p0HeadingDeg)
     * instead of hard-coded values. Same formula: diag(s^2, s^2, h^2).
     */
    public void SetInitialUncertainty(double sigmaPositionMeters, double sigmaHeadingRad)
    {
        posErrorCovariance = new double[][] {
                {sigmaPositionMeters * sigmaPositionMeters, 0, 0},
                {0, sigmaPositionMeters * sigmaPositionMeters, 0},
                {0, 0, sigmaHeadingRad * sigmaHeadingRad}
        };
    }

    /** Adds a sensor with an automatic log name (Sensor0, Sensor1...). */
    public void AddSensor(LocalizationSensor sensor)
    {
        AddSensor(sensor, "Sensor" + sensors.size());
    }

    /** G2: adds a sensor with its log name (e.g. "Pinpoint", "OTOS"; its pose is logged under Localization/&lt;name&gt;/Pose). */
    public void AddSensor(LocalizationSensor sensor, String logName)
    {
        sensors.add(sensor);
        sensorLogKeys.add("Localization/" + logName + "/Pose");
    }

    /** Initializes every sensor at the starting pose. Must be called before {@link #Update}. */
    public void Init(Pose2d startingPos)
    {
        for (int i=0; i < sensors.size(); i++)
        {
            sensors.get(i).Init(startingPos.copy());
        }
        isInit = true;
    }

    /** Sets the time origin of the prediction (seconds). */
    public void StartLocalizer(double timestamp)
    {
        lastTimestamp = timestamp;
    }

    public int GetNumberOfSensors()
    {
        return sensors.size();
    }

    /**
     * Runs one EKF cycle (see class documentation). Call exactly once per loop.
     *
     * @param timestamp current time (s)
     * @return the fused pose (internal object: do not modify)
     */
    public Pose2d Update(double timestamp)
    {
        if (!isInit)
        {
            // not initialized: estimate unchanged (Init must be called first)
        }
        else
        {
            //1. Update values for each sensor
            for (int i = 0; i < sensors.size(); i++)
            {
                sensors.get(i).Update();
            }

            //2. Calculate estimated pos with the drivetrain model equations
            Pose2d predictedPos = CalculatePosWithModel(timestamp).copy();

            //3. Predicted covariance P' = F P F^T + Q, expanded by hand with F = [[1,0,A],[0,1,B],[0,0,1]].
            //   Example: P'00 = P00 + A (P20 + P02) + A^2 P22 + Qx. See the class documentation for A/B.
            double[][] predictedPosErrorCovariance = {
                    {0, 0, 0},
                    {0, 0, 0},
                    {0, 0, 0}
            };

            double dX = predictedPos.xMeters-EstimatedPos.xMeters;
            double dY = predictedPos.yMeters-EstimatedPos.yMeters;

            // A = dx'/dtheta, B = dy'/dtheta (see 'Known limitations' in the class documentation)
            double A = -Math.sin(EstimatedPos.headingRadians)*dX-Math.cos(EstimatedPos.headingRadians)*dY;
            double B = Math.cos(EstimatedPos.headingRadians)*dX-Math.sin(EstimatedPos.headingRadians)*dY;

            //Line 1 of the matrix
            predictedPosErrorCovariance[0][0] = posErrorCovariance[0][0]+A*(posErrorCovariance[2][0]+posErrorCovariance[0][2]+A*posErrorCovariance[2][2]) + modelProcessNoise.xMeters;
            predictedPosErrorCovariance[0][1] = posErrorCovariance[0][1]+A*posErrorCovariance[2][1]+B*(posErrorCovariance[0][2]+A*posErrorCovariance[2][2]);
            predictedPosErrorCovariance[0][2] = posErrorCovariance[0][2]+A*posErrorCovariance[2][2];

            //Line 2 of the matrix
            predictedPosErrorCovariance[1][0] = posErrorCovariance[1][0]+B*posErrorCovariance[2][0]+A*(posErrorCovariance[1][2]+B*posErrorCovariance[2][2]);
            predictedPosErrorCovariance[1][1] = posErrorCovariance[1][1]+B*(posErrorCovariance[2][1]+posErrorCovariance[1][2]+B*posErrorCovariance[2][2]) + modelProcessNoise.yMeters;
            predictedPosErrorCovariance[1][2] = posErrorCovariance[1][2]+B*posErrorCovariance[2][2];

            //Line 3 of the matrix
            predictedPosErrorCovariance[2][0] = posErrorCovariance[2][0]+A*posErrorCovariance[2][2];
            predictedPosErrorCovariance[2][1] = posErrorCovariance[2][1]+B*posErrorCovariance[2][2];
            predictedPosErrorCovariance[2][2] = posErrorCovariance[2][2] + modelProcessNoise.headingRadians;

            if (logger != null)
            {
                logger.logPose("Localization/EKF/ModelPose", predictedPos);
            }

            //4.Apply the Kalman filter for each sensor
            for (int i = 0; i < sensors.size(); i++)
            {
                RunKalmanFilter(predictedPos,predictedPosErrorCovariance, sensors.get(i));
            }

            posErrorCovariance = predictedPosErrorCovariance;
            EstimatedPos = predictedPos.copy();
        }

        if (logger != null)
        {
            logger.logPose("Localization/Fused/Pose", EstimatedPos);
            for (int i = 0; i < sensors.size(); i++) logger.logPose(sensorLogKeys.get(i), sensors.get(i).GetLastEstimatedPos());
            logger.log("Localization/EKF/Covariance", new double[] {posErrorCovariance[0][0], posErrorCovariance[1][1], posErrorCovariance[2][2], posErrorCovariance[0][1], posErrorCovariance[0][2], posErrorCovariance[1][2]}); // diagonal (xx, yy, hh) then xy, xh, yh
        }
        return EstimatedPos;
    }

    public Pose2d GetLastEstimatedPos()
    {
        return EstimatedPos.copy();
    }

    /** Forces the estimate (and every sensor) to a known pose. The covariance is kept. */
    public void ResetPos(Pose2d pos)
    {
        EstimatedPos = pos.copy();
        for (LocalizationSensor sensor : sensors)
        {
            sensor.SetPosition(pos.copy());
        }
    }

    /**
     * Kalman correction for ONE sensor. Modifies {@code predictedPos} and {@code predictedPosErrorCovariance} in place.
     * H = diag(axes) with axes in {0, 1}, so every product with H is just a multiplication by 0 or 1.
     */
    public void RunKalmanFilter(Pose2d predictedPos, double[][] predictedPosErrorCovariance, LocalizationSensor sensor)
    {
        //1. Kalman gain K = P' H^T S^-1, with the innovation covariance S = H P' H^T + R (3x3, symmetric positive definite)
        Pose2d currentSensorAnalysedAxes = sensor.GetAnalysedAxes();
        Pose2d currentSensorStdDev = sensor.GetStdDev();

        // S = H P' H^T + R
        double[][] innovationCovariance = {
                {0, 0, 0},
                {0, 0, 0},
                {0, 0, 0}
        };

        //Line 1
        innovationCovariance[0][0] = predictedPosErrorCovariance[0][0]*currentSensorAnalysedAxes.xMeters + currentSensorStdDev.xMeters*currentSensorStdDev.xMeters;
        innovationCovariance[0][1] = predictedPosErrorCovariance[0][1]*currentSensorAnalysedAxes.xMeters*currentSensorAnalysedAxes.yMeters;
        innovationCovariance[0][2] = predictedPosErrorCovariance[0][2]*currentSensorAnalysedAxes.xMeters*currentSensorAnalysedAxes.headingRadians;

        //Line 2
        innovationCovariance[1][0] = predictedPosErrorCovariance[1][0]*currentSensorAnalysedAxes.xMeters*currentSensorAnalysedAxes.yMeters;
        innovationCovariance[1][1] = predictedPosErrorCovariance[1][1]*currentSensorAnalysedAxes.yMeters + currentSensorStdDev.yMeters*currentSensorStdDev.yMeters;
        innovationCovariance[1][2] = predictedPosErrorCovariance[1][2]*currentSensorAnalysedAxes.yMeters*currentSensorAnalysedAxes.headingRadians;

        //Line 3
        innovationCovariance[2][0] = predictedPosErrorCovariance[2][0]*currentSensorAnalysedAxes.xMeters*currentSensorAnalysedAxes.headingRadians;
        innovationCovariance[2][1] = predictedPosErrorCovariance[2][1]*currentSensorAnalysedAxes.yMeters*currentSensorAnalysedAxes.headingRadians;
        innovationCovariance[2][2] = predictedPosErrorCovariance[2][2]*currentSensorAnalysedAxes.headingRadians + currentSensorStdDev.headingRadians*currentSensorStdDev.headingRadians;

        // S^-1 by LU decomposition (Doolittle, no pivoting: safe because S is symmetric positive definite)
        double[][] L = {
                {1, 0, 0},
                {0, 1, 0},
                {0, 0, 1}
        };

        double[][] U = {
                {0, 0, 0},
                {0, 0, 0},
                {0, 0, 0}
        };
        for (int j = 0; j < 3; j++)
        {
            U[j] = innovationCovariance[j].clone();
        }

        //Row 1 of U & L
        if (U[0][0] != 0.0)
        {
            if (U[1][0] != 0.0)
            {
                L[1][0] = U[1][0]/U[0][0];

                U[1][0] = 0.0;
                U[1][1] -= U[0][1]*L[1][0];
                U[1][2] -= U[0][2]*L[1][0];
            }

            if (U[2][0] != 0.0)
            {
                L[2][0] = U[2][0]/U[0][0];

                U[2][0] = 0.0;
                U[2][1] -= U[0][1]*L[2][0];
                U[2][2] -= U[0][2]*L[2][0];
            }
        }

        //Row 2 of U & L
        if (U[1][1] != 0.0 && U[2][1] != 0.0)
        {
            L[2][1] = U[2][1]/U[1][1];

            U[2][0] -= U[1][0]*L[2][1];
            U[2][1] = 0.0;
            U[2][2] -= U[1][2]*L[2][1];
        }


        // Columns of S^-1: solve L y = e_i (forward substitution) then U x = y (back substitution), i = 1..3
        double[][] invertedInnovationCovariance = {
                {0, 0, 0},
                {0, 0, 0},
                {0, 0, 0}
        };

        //Row 1 of invertedInnovationCovariance
        double row2Coef = -L[1][0];
        double row3Coef = -(L[2][0] + L[2][1]*row2Coef);

        double[] intermediateSolution = {1,
                row2Coef,
                row3Coef};

        row3Coef = intermediateSolution[2]/U[2][2];
        row2Coef = (intermediateSolution[1] - row3Coef*U[1][2]) / U[1][1];

        invertedInnovationCovariance[0][0] = (intermediateSolution[0] - row3Coef*U[0][2] - row2Coef*U[0][1]) / U[0][0];
        invertedInnovationCovariance[1][0] = row2Coef;
        invertedInnovationCovariance[2][0] = row3Coef;

        //Row 2 of invertedInnovationCovariance
        intermediateSolution = new double[] {0,
                1,
                -L[2][1]};

        row3Coef = intermediateSolution[2]/U[2][2];
        row2Coef = (intermediateSolution[1] - row3Coef*U[1][2]) / U[1][1];

        invertedInnovationCovariance[0][1] = (intermediateSolution[0] - row3Coef*U[0][2] - row2Coef*U[0][1]) / U[0][0];
        invertedInnovationCovariance[1][1] = row2Coef;
        invertedInnovationCovariance[2][1] = row3Coef;

        //Row 3 of invertedInnovationCovariance
        intermediateSolution = new double[] {0,
                0,
                1};

        row3Coef = intermediateSolution[2]/U[2][2];
        row2Coef = (intermediateSolution[1] - row3Coef*U[1][2]) / U[1][1];

        invertedInnovationCovariance[0][2] = (intermediateSolution[0] - row3Coef*U[0][2] - row2Coef*U[0][1]) / U[0][0];
        invertedInnovationCovariance[1][2] = row2Coef;
        invertedInnovationCovariance[2][2] = row3Coef;

        //Calculate the Kalman gain for the sensor
        double[][] K = {
                {0, 0, 0},
                {0, 0, 0},
                {0, 0, 0}
        };

        for (int j = 0; j < 3; j++)
        {
            for (int k = 0; k < 3; k++)
            {
                K[j][k] = predictedPosErrorCovariance[j][0]*currentSensorAnalysedAxes.xMeters*invertedInnovationCovariance[0][k]
                        + predictedPosErrorCovariance[j][1]*currentSensorAnalysedAxes.yMeters*invertedInnovationCovariance[1][k]
                        + predictedPosErrorCovariance[j][2]*currentSensorAnalysedAxes.headingRadians*invertedInnovationCovariance[2][k];
            }
        }

        //2. Innovation z - H X' (heading difference wrapped to [-pi, pi])
        Pose2d innovation = sensor.GetLastEstimatedPos().copy();
        innovation.headingRadians = UtilsRBL.wrapNegPiToPi(innovation.headingRadians - predictedPos.headingRadians * currentSensorAnalysedAxes.headingRadians);
        innovation.xMeters -= predictedPos.xMeters * currentSensorAnalysedAxes.xMeters;
        innovation.yMeters -= predictedPos.yMeters * currentSensorAnalysedAxes.yMeters;

        //3. State correction X' += K * innovation
        Pose2d correction = new Pose2d(
                innovation.xMeters*K[0][0]+innovation.yMeters*K[0][1]+innovation.headingRadians*K[0][2],
                innovation.xMeters*K[1][0]+innovation.yMeters*K[1][1]+innovation.headingRadians*K[1][2],
                innovation.xMeters*K[2][0]+innovation.yMeters*K[2][1]+innovation.headingRadians*K[2][2]
        );

        predictedPos.xMeters += correction.xMeters;
        predictedPos.yMeters += correction.yMeters;
        predictedPos.headingRadians += correction.headingRadians;

        //4. Covariance update P = (I - K H) P'
        double[][] updatedPosErrorCovariance ={
                {0, 0, 0},
                {0, 0, 0},
                {0, 0, 0}
        };

        for (int j =0; j < 3; j++)
        {
            updatedPosErrorCovariance[0][j] = (1-K[0][0]*currentSensorAnalysedAxes.xMeters)*predictedPosErrorCovariance[0][j] - K[0][1]*currentSensorAnalysedAxes.yMeters*predictedPosErrorCovariance[1][j] - K[0][2]*currentSensorAnalysedAxes.headingRadians*predictedPosErrorCovariance[2][j];
            updatedPosErrorCovariance[1][j] = -K[1][0]*currentSensorAnalysedAxes.xMeters*predictedPosErrorCovariance[0][j] + (1-K[1][1]*currentSensorAnalysedAxes.yMeters)*predictedPosErrorCovariance[1][j] - K[1][2]*currentSensorAnalysedAxes.headingRadians*predictedPosErrorCovariance[2][j];
            updatedPosErrorCovariance[2][j] = -K[2][0]*currentSensorAnalysedAxes.xMeters*predictedPosErrorCovariance[0][j] - K[2][1]*currentSensorAnalysedAxes.yMeters*predictedPosErrorCovariance[1][j] + (1-K[2][2]*currentSensorAnalysedAxes.headingRadians)*predictedPosErrorCovariance[2][j];
        }

        // R1 fix of an old defect: "predictedPosErrorCovariance = updated.clone()" only re-assigned the LOCAL parameter.
        // The covariance was never reduced by the measurements, grew by Q every loop, and the filter ended up trusting
        // the sensor 100 % (copying it instead of filtering). The values are now copied into the caller's array.
        // Proven by pc_tests/EkfTest: sigma 216 mm without the fix, 8 mm with it (10 mm sensor).
        for (int r = 0; r < 3; r++)
            for (int j = 0; j < 3; j++)
                predictedPosErrorCovariance[r][j] = updatedPosErrorCovariance[r][j];
    }

    /** Readiness of each sensor, in the order they were added. */
    public boolean[] AreSensorsReady()
    {
        boolean[] result = new boolean[sensors.size()];
        for (int i=0; i < sensors.size(); i++)
        {
            result[i] = sensors.get(i).IsReady();
        }
        return result;
    }

    /** Prediction step f(X, u): returns the pose predicted from the motion model at {@code timestamp}. */
    protected abstract Pose2d CalculatePosWithModel(double timestamp);
}