/*******************************************************************************
 *
 * File        : OdometryWithPinpoint.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : Dead-wheel odometry on the goBILDA Pinpoint: raw pod counts + Pinpoint IMU heading,
 *               integrated IN SOFTWARE with the calibrated pod geometry (scales, offsets, mounting angles).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.subsystems.localization;


import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.FIRST.localization.LocalizationSensor;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;

/**
 * {@link LocalizationSensor} built on the goBILDA Pinpoint co-processor (2 odometry pods + internal IMU).
 *
 * <h2>Why our own integration instead of the Pinpoint's pose?</h2>
 * The Pinpoint computes a pose internally, but it assumes perfectly perpendicular pods and only takes two offsets.
 * We read its RAW encoder counts and its IMU heading, and integrate them here with the geometry measured by the
 * calibrations: wheel radius per pod (Cal02), STRAF_POD mounting angle (Cal02 orthogonality), pod offsets (CAD /
 * Cal03 pivot), yaw scalar (Cal03). The Pinpoint is still configured (offsets, resolution) "just in case", but its
 * pose is not used.
 *
 * <h2>Per-update math (robot frame: x forward, y left)</h2>
 * <ol>
 *   <li>Heading change dH = IMU heading - previous heading, wrapped to [-pi, pi].</li>
 *   <li>Pod displacement in metres: d_i = counts_i * metersPerCount_i, with metersPerCount = 2 pi r / CPR.</li>
 *   <li>Remove the part caused by the rotation: a pod at (x, y) whose wheel axis direction is u = (cos phi, sin phi)
 *       moves by (-y dH, x dH) when the robot rotates about the tracking point, so it reads
 *       k dH with k = x sin(phi) - y cos(phi) ({@link OdometryPod#headingCorrectionFactor}). d_i -= k_i dH.</li>
 *   <li>Solve for the robot translation v = (forward, strafe): each pod reads d_i = u_i . v, a 2x2 linear system
 *       solved by its exact INVERSE (Cramer, det = sin(angle between pods)). S4 fix: the former formula used the
 *       transpose, exact only for perfectly perpendicular pods; with an orthogonality defect eps it left a cross-axis
 *       coupling of about sin(eps), even with the correct angle.</li>
 *   <li>Rotate into the field frame with the MID-STEP heading H + dH/2 (midpoint rule, second order while turning)
 *       and accumulate.</li>
 * </ol>
 *
 * <h2>Init sequence</h2>
 * resetPosAndIMU(), then wait (bounded) for the READY status: during the IMU calibration (~0.25 s) the outputs are
 * on hold. The yaw scalar is only WRITTEN in CONFIG mode (factory calibration is kept by default, as goBILDA
 * recommends), always read back and compared; on mismatch the previous value is restored and the OpMode stops.
 */
public class OdometryWithPinpoint implements LocalizationSensor {
    private final GoBildaPinpointDriver odometryPinpoint;
    private final OdometryPod ForwardPod, StrafPod;

    private Pose2d EstimatedPos = new Pose2d();
    private Pose2d StdDev;
    private int ForwardPodLastValue = 0;
    private int StrafPodLastValue = 0;
    private boolean isInit = false;
    private final String deviceName;
    private final double yawScalar;
    // T-PIN: yaw scalar. By default it is NOT written (factory calibration specific to each sensor, adjusting it is
    // discouraged: goBILDA guide p.2). Read/written values are kept and exposed.
    private final boolean writeYawScalar;
    private double yawScalarBefore = Double.NaN;   // read BEFORE any write (factory, or left over by a previous OpMode)
    private double yawScalarInEffect = Double.NaN; // read back after init
    private String deviceInfo = "inconnu";

    /** T0.1: maximum wait for the READY status after resetPosAndIMU() (goBILDA guide: ~0.25 s). */
    public static final long READY_TIMEOUT_MS = 1000;
    /** T0.1: minimum wait after resetPosAndIMU() before accepting READY (guide: calibration ~0.25 s). */
    public static final long READY_MIN_WAIT_MS = 300;
    private long readyWaitMs = -1;      // time actually waited at init (-1: no init)
    private int initResets = 0;         // P1: number of resetPosAndIMU() needed at init (1 normally, 2 = retry)
    private boolean readyAfterInit = false;

    public OdometryWithPinpoint(HardwareMap hmap, String deviceName, OdometryPod ForwardPod, OdometryPod StrafPod, Pose2d StdDev, double AngularScalar, boolean writeYawScalar)
    {
        this.writeYawScalar = writeYawScalar;
        odometryPinpoint = hmap.get(GoBildaPinpointDriver.class, deviceName);
        // T0.1: the scalar is written in Init(), AFTER the IMU calibration (no longer in the constructor).
        this.yawScalar = AngularScalar;
        this.ForwardPod= ForwardPod;
        this.StrafPod = StrafPod;
        this.StdDev = StdDev;
        this.deviceName = deviceName;
    }

    @Override
    public void Init(Pose2d startingPos)
    {
        //Configure parameters for the pinpoint (normally useless because we will do our own calculations but just in case)
        odometryPinpoint.setOffsets(ForwardPod.yOffset, StrafPod.xOffset, DistanceUnit.METER);
        odometryPinpoint.setEncoderResolution((ForwardPod.encoderResolution)/(2*ForwardPod.wheelRadius*Math.PI), DistanceUnit.METER);
        odometryPinpoint.setEncoderDirections(ForwardPod.reverseEncoder? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                StrafPod.reverseEncoder? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD);

        // P1 (27/11) fix: the yaw scalar is written BEFORE resetPosAndIMU(), no longer after it.
        // Field finding (Cal03, 14/11): when the configured scalar differed from the one stored in the sensor (i.e. right
        // after Cal03 saved a new value), the write was done AFTER the IMU calibration and the Pinpoint did not come
        // back to READY within 1 s (init 2.1 s instead of 0.38 s); every motion was then refused with
        // "Pinpoint pas pret". Writing first lets the reset + READY wait below cover whatever the sensor does after a
        // write. Evidence that resetPosAndIMU() keeps the scalar: the value written by one OpMode is read back
        // unchanged by the next one, whose Init() has already called resetPosAndIMU().
        applyYawScalar();

        // Reset Pinpoint IMU and save starting encoder value.
        // T0.1: wait for the end of the calibration (outputs "on hold" while CALIBRATING, guide p.4) before writing
        // the position and reading the encoder reference. Bounded wait. P1: one retry (new reset) if READY is not
        // reached, instead of leaving the sensor in a state that blocks every calibration.
        long t0 = System.currentTimeMillis();
        readyAfterInit = false;
        initResets = 0;
        while (!readyAfterInit && initResets < 2)
        {
            odometryPinpoint.resetPosAndIMU();
            initResets++;
            readyAfterInit = waitReady(READY_TIMEOUT_MS);
        }
        readyWaitMs = System.currentTimeMillis() - t0;
        if (!readyAfterInit && failSoft && initWarning == null)
            initWarning = "Pinpoint pas pret apres " + readyWaitMs + " ms (etat " + odometryPinpoint.getDeviceStatus() + ") : position peut etre fausse";
        if (readyAfterInit)
        {
            // the scalar must still be the one written (checked again after the reset)
            double back = readNumber("getYawScalar");
            if (writeYawScalar && initWarning == null && !Double.isNaN(back) && Math.abs(back - yawScalar) > 1e-5)
                initProblem("Pinpoint : scalaire de yaw " + yawScalar + " perdu apres le reset de l'IMU (relu "
                        + back + ") -> ARRET. Mettre odometry.pinpoint.yawScalarMode=FACTORY et signaler ce message.");
            if (!Double.isNaN(back)) yawScalarInEffect = back;
        }
        odometryPinpoint.setPosition(new org.firstinspires.ftc.robotcore.external.navigation.Pose2D(DistanceUnit.METER,startingPos.xMeters,startingPos.yMeters,
                AngleUnit.RADIANS, startingPos.headingRadians));
        EstimatedPos = startingPos.copy(); // T0.1: defensive copy (the caller's object is not kept)

        odometryPinpoint.update();
        ForwardPodLastValue = odometryPinpoint.getEncoderX();
        if (ForwardPod.reverseEncoder)
        {
            ForwardPodLastValue = -ForwardPodLastValue;
        }

        StrafPodLastValue = odometryPinpoint.getEncoderY();
        if (StrafPod.reverseEncoder)
        {
            StrafPodLastValue = -StrafPodLastValue;
        }
        isInit = true;
    }

    /**
     * T-PIN. 1) reads and keeps the scalar present BEFORE any write; 2) CONFIG mode only: writes the wanted value,
     * reads it back, compares; on mismatch restores the previous value and STOPS the OpMode with a clear message.
     * FACTORY mode (default): no write. getYawScalar/getDeviceID/getDeviceVersion are documented (guide p.11, own I2C
     * read, ~2 ms each: init only); called by reflection because their exact signature in SDK 11.2.1 is not
     * confirmed (driver source not available).
     */
    private void applyYawScalar()
    {
        yawScalarBefore = readNumber("getYawScalar");
        deviceInfo = "id=" + fmt(readNumber("getDeviceID")) + " version=" + fmt(readNumber("getDeviceVersion"));
        if (!writeYawScalar)
        {
            yawScalarInEffect = yawScalarBefore;
            return;
        }
        if (Double.isNaN(yawScalarBefore))
        {
            initProblem("Pinpoint : scalaire de yaw illisible, impossible de verifier une ecriture. "
                    + "Mettre odometry.pinpoint.yawScalarMode=FACTORY.");
            return; // fail-soft: nothing written, sensor value kept
        }
        // F2: write only if the value changes, then WAIT for READY again (the sensor may go through another state
        // after a write: "sensor not ready" lock-up observed in Cal03 on 22/10).
        if (Math.abs(yawScalarBefore - yawScalar) > 1e-6)
        {
            odometryPinpoint.setYawScalar(yawScalar);
            long t0 = System.currentTimeMillis();
            while (System.currentTimeMillis() - t0 < 1000)
            {
                odometryPinpoint.update();
                if (odometryPinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY && System.currentTimeMillis() - t0 >= 50) break;
                try { Thread.sleep(10); } catch (InterruptedException e) { Thread.currentThread().interrupt(); break; }
            }
            postWriteWaitMs = System.currentTimeMillis() - t0;
            postWriteStatus = String.valueOf(odometryPinpoint.getDeviceStatus());
        }
        double back = readNumber("getYawScalar");
        if (Double.isNaN(back) || Math.abs(back - yawScalar) > 1e-5)
        {
            odometryPinpoint.setYawScalar(yawScalarBefore); // roll back
            initProblem("Pinpoint : scalaire de yaw ecrit " + yawScalar + " mais relu " + back
                    + " -> ARRET. Valeur precedente " + yawScalarBefore + " restauree.");
            yawScalarInEffect = yawScalarBefore;
            return;
        }
        yawScalarInEffect = back;
    }

    /**
     * P1: waits for the READY status after a resetPosAndIMU(). Minimum READY_MIN_WAIT_MS: right after the command the
     * sensor may still answer READY before it has started calibrating, so nothing is concluded before the announced
     * calibration time (~0.25 s).
     *
     * @return true if READY was reached within timeoutMs
     */
    private boolean waitReady(long timeoutMs)
    {
        long t0 = System.currentTimeMillis();
        while (System.currentTimeMillis() - t0 < timeoutMs)
        {
            odometryPinpoint.update();
            if (odometryPinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                    && System.currentTimeMillis() - t0 >= READY_MIN_WAIT_MS) return true;
            try { Thread.sleep(10); } catch (InterruptedException e) { Thread.currentThread().interrupt(); return false; }
        }
        return false;
    }

    /** P1: number of resetPosAndIMU() used at init (1 = normal, 2 = READY needed a retry). */
    public int GetInitResets() { return initResets; }

    // ---- C1: fail-soft mode (competition OpModes) ----
    private boolean failSoft = false;
    private String initWarning = null;

    /**
     * C1: when true (match OpModes), a yaw-scalar problem at init no longer stops the OpMode: the previous value is kept
     * (or restored), the problem is available through {@link #GetInitWarning()} for display, and the robot runs with the
     * scalar actually in the sensor (a heading scale error of ~0.1 % is far better than no robot). Must be called before
     * Init(). false (default) = calibration behaviour, where a wrong scalar must stop everything.
     */
    public void SetFailSoft(boolean f) { failSoft = f; }

    /** C1: problem met at init in fail-soft mode, or null. */
    public String GetInitWarning() { return initWarning; }

    /** C1: stops (normal mode) or records a warning (fail-soft mode). */
    private void initProblem(String msg)
    {
        if (!failSoft) throw new IllegalStateException(msg);
        initWarning = msg;
    }

    private double readNumber(String method)
    {
        try
        {
            Object v = odometryPinpoint.getClass().getMethod(method).invoke(odometryPinpoint);
            return v instanceof Number ? ((Number) v).doubleValue() : Double.NaN;
        }
        catch (Exception e)
        {
            return Double.NaN;
        }
    }

    private static String fmt(double v)
    {
        return Double.isNaN(v) ? "?" : String.valueOf((long) v);
    }

    /** T-PIN: puts back into the sensor the value read before init (if it was changed). */
    public void RestoreYawScalarBeforeInit()
    {
        if (writeYawScalar && !Double.isNaN(yawScalarBefore)) odometryPinpoint.setYawScalar(yawScalarBefore);
    }

    // ---- T7 (Cal03): read access to the raw measurements of the last Update() ----
    private double lastRawHeading = 0.0;

    /** FORWARD_POD count after software negation (same value as the one integrated). */
    public int GetForwardPodCount() { return ForwardPodLastValue; }
    /** STRAF_POD count after software negation. */
    public int GetStrafPodCount() { return StrafPodLastValue; }
    /** Heading read from the sensor (normalized to [-pi, pi] by SDK 11.2.1, measured on 18/10). */
    public double GetRawHeading() { return lastRawHeading; }
    public OdometryPod GetForwardPod() { return ForwardPod; }
    public OdometryPod GetStrafPod() { return StrafPod; }

    public double GetYawScalarBefore() { return yawScalarBefore; }

    // ---- F2: sensor status diagnostics ----
    private long postWriteWaitMs = -1;
    private String postWriteStatus = "pas d'ecriture";
    /** Sensor status at the last bulk read (READY, CALIBRATING, NOT_READY, FAULT_...). */
    public String GetDeviceStatusName() { return String.valueOf(odometryPinpoint.getDeviceStatus()); }
    /** Time waited for READY after writing the scalar (-1 if nothing was written) and the status obtained. */
    public String GetPostWriteInfo() { return postWriteWaitMs < 0 ? postWriteStatus : postWriteWaitMs + " ms -> " + postWriteStatus; }
    public double GetYawScalarInEffect() { return yawScalarInEffect; }
    public boolean IsYawScalarWritten() { return writeYawScalar; }
    public String GetDeviceInfo() { return deviceInfo; }

    @Override
    public void SetPosition(Pose2d pos)
    {
        EstimatedPos = pos.copy(); // T0.1: defensive copy
        odometryPinpoint.setPosition(new org.firstinspires.ftc.robotcore.external.navigation.Pose2D(DistanceUnit.METER,pos.xMeters,pos.yMeters,
                AngleUnit.RADIANS, pos.headingRadians));
    }

    @Override
    public Pose2d Update()
    {
        //Get sensor values reversing values if needed
        odometryPinpoint.update();
        double newHeading = odometryPinpoint.getHeading(AngleUnit.RADIANS);

        int ForwardPodValue = odometryPinpoint.getEncoderX();
        if (ForwardPod.reverseEncoder)
        {
            ForwardPodValue = -ForwardPodValue;
        }

        int StrafPodValue = odometryPinpoint.getEncoderY();
        if (StrafPod.reverseEncoder)
        {
            StrafPodValue = -StrafPodValue;
        }

        //Calculate deltas
        double dHeading = newHeading - EstimatedPos.headingRadians;

        //Prevent errors when the heading passes from PI to minus PI
        if (dHeading > Math.PI)
        {
            dHeading -= 2*Math.PI;
        }
        if (dHeading < -Math.PI)
        {
            dHeading += 2*Math.PI;
        }

        double dForwardPod = ForwardPodValue - ForwardPodLastValue;
        double dStrafPod = StrafPodValue - StrafPodLastValue;

        //Convert values in meters and correct errors caused by offsets
        double CorrectedForwardPodValue = dForwardPod*ForwardPod.metersPerCount - dHeading*ForwardPod.headingCorrectionFactor;
        double CorrectedStrafPodValue = dStrafPod*StrafPod.metersPerCount - dHeading*StrafPod.headingCorrectionFactor;

        // S4 (N20): robot displacement = INVERSE of the pod matrix (reading_i = u_i . v). The former formula (transpose)
        // was exact only for perfectly perpendicular pods: with an orthogonality defect eps it left a coupling
        // ~sin(eps) between axes, EVEN with the right angle. At 0 / 90 deg both formulas agree (det = 1).
        double cF = Math.cos(ForwardPod.headingOffset), sF = Math.sin(ForwardPod.headingOffset);
        double cS = Math.cos(StrafPod.headingOffset), sS = Math.sin(StrafPod.headingOffset);
        double det = cF * sS - sF * cS; // = sin(angle between the pods)
        double forward = ( sS * CorrectedForwardPodValue - sF * CorrectedStrafPodValue) / det;
        double strafe  = (-cS * CorrectedForwardPodValue + cF * CorrectedStrafPodValue) / det;

        // Field-frame increment using the MID-STEP heading (midpoint rule)
        double midHeading = EstimatedPos.headingRadians+dHeading/2.0;
        double dX = Math.cos(midHeading)*forward - Math.sin(midHeading)*strafe;
        double dY = Math.sin(midHeading)*forward + Math.cos(midHeading)*strafe;


        EstimatedPos.headingRadians = newHeading;
        EstimatedPos.xMeters += dX;
        EstimatedPos.yMeters += dY;

        //Save the encoder values for the next loop
        ForwardPodLastValue = ForwardPodValue;
        StrafPodLastValue = StrafPodValue;
        lastRawHeading = newHeading; // T7: exposed for Cal03

        //Return the estimated pos
        return EstimatedPos.copy(); // T0.1: a copy is returned
    }

    @Override
    public Pose2d GetLastEstimatedPos()
    {
        return EstimatedPos.copy(); // T0.1: a copy is returned
    }

    @Override
    public boolean IsReady()
    {
        return odometryPinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY && isInit;
    }

    @Override
    public Pose2d GetStdDev()
    {
        return StdDev;
    }

    @Override
    public Pose2d GetAnalysedAxes() {return new Pose2d(1,1,1);}

    @Override
    public String GetSensorName()
    {
        return deviceName;
    }

    /** T0.1: true if READY was reached at init before the timeout. */
    public boolean WasReadyAfterInit() { return readyAfterInit; }

    /** T0.1: time waited for READY at init (ms). */
    public long GetReadyWaitMs() { return readyWaitMs; }

    public GoBildaPinpointDriver.DeviceStatus GetDeviceStatus()
    {
        return odometryPinpoint.getDeviceStatus();
    }


    public void SetAngularScalar(double AngularScalar)
    {
        odometryPinpoint.setYawScalar(AngularScalar);
    }

    public float GetAngularScalar()
    {
        return odometryPinpoint.getYawScalar();
    }

    /**
     * Geometry of one odometry pod in the robot frame. headingOffset = direction of the measured motion
     * (0 = forward pod, pi/2 = strafe pod). headingCorrectionFactor k = x sin(phi) - y cos(phi) is the distance the pod
     * reads per radian of robot rotation about the tracking point (see class documentation).
     */
    public static class OdometryPod
    {
        public double xOffset; //in m
        public double yOffset; //in m
        public double headingOffset; //in radians
        public double wheelRadius; //in m
        public double encoderResolution; //in CPR
        public boolean reverseEncoder;

        public double metersPerCount; //in m/Count
        public double headingCorrectionFactor; //in m

        public OdometryPod(double xOffset, double yOffset, double headingOffset, double wheelRadius, double encoderResolution, boolean reverseEncoder)
        {
            this.xOffset = xOffset;
            this.yOffset = yOffset;
            this.headingOffset = headingOffset;
            this.wheelRadius = wheelRadius;
            this.encoderResolution = encoderResolution;
            this.reverseEncoder = reverseEncoder;

            this.metersPerCount = 2*Math.PI*this.wheelRadius/this.encoderResolution;
            this.headingCorrectionFactor = xOffset*Math.sin(headingOffset) - yOffset*Math.cos(headingOffset);
        }
    }
}