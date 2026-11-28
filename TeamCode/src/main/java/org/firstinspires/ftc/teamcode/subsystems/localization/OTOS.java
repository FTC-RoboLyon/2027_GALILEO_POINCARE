/*******************************************************************************
 *
 * File        : OTOS.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : SparkFun OTOS optical sensor wrapper (monitor / optional fusion partner): offsets,
 *               angular and linear scalars written with read-back, pose reading.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.FIRST.localization.LocalizationSensor;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;

/**
 * {@link LocalizationSensor} wrapper of the SparkFun Optical Tracking Odometry Sensor (mouse-like optical flow +
 * IMU, integrated on the sensor itself).
 *
 * <p>Role in this release: independent MONITOR of the Pinpoint (DeadWheelLocalizer); fusion weight 0 by default.
 * Scalars are written with read-back because the sensor stores them to 0.001 and the driver rounds them.</p>
 *
 * <p><b>Open point (docs/ETUDE_OTOS.md):</b> the 20/10 log shows a lever-arm error of about 276 mm, consistent with
 * otos.xOffset / otos.yOffset being swapped (or with SparkFun's offset frame convention). The physical position of
 * the sensor must be measured before any OTOS result (scale, fusion) is trusted. Deferred by the team.</p>
 */
public class OTOS implements LocalizationSensor {
    private final SparkFunOTOS otos;
    private Pose2d EstimatedPos = new Pose2d();
    private boolean isInit = false;
    private final String deviceName;

    private Pose2d StdDev;

    public OTOS(HardwareMap hmap, String deviceName, double xOffset, double yOffset, double headingOffset, Pose2d StdDev, double AngularScalar) {
        otos = hmap.get(SparkFunOTOS.class, deviceName);

        otos.setLinearUnit(DistanceUnit.METER);
        otos.setAngularUnit(AngleUnit.RADIANS);
        otos.setOffset(new SparkFunOTOS.Pose2D(xOffset, yOffset, headingOffset));
        applyAngularScalar(AngularScalar); // S2: write + read back (resolution 0.001, driver rounding: N12)

        this.StdDev = StdDev;
        this.deviceName = deviceName;
    }

    @Override
    public void Init(Pose2d startingPos) {
        otos.calibrateImu();
        otos.resetTracking();
        otos.setPosition(new SparkFunOTOS.Pose2D(startingPos.xMeters, startingPos.yMeters, startingPos.headingRadians));
        EstimatedPos = startingPos;
        isInit = true;
    }

    @Override
    public void SetPosition(Pose2d pos) {
        otos.setPosition(new SparkFunOTOS.Pose2D(pos.xMeters, pos.yMeters, pos.headingRadians));
        EstimatedPos = pos;
    }

    @Override
    public Pose2d Update()
    {
        SparkFunOTOS.Pose2D pos = otos.getPosition();
        EstimatedPos = new Pose2d(pos.x, pos.y, pos.h);
        return EstimatedPos;
    }

    @Override
    public boolean IsReady()
    {
        return otos.isConnected() && isInit;
    }

    @Override
    public Pose2d GetLastEstimatedPos()
    {
        return EstimatedPos;
    }

    @Override
    public Pose2d GetStdDev() {
        return StdDev;
    }

    @Override
    public Pose2d GetAnalysedAxes() {return new Pose2d(1,1,1);}

    @Override
    public String GetSensorName()
    {
        return deviceName;
    }

    // ---- S2: angular scalar written with read-back ----
    private double requestedAngularScalar = Double.NaN;
    private double effectiveAngularScalar = Double.NaN;

    /**
     * The sensor stores the scale to 0.001 and the driver rounds badly below 1 (0.995 requested -&gt; 0.996 read back,
     * found on 18/10). We try the target and its neighbours at +/-0.001 and +/-0.002, and keep the WRITTEN value whose
     * READ-BACK is closest to the target. No assumption about the driver. Init only: each write/read is an I2C
     * transaction.
     */
    private double applyAngularScalar(double target)
    {
        requestedAngularScalar = target;
        double[] offsets = {0.0, -0.001, 0.001, -0.002, 0.002};
        double bestWritten = target, bestError = Double.MAX_VALUE;
        for (double o : offsets)
        {
            otos.setAngularScalar(target + o);
            double read = otos.getAngularScalar();
            double err = Math.abs(read - target);
            if (err < bestError - 1e-9)
            {
                bestError = err;
                bestWritten = target + o;
            }
            if (err < 0.0005) break;
        }
        otos.setAngularScalar(bestWritten);
        effectiveAngularScalar = otos.getAngularScalar();
        return effectiveAngularScalar;
    }

    // ---- S3: LINEAR scale written with read-back (by reflection: SparkFun driver methods not verified in this SDK;
    //      if absent, value NaN and nothing is written) ----
    private double requestedLinearScalar = Double.NaN, effectiveLinearScalar = Double.NaN;

    public double SetLinearScalar(double target)
    {
        requestedLinearScalar = target;
        double[] offsets = {0.0, -0.001, 0.001, -0.002, 0.002};
        double bestWritten = target, bestError = Double.MAX_VALUE;
        for (double o : offsets)
        {
            if (!invokeSet("setLinearScalar", target + o)) { effectiveLinearScalar = Double.NaN; return Double.NaN; }
            double read = invokeGet("getLinearScalar");
            double err = Math.abs(read - target);
            if (err < bestError - 1e-9) { bestError = err; bestWritten = target + o; }
            if (err < 0.0005) break;
        }
        invokeSet("setLinearScalar", bestWritten);
        effectiveLinearScalar = invokeGet("getLinearScalar");
        return effectiveLinearScalar;
    }

    public double GetRequestedLinearScalar() { return requestedLinearScalar; }
    public double GetEffectiveLinearScalar() { return effectiveLinearScalar; }

    private boolean invokeSet(String m, double v)
    {
        try { otos.getClass().getMethod(m, double.class).invoke(otos, v); return true; }
        catch (Exception e) { return false; }
    }

    private double invokeGet(String m)
    {
        try { Object r = otos.getClass().getMethod(m).invoke(otos); return r instanceof Number ? ((Number) r).doubleValue() : Double.NaN; }
        catch (Exception e) { return Double.NaN; }
    }

    public double GetRequestedAngularScalar() { return requestedAngularScalar; }
    public double GetEffectiveAngularScalar() { return effectiveAngularScalar; }

    public double GetAngularScalar()
    {
        return otos.getAngularScalar();
    }

    public void SetAngularScalar(double AngularScalar)
    {
        applyAngularScalar(AngularScalar);
    }
}