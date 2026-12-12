/*******************************************************************************
 *
 * File        : PidRBL.java (v5.1)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Advanced PID controller class implementing
 *               Proportional-Integral-Derivative control. Supports real-time
 *               update, input/output clamping, continuous inputs (angle
 *               wrap-around) and back-calculation anti-windup.
 *
 * Authors     : Gaspard (2023), last update by AKA (09/2026)
 *               and inspired by Team 1678
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
 
package org.firstinspires.ftc.LyonLib.FIRST.control;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.DebugUtils;
 
import org.firstinspires.ftc.LyonLib.FIRST.utils.UtilsRBL;
 
public class PidRBL
{
 
    private double kP;
    private double kI;
    private double kD;
 
    // Anti-windup back-calculation gain. Auto-derived from kP/kI unless the
    // user calls setAntiWindupGain() to take manual control.
    private double kAW = 0.0;
    private boolean antiWindupGainManuallySet = false;
 
    private double outputMin = -1.0;
    private double outputMax = 1.0;
 
    private double inputMin = 0.0;
    private double inputMax = 0.0;
 
    private boolean isContinuous = false;
    private boolean isInputLimitsActive = false;
 
    private boolean isfirstRun = true;
 
    private double previousMeasurement = 0.0;
    private double integrative = 0.0;
    private double setpoint = 0.0;
    private double currentError = 0.0;
    private double output = 0.0;
    private boolean saturated = false;
 
    private double lastTimestamp = 0.0;
 
    // Time step for the PID controller. Defaults to the standard 20ms FRC/FTC
    // loop period; override with setDeltaTime() if your loop period differs.
    // NOTE: this is a library-local default and intentionally does not
    // depend on any robot-project-specific configuration class.
    private double dt = 0.02;
 
    public PidRBL()
    {
        this(0.0, 0.0, 0.0);
    }
 
    public PidRBL(double kP, double kI, double kD)
    {
        setGains(kP, kI, kD);
    }
 
    public PidRBL(double kP, double kI, double kD, double dt)
    {
        setDeltaTime(dt);
        setGains(kP, kI, kD);
    }
 
    /** Sets the loop period used by calculate(measurement)/calculate(setpoint, measurement). */
    public void setDeltaTime(double deltaTime)
    {
        if (DebugUtils.assertion(deltaTime > 0.0, "PidRBL: Delta time must be positive"))
            dt = deltaTime;
    }
 
    public double getDeltaTime()
    {
        return dt;
    }
 
    /**
     * Sets the PID gains. Also refreshes the auto-derived anti-windup gain
     * (kAW = kI / kP) unless setAntiWindupGain() was called to override it.
     */
    public void setGains(double kP, double kI, double kD)
    {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
 
        if (!antiWindupGainManuallySet)
            recomputeDefaultAntiWindupGain();
    }
 
    private void recomputeDefaultAntiWindupGain()
    {
        if (kP != 0.0)
        {
            // Standard back-calculation heuristic: choose the tracking time
            // constant Tt = Ti = kP / kI, so kAW = 1/Tt = kI / kP.
            kAW = kI / kP;
        }
        else if (kI != 0.0)
        {
            kAW = 0.0;
            DebugUtils.errorLog("PidRBL: kP = 0 with kI != 0 -> default anti-windup gain is undefined. "
                + "Call setAntiWindupGain(...) manually if you observe integrator windup.");
        }
        else
        {
            kAW = 0.0;
        }
    }
 
    /** Manually overrides the anti-windup back-calculation gain. */
    public void setAntiWindupGain(double kAW)
    {
        this.kAW = kAW;
        antiWindupGainManuallySet = true;
    }
 
    /** Reverts to the auto-derived anti-windup gain (kAW = kI / kP). */
    public void clearManualAntiWindupGain()
    {
        antiWindupGainManuallySet = false;
        recomputeDefaultAntiWindupGain();
    }
 
    public double getAntiWindupGain()
    {
        return kAW;
    }
 
    public void setSetpoint(double setpoint)
    {
        if (isContinuous && (inputMax - inputMin) > 0.0)
            this.setpoint = UtilsRBL.inputModulus(setpoint, inputMin, inputMax);
        else if (isInputLimitsActive)
            this.setpoint = UtilsRBL.clamp(inputMin, setpoint, inputMax);
        else
        {
            if (isContinuous)
                DebugUtils.errorLog("PidRBL: continuous mode is enabled but input limits are not set "
                    + "(call setInputLimits(min, max)); setpoint will not be wrapped.");
            this.setpoint = setpoint;
        }
    }
 
    /**
     * Sets the output limits for the PID controller.
     *
     * @param min The minimum output value.
     * @param max The maximum output value.
     */
    public void setOutputLimits(double min, double max)
    {
        if (!DebugUtils.assertion(min < max, "PidRBL: Output minimum must be less than output maximum."))
        {
            // Competition-mode fallback: reorder so the clamp never inverts.
            double lo = Math.min(min, max);
            double hi = Math.max(min, max);
            min = lo;
            max = hi;
        }
        outputMin = min;
        outputMax = max;
    }
 
    public void setInputLimits(double min, double max)
    {
        DebugUtils.assertion(min < max, "PidRBL: Input minimum must be less than the input maximum.");
        inputMin = Math.min(min, max);
        inputMax = Math.max(min, max);
    }
 
    public void setInputLimits(boolean isActive)
    {
        isInputLimitsActive = isActive;
    }
 
    public void setContinuous(boolean isContinuous)
    {
        this.isContinuous = isContinuous;
    }
 
    public double getKP() { return kP; }
    public double getKI() { return kI; }
    public double getKD() { return kD; }
    public double getError() { return currentError; }
    public double getSetpoint() { return setpoint; }
    /** True if the last output was clamped by the output limits. */
    public boolean isSaturated() { return saturated; }
 
    public String getState()
    {
        StringBuilder state = new StringBuilder("PID State: \n");
 
        state.append("KP: ").append(kP).append("\n");
        state.append("KI: ").append(kI).append("\n");
        state.append("KD: ").append(kD).append("\n");
        state.append("KAW: ").append(kAW).append("\n");
        state.append("Setpoint: ").append(setpoint).append("\n");
        state.append("Input Min: ").append(inputMin).append("\n");
        state.append("Input Max: ").append(inputMax).append("\n");
        state.append("Current Error: ").append(currentError).append("\n");
        state.append("Output: ").append(output).append("\n");
        state.append("Output Min: ").append(outputMin).append("\n");
        state.append("Output Max: ").append(outputMax).append("\n");
        state.append("Saturated: ").append(saturated).append("\n");
        state.append("Last Timestamp: ").append(lastTimestamp).append("\n");
        state.append("Delta Time: ").append(dt).append("\n");
        state.append("Is Continuous: ").append(isContinuous).append("\n");
        state.append("Integrative: ").append(integrative).append("\n");
        state.append("Previous Measurement: ").append(previousMeasurement).append("\n");
        return state.toString();
    }
 
    @Override
    public String toString()
    {
        return getState();
    }
 
    /**
     * Calculates the PID output using a real timestamp.
     *
     * @param measurement The current value of the system being controlled.
     * @param timestamp   The current time in seconds.
     * @return The PID output value.
     */
    public double calculateWithRealTime(double measurement, double timestamp)
    {
        if (isfirstRun)
        {
            lastTimestamp = timestamp;
            previousMeasurement = measurement;
            isfirstRun = false;
        }
        else
        {
            double elapsed = timestamp - lastTimestamp;
 
            if (!DebugUtils.assertion(elapsed > 0.0,
                "PidRBL: Timestamp must be non-decreasing (dt must be positive)."))
            {
                // Reject the bad sample WITHOUT touching lastTimestamp or
                // previousMeasurement, so the time reference is not corrupted
                // for the next (hopefully valid) call.
                return output;
            }
 
            dt = elapsed;
            lastTimestamp = timestamp;
        }
 
        currentError = setpoint - measurement;
 
        if (isContinuous)
        {
            double range = inputMax - inputMin;
            if (range > 0.0)
                currentError = UtilsRBL.inputModulus(currentError, -range / 2.0, range / 2.0);
            else
                DebugUtils.assertion(false, "PidRBL: Input range must be positive for continuous mode.");
        }
 
        integrative += currentError * dt;
 
        double unsaturated =
                kP * currentError +
                kI * integrative +
                (-kD * ((measurement - previousMeasurement) / dt));
 
        previousMeasurement = measurement;
 
        output = UtilsRBL.clamp(outputMin, unsaturated, outputMax);
        saturated = (output != unsaturated);
 
        // Back-calculation anti-windup: pull the integrator back toward
        // consistency with the actually-applied (saturated) output.
        integrative += kAW * (output - unsaturated) * dt;
 
        return output;
    }
 
    public double calculateWithRealTime(double setpoint, double measurement, double timestamp)
    {
        setSetpoint(setpoint);
        return calculateWithRealTime(measurement, timestamp);
    }
 
    /** Calculates the PID output using the configured dt (default 20ms). */
    public double calculate(double measurement)
    {
        return calculateWithRealTime(measurement, lastTimestamp + dt);
    }
 
    public double calculate(double setpoint, double measurement)
    {
        setSetpoint(setpoint);
        return calculateWithRealTime(measurement, lastTimestamp + dt);
    }
 
    /**
     * Resets the controller state, setting the setpoint to the current
     * measurement to avoid a derivative/integral kick on re-enable.
     *
     * @param measurement The current measurement value.
     */
    public void reset(double measurement)
    {
        reset(measurement, false);
    }
 
    /**
     * Resets the controller state.
     *
     * @param measurement      The current measurement value.
     * @param preserveSetpoint If false (matches the historical behavior),
     *                         the setpoint is overwritten with {@code measurement}
     *                         to avoid a kick. If true, the previously configured
     *                         setpoint is kept, so error/integral resume toward
     *                         the real target instead of silently holding position.
     */
    public void reset(double measurement, boolean preserveSetpoint)
    {
        if (!preserveSetpoint)
            setSetpoint(measurement);
 
        previousMeasurement = measurement;
        currentError = preserveSetpoint ? (setpoint - measurement) : 0.0;
        output = 0.0;
        saturated = false;
        isfirstRun = true;
        resetIntegrative();
    }
 
    public void reset(double measurement, double timestamp)
    {
        lastTimestamp = timestamp;
        reset(measurement);
    }
 
    public void resetIntegrative()
    {
        integrative = 0.0;
    }
}