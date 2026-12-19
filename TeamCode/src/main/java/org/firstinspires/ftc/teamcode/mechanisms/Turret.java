/*******************************************************************************
 *
 * File        : Turret.java (v2.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : Turret carrying the shooter: position control with a PidRBL (P only), two positions (0 and PI),
 *               physical limits [0, PI] (positive = direct = counter-clockwise seen from above).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.FIRST.control.PidRBL;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FIRST.utils.EdgeDetector;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.Locale;

/**
 * Turret (12/12/2026). Angle 0 = shooter toward the robot front, PI = toward the rear, reached by turning in the
 * DIRECT sense (counter-clockwise seen from above, through the robot's left). The turret cannot go outside [0, PI].
 *
 * <h2>Zero</h2>
 * No homing. The turret is in the robot axis (0, against its stop) when the robot is powered on. The encoder is
 * zeroed at the FIRST init after the app starts (= power-on) and then kept: the hub keeps counting between OpModes
 * (autonomous -> TeleOp, OpMode restarted), even if the turret is turned by hand. After a "Restart Robot", put the
 * turret back in the axis before INIT.
 *
 * <h2>Operator (gamepad 2)</h2>
 * Cross (a) = go to 0 (front), Triangle (y) = go to PI (rear). Nothing moves before the first press: the motor
 * is off (brake). The buttons do nothing while {@link #CALIBRATED} is false.
 *
 * <h2>Safety</h2>
 * Targets clamped inside the stops ({@link #MARGIN_RAD}); no power toward the outside at or beyond a stop;
 * power limited to {@link #MAX_POWER}; stall cut-off (power without movement for {@link #STALL_TIME_S}): the motor
 * stays off until the next button press.
 */
public final class Turret implements Mechanism
{
    public static final String MOTOR = "Turret";

    // ---- Values from the "Calib - Tourelle" OpMode: copy them here, then set CALIBRATED = true ----
    /** false = the operator buttons are ignored (the turret is never driven) and the shooter ignores the angle. */
    public static final boolean CALIBRATED = true;
    /** Positive power must turn the turret in the DIRECT sense (counter-clockwise seen from above). */
    public static final boolean MOTOR_REVERSED = false;
    /** The angle must INCREASE when the turret turns in the direct sense. */
    public static final boolean ENCODER_REVERSED = false;
    /** Proportional gain of the PidRBL: power per radian of error. */
    public static final double KP = 2.50;
    /** Total reduction motor -> turret (team: 4 x 5.23). Checked by the calibration (measure between the stops). */
    public static final double REDUCTION = 4 * 5.23;

    // ---- Geometry and limits ----
    /** Motor encoder: ticks per MOTOR revolution (bare motor, before the reduction). */
    public static final double TICKS_PER_MOTOR_REV = 28;
    /** Physical stops (rad): 0 = robot front, PI = rear, direct sense. */
    public static final double LIMIT_MIN_RAD = 0.0, LIMIT_MAX_RAD = Math.PI;
    /** The two targets stay this far inside the stops, so the turret never drives into a stop. */
    public static final double MARGIN_RAD = Math.toRadians(3.0);
    public static final double FRONT_RAD = LIMIT_MIN_RAD + MARGIN_RAD, BACK_RAD = LIMIT_MAX_RAD - MARGIN_RAD;
    /** Maximum power (PidRBL output limits) = speed limit. P alone brakes late: the overshoot grows with the speed, so
     *  this is the main safety setting (checked in calibration: the overshoot must stay under MARGIN_RAD). */
    public static final double MAX_POWER = 0.5;
    /** Stall: |power| >= STALL_POWER and |speed| < STALL_SPEED_RAD_S for STALL_TIME_S -> motor off. */
    public static final double STALL_POWER = 0.25, STALL_SPEED_RAD_S = Math.toRadians(10), STALL_TIME_S = 0.5;

    /** Encoder zeroed once per app start (power-on): kept between OpModes. */
    private static boolean zeroed = false;
    /** Shooter orientation relative to the robot (rad), read by the Shooter; 0 while not calibrated. */
    private static volatile double shooterAngle = 0.0;

    /** Turret angle for the Shooter (rad, 0 = robot front). 0 while {@link #CALIBRATED} is false. */
    public static double shooterAngleRad() { return shooterAngle; }

    private DcMotorEx motor;
    private RealtimeLogger log;
    private final PidRBL pid = new PidRBL(KP, 0.0, 0.0);
    private final EdgeDetector frontBtn = new EdgeDetector(), backBtn = new EdgeDetector();
    private final boolean calibration;           // calibration OpMode: settings changeable, buttons always active

    private boolean motorReversed = MOTOR_REVERSED, encoderReversed = ENCODER_REVERSED;
    private double ticksPerRad = TICKS_PER_MOTOR_REV * REDUCTION / (2 * Math.PI);
    private double maxPower = MAX_POWER;
    private double target = Double.NaN;          // rad; NaN = not driven
    private double manualPower = Double.NaN;     // calibration only: open loop, no limit
    private double angle = 0, speed = 0, out = 0;
    private boolean stalled = false;
    private double stallSince = -1;

    /** Match: settings of the constants above. */
    public Turret() { this(false); }

    /** @param calibration true for the calibration OpMode only (settings changeable at runtime, no CALIBRATED gate). */
    public Turret(boolean calibration) { this.calibration = calibration; }

    @Override public String name() { return "Turret"; }

    @Override
    public void init(HardwareMap hw, RobotConfig cfg, RealtimeLogger log)
    {
        this.log = log;
        shooterAngle = 0.0;
        motor = hw.get(DcMotorEx.class, MOTOR);
        motor.setPower(0);
        // Direction handled in software (motorReversed / encoderReversed): the motor stays FORWARD, so changing one
        // setting in calibration never changes the other.
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (!zeroed)
        {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            zeroed = true;
            log.event("Mech", "Tourelle : zero encodeur (premier init depuis l'allumage)");
        }
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // our own P loop on the power; the encoder keeps counting
        pid.setOutputLimits(-maxPower, maxPower);
        pid.setInputLimits(LIMIT_MIN_RAD, LIMIT_MAX_RAD);
        pid.setInputLimits(true);                            // setpoint clamped to the physical range
    }

    @Override
    public void teleop(Gamepad driver, Gamepad operator)
    {
        boolean front = frontBtn.rising(operator.a), back = backBtn.rising(operator.y);
        if (!CALIBRATED && !calibration) return;
        if (front) goTo(FRONT_RAD);
        if (back) goTo(BACK_RAD);
    }

    /** Position target (rad), clamped inside the stops. Clears a stall. */
    public void goTo(double rad)
    {
        target = Math.max(FRONT_RAD, Math.min(BACK_RAD, rad));
        manualPower = Double.NaN;
        stalled = false;
        stallSince = -1;
        log.event("Mech", String.format(Locale.ROOT, "Tourelle : cible %.1f deg", Math.toDegrees(target)));
    }

    @Override
    public void periodic(double now)
    {
        double sign = encoderReversed ? -1.0 : 1.0;
        angle = sign * motor.getCurrentPosition() / ticksPerRad;
        speed = sign * motor.getVelocity() / ticksPerRad;
        shooterAngle = CALIBRATED || calibration ? angle : 0.0;

        double o = 0.0;
        if (!Double.isNaN(manualPower))
        {
            o = manualPower;                                    // calibration: operator holds the button, low power
        }
        else if (!Double.isNaN(target))
        {
            o = pid.calculateWithRealTime(target, angle, now);  // P only, output in [-maxPower, maxPower]
            if (angle <= LIMIT_MIN_RAD && o < 0) o = 0.0;       // never push further past a stop
            if (angle >= LIMIT_MAX_RAD && o > 0) o = 0.0;
            if (Math.abs(o) >= STALL_POWER && Math.abs(speed) < STALL_SPEED_RAD_S)
            {
                if (stallSince < 0) stallSince = now;
                else if (!stalled && now - stallSince >= STALL_TIME_S)
                {
                    stalled = true;
                    log.event("Mech", String.format(Locale.ROOT, "Tourelle BLOQUEE a %.1f deg (cible %.1f) : moteur coupe",
                            Math.toDegrees(angle), Math.toDegrees(target)));
                }
            }
            else stallSince = -1;
            if (stalled) o = 0.0;
        }
        out = o;
        motor.setPower(motorReversed ? -o : o);

        log.log("Mech/Turret/OrientationDeg", Math.toDegrees(angle));
        log.log("Mech/Turret/SpeedDegS", Math.toDegrees(speed));
        log.log("Mech/Turret/TargetDeg", Double.isNaN(target) ? Double.NaN : Math.toDegrees(target));
        log.log("Mech/Turret/Power", out);
        log.log("Mech/Turret/Stalled", stalled);
    }

    @Override public void stop() { if (motor != null) motor.setPower(0); out = 0; target = Double.NaN; manualPower = Double.NaN; }

    @Override public String status()
    {
        if (!CALIBRATED && !calibration) return String.format(Locale.ROOT, "Tourelle NON CALIBREE (boutons inactifs) %.0f deg", Math.toDegrees(angle));
        if (stalled) return "Tourelle BLOQUEE : moteur coupe, rappuyer Croix ou Triangle";
        if (Double.isNaN(target)) return String.format(Locale.ROOT, "Tourelle libre %.0f deg (Croix = avant, Triangle = arriere)", Math.toDegrees(angle));
        return String.format(Locale.ROOT, "Tourelle %.0f -> %.0f deg", Math.toDegrees(angle), Math.toDegrees(target));
    }

    // ---- Accessors ----
    public double getOrientationDeg() { return Math.toDegrees(angle); }
    public double getAngleRad() { return angle; }
    public double getSpeedRadS() { return speed; }
    public double getTargetRad() { return target; }
    public double getPower() { return out; }
    public boolean isStalled() { return stalled; }
    public int getRawTicks() { return motor.getCurrentPosition(); }

    // ---- Calibration OpMode only ----
    /** Open-loop power (calibration only), NaN = off. No limit: the operator holds the button at low power. */
    public void setManualPower(double p) { if (calibration) { manualPower = p; if (!Double.isNaN(p)) target = Double.NaN; } }
    public void setKp(double kp) { if (calibration) pid.setGains(kp, 0.0, 0.0); }
    public void setMaxPower(double p) { if (calibration && p > 0 && p <= 1) { maxPower = p; pid.setOutputLimits(-p, p); } }
    public double getMaxPower() { return maxPower; }
    public double getKp() { return pid.getKP(); }
    public void setMotorReversed(boolean r) { if (calibration) motorReversed = r; }
    public boolean isMotorReversed() { return motorReversed; }
    public void setEncoderReversed(boolean r) { if (calibration) encoderReversed = r; }
    public boolean isEncoderReversed() { return encoderReversed; }
    public void setReduction(double r) { if (calibration && r > 0) ticksPerRad = TICKS_PER_MOTOR_REV * r / (2 * Math.PI); }
    public double getReduction() { return ticksPerRad * 2 * Math.PI / TICKS_PER_MOTOR_REV; }
    /** Turret in the robot axis NOW: encoder zero (calibration only). */
    public void zeroHere()
    {
        if (!calibration) return;
        motor.setPower(0);
        target = Double.NaN;
        manualPower = Double.NaN;
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        zeroed = true;
        log.event("Mech", "Tourelle : zero encodeur (calibration)");
    }
}
