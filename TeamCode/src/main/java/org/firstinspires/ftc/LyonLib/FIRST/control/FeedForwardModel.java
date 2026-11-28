/*******************************************************************************
 *
 * File        : FeedForwardModel.java (v2.1)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Implements a Feedforward control model used to compute the
 *               voltage required to achieve a desired motion of a mechanism.
 *               V = kS * sign(v) + kV * v + kA * a + kG(position)
 *
 * Authors     : AKA (2026), last update by AKA (09/2026)
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
 
package org.firstinspires.ftc.LyonLib.FIRST.control;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.DebugUtils;
 
import java.util.function.DoubleUnaryOperator;

import org.firstinspires.ftc.LyonLib.FIRST.utils.UtilsRBL;
 
public class FeedForwardModel
{
 
  private double kS; // static friction gain (V)
  private double kV; // velocity gain (V per velocity unit)
  private double kA; // acceleration gain (V per acceleration unit)
 
  /** Gravity compensation function */
  private DoubleUnaryOperator kG;
 
  private double outputMin = -1.0;
  private double outputMax = 1.0;
 
  private double output = 0.0;
 
  public FeedForwardModel()
  {
    setGains(0.0, 0.0, 0.0, position -> 0.0);
  }
 
  public FeedForwardModel(double kS, double kV, double kA)
  {
    setGains(kS, kV, kA, position -> 0.0);
  }
 
  public FeedForwardModel(double kS, double kV, double kA, DoubleUnaryOperator kG)
  {
    setGains(kS, kV, kA, kG);
  }
 
  /** Sets kS, kV, kA and the gravity compensation function. */
  public void setGains(double kS, double kV, double kA, DoubleUnaryOperator kG)
  {
    this.kS = kS;
    this.kV = kV;
    this.kA = kA;
    this.kG = (kG != null) ? kG : (p -> 0.0);
  }
 
  /**
   * Sets kS, kV, kA only. The gravity compensation function is left
   * untouched (use the 4-argument overload to change it).
   */
  public void setGains(double kS, double kV, double kA)
  {
    this.kS = kS;
    this.kV = kV;
    this.kA = kA;
  }
 
  /**
   * Sets the output limits for the Feedforward controller.
   *
   * @param min minimum output value
   * @param max maximum output value
   */
  public void setOutputLimits(double min, double max)
  {
    if (!DebugUtils.assertion(min < max, "FeedForwardModel: Output minimum must be < output maximum."))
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
 
  public double getKS()
  {
    return kS;
  }
 
  public double getKV()
  {
    return kV;
  }
 
  public double getKA()
  {
    return kA;
  }
 
  public double getKG(double position)
  {
    return kG.applyAsDouble(position);
  }
 
  public String getState()
  {
    StringBuilder state = new StringBuilder("FeedForwardModel State:\n");
 
    state.append("KS: ").append(kS).append("\n");
    state.append("KV: ").append(kV).append("\n");
    state.append("KA: ").append(kA).append("\n");
    state.append("KG(0.0): ").append(kG.applyAsDouble(0.0)).append("\n");
    state.append("Output: ").append(output).append("\n");
    state.append("Output Min: ").append(outputMin).append("\n");
    state.append("Output Max: ").append(outputMax).append("\n");
 
    return state.toString();
  }
 
  @Override
  public String toString()
  {
    return getState();
  }
 
  /**
   * Calculates the Feedforward output.
   *
   * @param position desired mechanism position
   * @param velocity desired velocity
   * @param acceleration desired acceleration
   * @return feedforward output in output units (duty cycle if output limits are not set)
   */
  public double calculate(double position, double velocity, double acceleration)
  {
    output =
        kS * Math.signum(velocity)
            + kV * velocity
            + kA * acceleration
            + kG.applyAsDouble(position);
 
    return UtilsRBL.clamp(outputMin, output, outputMax);
  }
 
  public double calculate(double velocity, double acceleration)
  {
    return calculate(0.0, velocity, acceleration);
  }
 
  public double calculate(double velocity)
  {
    return calculate(0.0, velocity, 0.0);
  }
 
  /** Clears the cached last output (gains and limits are untouched). */
  public void reset()
  {
    output = 0.0;
  }
}