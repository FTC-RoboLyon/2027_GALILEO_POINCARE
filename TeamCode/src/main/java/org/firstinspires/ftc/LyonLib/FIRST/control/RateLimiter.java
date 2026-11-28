/*******************************************************************************
 *
 * File        : RateLimiter.java (v3.1)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Rate Limiter class for controlling the rate of change of a value.
 *               Appropriate for applications where smooth transitions are required,
 *               such as voltage or velocity control.
 *
 * Authors     : Gaspard (2023), last update by AKA (09/2026)
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.control;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.DebugUtils;
 
import org.firstinspires.ftc.LyonLib.FIRST.utils.UtilsRBL;
 
public class RateLimiter
{
 
  private double dt = 0.02; // Default to 20ms in FRC, can be set by setDeltaTime
  private double increasingRateLimit; // Rate limit for increasing speed (per cycle)
  private double brakingRateLimit; // Rate limit for deceleration when braking (per cycle)
  private double currentSpeed; // Current speed of the rate limiter
  private double targetSpeed; // Target speed to reach
 
  public RateLimiter()
  {
    this.increasingRateLimit = 0.0;
    this.brakingRateLimit = 0.0;
    this.currentSpeed = 0.0;
    this.targetSpeed = 0.0;
  }
 
  public RateLimiter(double timeToReachMax)
  {
    this.currentSpeed = 0.0;
    this.targetSpeed = 0.0;
    setRateLimit(timeToReachMax);
  }
 
  public RateLimiter(double timeToReachMaxUp, double timeToReachMaxDown)
  {
    this.currentSpeed = 0.0;
    this.targetSpeed = 0.0;
    setRateLimit(timeToReachMaxUp, timeToReachMaxDown);
  }
 
  /**
   * @brief Sets the delta time for the RateLimiter and rescales the rate limits
   *        so that the physical ramp duration (timeToReachMax) is preserved.
   *
   * @param deltaTime The new delta time value in seconds. Must be greater than 0.0.
   */
  public void setDeltaTime(double deltaTime)
  {
    if (!DebugUtils.assertion(deltaTime > 0.0, "RateLimiter: Delta time must be positive"))
      return; // Invalid dt: keep the previous configuration untouched.
 
    double scale = deltaTime / dt;
    increasingRateLimit *= scale;
    brakingRateLimit *= scale;
    dt = deltaTime;
  }
 
  /**
   * @brief Sets the rate limit for the RateLimiter based on the time required to reach the maximum value.
   *
   * @param timeToReachMax The time (in seconds) required to reach the maximum value.
   *                       Must be greater than 0.0.
   *
   * @warning If timeToReachMax is less than or equal to zero, rate limiting is disabled
   *          (the limiter passes the target straight through), and an error is logged.
   */
  public void setRateLimit(double timeToReachMax)
  {
    if (DebugUtils.assertion(timeToReachMax > 0.0, "RateLimiter: Time to reach max must be positive"))
    {
      increasingRateLimit = this.dt / timeToReachMax;
      brakingRateLimit = increasingRateLimit;
    }
    else
    {
      DebugUtils.errorLog("RateLimiter: invalid timeToReachMax <= 0. Rate limiting disabled (pass-through).");
      increasingRateLimit = 0.0;
      brakingRateLimit = 0.0;
    }
  }
 
  /**
   * @brief Sets the rate limits for the RateLimiter (asymmetric up/down).
   *
   * @param timeToReachMaxUp   Time (s) to reach max when increasing. Must be > 0.0.
   * @param timeToReachMaxDown Time (s) to reach max when braking. Must be > 0.0.
   *
   * @note If either parameter is <= 0.0, rate limiting is disabled (pass-through)
   *       and an error is logged.
   */
  public void setRateLimit(double timeToReachMaxUp, double timeToReachMaxDown)
  {
    if (DebugUtils.assertion(timeToReachMaxUp > 0.0 && timeToReachMaxDown > 0.0,
        "RateLimiter: Time to reach max must be positive"))
    {
      increasingRateLimit = dt / timeToReachMaxUp;
      brakingRateLimit = dt / timeToReachMaxDown;
    }
    else
    {
      DebugUtils.errorLog("RateLimiter: invalid timeToReachMax <= 0. Rate limiting disabled (pass-through).");
      increasingRateLimit = 0.0;
      brakingRateLimit = 0.0;
    }
  }
 
  /** Sets the target speed value for the rate limiter. Rejects NaN/Infinity. */
  public void setTarget(double target)
  {
    if (DebugUtils.assertion(!Double.isNaN(target) && !Double.isInfinite(target),
        "RateLimiter: target must be a finite number"))
      this.targetSpeed = target;
  }
 
  /** Sets the current speed value for the rate limiter. Rejects NaN/Infinity. */
  public void setCurrent(double current)
  {
    if (DebugUtils.assertion(!Double.isNaN(current) && !Double.isInfinite(current),
        "RateLimiter: current must be a finite number"))
      this.currentSpeed = current;
  }
 
  public double getCurrentSpeed()
  {
    return this.currentSpeed;
  }
 
  public double getTargetSpeed()
  {
    return this.targetSpeed;
  }
 
  public double getRateLimitUp()
  {
    return increasingRateLimit;
  }
 
  public double getRateLimitDown()
  {
    return brakingRateLimit;
  }
 
  public double getDeltaTime()
  {
    return dt;
  }
 
  public String getState()
  {
    StringBuilder state = new StringBuilder("RateLimiter State: \n");
 
    state.append("Current Speed: ").append(currentSpeed).append("\n");
    state.append("Target Speed: ").append(targetSpeed).append("\n");
    state.append("Rate Limit Up: ").append(increasingRateLimit).append("\n");
    state.append("Rate Limit Down: ").append(brakingRateLimit).append("\n");
    state.append("Delta Time: ").append(dt).append("\n");
    return state.toString();
  }
 
  @Override
  public String toString()
  {
    return getState();
  }
 
  /**
   * Updates the current speed towards the target speed, applying rate limits
   * for acceleration and deceleration.
   *
   * <p>Regime selection:
   * <ul>
   *   <li>Moving away from zero (step has the same sign as the current speed,
   *       or starting from rest) → accelerating → uses the increasing limit.</li>
   *   <li>Moving toward zero (step has the opposite sign to the current speed)
   *       → braking → uses the braking limit, and never crosses zero in a single
   *       step. The opposite-direction acceleration starts on the next cycle.</li>
   * </ul>
   *
   * @return The updated current speed after applying rate limits.
   */
  public double update()
  {
    double delta = targetSpeed - currentSpeed;
 
    if (delta == 0.0)
      return currentSpeed;
 
    boolean accelerating =
        (currentSpeed == 0.0) || (Math.signum(delta) == Math.signum(currentSpeed));
 
    double limit = accelerating ? increasingRateLimit : brakingRateLimit;
 
    if (limit <= 0.0)
    {
      currentSpeed = targetSpeed;
      return currentSpeed;
    }
 
    double step = UtilsRBL.clamp(-limit, delta, limit);
    double next = currentSpeed + step;
 
    if (!accelerating && next != 0.0 && (Math.signum(next) != Math.signum(currentSpeed)))
      next = 0.0;
 
    currentSpeed = next;
    return currentSpeed;
  }
 
  public double update(double target)
  {
    targetSpeed = target;
    return update();
  }
 
  public void reset()
  {
    currentSpeed = 0.0;
    targetSpeed = 0.0;
  }
 
  public void reset(double current, double target)
  {
    targetSpeed = target;
    currentSpeed = current;
  }
}