

package frc.robot.util;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Timer;

/**
 * A class that limits the rate of change of an input value. Useful for implementing voltage,
 * setpoint, and/or output ramps. A slew-rate limit is most appropriate when the quantity being
 * controlled is a velocity or a voltage; when controlling a position, consider using a {@link
 * org.wpilib.math.trajectory.TrapezoidProfile} instead.
 */
public class TranslationSlewRateLimiter {
  private final double m_positiveRateLimit;
  private final double m_negativeRateLimit;
  private Translation2d m_prevVal;
  private double m_prevTime;


  /**
   * Creates a new SlewRateLimiter with the given positive and negative rate limits and initial
   * value.
   *
   * @param positiveRateLimit The rate-of-change limit in the positive direction, in units per
   *     second. This is expected to be positive.
   * @param negativeRateLimit The rate-of-change limit in the negative direction, in units per
   *     second. This is expected to be negative.
   * @param initialValue The initial value of the input.
   */
  public TranslationSlewRateLimiter(double positiveRateLimit, double negativeRateLimit, Translation2d initialValue) {
    m_positiveRateLimit = positiveRateLimit;
    m_negativeRateLimit = negativeRateLimit;
    m_prevVal = initialValue;
    m_prevTime = Timer.getTimestamp();
  }

  /**
   * Creates a new SlewRateLimiter with the given positive rate limit and negative rate limit of
   * -rateLimit.
   *
   * @param rateLimit The rate-of-change limit, in units per second.
   */
  public TranslationSlewRateLimiter(double rateLimit) {
    this(rateLimit, -rateLimit, Translation2d.kZero);
  }

  /**
   * Filters the input to limit its slew rate.
   *
   * @param input The input value whose slew rate is to be limited.
   * @return The filtered value, which will not change faster than the slew rate.
   */
  public Translation2d calculate(Translation2d input) {
    double currentTime = Timer.getTimestamp();
    double elapsedTime = currentTime - m_prevTime;
    
    Translation2d delta = input.minus(m_prevVal);
    
    // Avoid call to `.getAngle()` with small values
    if (delta.getNorm() > 0.001) {
      delta = new Translation2d(Math.clamp(
          delta.getNorm(),
          m_negativeRateLimit * elapsedTime,
          m_positiveRateLimit * elapsedTime),
          delta.getAngle());
    }
    
    m_prevTime = currentTime;
    m_prevVal = m_prevVal.plus(delta);
    return m_prevVal;
  }

  /**
   * Returns the value last calculated by the SlewRateLimiter.
   *
   * @return The last value.
   */
  public Translation2d lastValue() {
    return m_prevVal;
  }

  /**
   * Resets the slew rate limiter to the specified value; ignores the rate limit when doing so.
   *
   * @param value The value to reset to.
   */
  public void reset(Translation2d value) {
    m_prevVal = value;
    m_prevTime = Timer.getTimestamp();
  }
}

