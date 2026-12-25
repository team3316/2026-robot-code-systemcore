package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
  @AutoLog
  public static class ShooterIOInputs {
    MotorDataAutoLogged leaderTopRightData;
    MotorDataAutoLogged followerOpposedTopLeftData;
    MotorDataAutoLogged followerAlignedBottomRightData;
    MotorDataAutoLogged followerOpposedBottomLeftData;
    MotorDataAutoLogged leaderRightTopWheelData;
    MotorDataAutoLogged followerLeftTopWheelData;
    MotorDataAutoLogged feederData;
    MotorDataAutoLogged feederFollowerData;

    public ShooterIOInputs() {
      leaderTopRightData = new MotorDataAutoLogged();
      followerOpposedTopLeftData = new MotorDataAutoLogged();
      followerAlignedBottomRightData = new MotorDataAutoLogged();
      followerOpposedBottomLeftData = new MotorDataAutoLogged();
      leaderRightTopWheelData = new MotorDataAutoLogged();
      followerLeftTopWheelData = new MotorDataAutoLogged();
      feederData = new MotorDataAutoLogged();
      feederFollowerData = new MotorDataAutoLogged();
    }
  }

  @AutoLog
  public static class MotorData {
      public boolean isConnected;
      public double appliedVolts;
      public double torqueCurrent;
      public double supplyCurrent;
      public double velocityRotationsPerSecond;
      public double positionRot;
      public int activeSlot;
      public double motorTempCelsius;

      public MotorData() {
        isConnected = false;
        appliedVolts = 0;
        torqueCurrent = 0;
        supplyCurrent = 0;
        velocityRotationsPerSecond = 0;
        positionRot = 0;
        activeSlot = 0;
        motorTempCelsius = 0;
      }
  }

  public default void updateInputs(ShooterIOInputs inputs) {}

  /** Runs the flywheel with the specified torque current */
  public default void setFlywheelOpenLoop(double amps) {}

  /** Runs the flywheel at the specified velocity setpoint */
  public default void setFlywheelVelocity(double rps, int slot) {}

  /** Runs the flywheel at the specified velocity setpoint */
  public default void setFlywheelVelocity(double rps) {
    setFlywheelVelocity(rps, 0);
  }

  public default void setFeederVelocity(double rps) {}

  /** Runs the flywheel with the specified torque current */
  public default void setTopWheelOpenLoop(double amps) {}

  /** Runs the top wheel at the specified velocity setpoint */
  public default void setTopWheelVelocity(double rps, int slot) {}

  /** Runs the top wheel at the specified velocity setpoint */
  public default void setTopWheelVelocity(double rps) {
    setTopWheelVelocity(rps, 0);
  }

  /** Sets the kP and kS of the flywheel motors */
  public default void setFlywheelGains(int slot, double kP, double kD, double kV, double kS) {}

  /** Sets kP, kD, kV and kS for the top wheel motor */
  public default void setTopWheelGains(double kP, double kD, double kV, double kS) {}

  public default void setFeederGains(double kP, double kD, double kV, double kS) {}

  /** Stops all shooter motors */
  public default void stop() {}
}
