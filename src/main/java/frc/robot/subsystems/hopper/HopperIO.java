package frc.robot.subsystems.hopper;

import org.littletonrobotics.junction.AutoLog;

public interface HopperIO {
  @AutoLog
  public static class HopperIOInputs {
    double rollerVelocityRPM = 0;
    double rollerSupplyCurrent = 0;
    double rollerStatorCurrent = 0;
    double rollerVoltage = 0;
  }

  public default void spinRoller(double rpm) {};

  public default void stop() {};

  public default void updateInputs(HopperIOInputs inputs) {};
}
