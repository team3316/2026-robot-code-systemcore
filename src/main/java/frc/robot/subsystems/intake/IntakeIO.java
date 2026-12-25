package frc.robot.subsystems.intake;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RotationsPerSecond;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.AngularVelocity;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {

  @AutoLog
  public static class IntakeIOInputs {
    boolean isPivotConnected = false;
    double pivotAppliedVolts = 0;
    double pivotSupplyCurrent = 0;
    double pivotTorqueCurrent = 0;
    AngularVelocity pivotVelocity = RPM.of(0);
    Rotation2d pivotPosition = new Rotation2d(0);
    double pivotTemp = 0;
    double pivotCloseLoopError = 0;
    boolean isPivotMagicMotionPositionTarget = false;

    boolean isRightRollerConnected = false;
    double rightRollerAppliedVolts = 0;
    double rightRollerSupplyCurrent = 0;
    double rightRollerTorqueCurrent = 0;
    double rightRollerDutyCycle = 0;
    AngularVelocity rightRollerVelocity = RPM.of(0);
    Rotation2d rightRollerPosition = new Rotation2d(0);
    double rightRollerTemp = 0;

    boolean isLeftRollerConnected = false;
    double leftRollerAppliedVolts = 0;
    double leftRollerSupplyCurrent = 0;
    double leftRollerTorqueCurrent = 0;
    double leftRollerDutyCycle = 0;
    AngularVelocity leftRollerVelocity = RPM.of(0);
    Rotation2d leftRollerPosition = new Rotation2d(0);
    double leftRollerTemp = 0;

    boolean isIntakeClosed = false;

    
    Rotation2d pivotTargetPosition = new Rotation2d(0);
    AngularVelocity pivotTargetVelocity = RotationsPerSecond.of(0);
  }

  public default void updateInputs(IntakeIOInputs inputs) {};

  /** Runs the intake to the desired position */
  public default void setIntakePosition(Rotation2d position) {};
  
  public default void setPivotVoltage() {};

  public default void runPivotVoltage(double volts) {};

  /** Resets the intake pivot encoder relative to the external absolute encoder */
  public default void resetIntakePivotEncoder() {};

  /** Change the pivot motor gain */
  public default void setPivotMotorGain(double kP, double kI, double kD, double kG, double kS, double kV) {};


  /** Sets the percentage of the pivot motor */
  public default void setPivotPercent(double percent) {};

  /** Sets the percentage of the roller motor */
  public default void setRollerPercent(double percent) {};

  /** Stops the pivot motor */
  public default void stopPivot() {}

  /** Stops the roller motor */
  public default void stopRoller() {}

  /** Holds the pivot motor in place */
  public default void holdPivot() {}

  /** Stops the subsystem */
  public default void stop() {};
}
