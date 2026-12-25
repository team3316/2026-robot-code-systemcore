package frc.robot.subsystems.intake;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.trajectory.TrapezoidProfile.Constraints;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.hardware.discrete.DutyCycleEncoder;
import frc.robot.constants.IDConstants;
import frc.robot.constants.IntakeConstants;

import static org.wpilib.units.Units.RotationsPerSecond;
import static frc.robot.constants.IntakeConstants.*;

public class IntakeIOTalon implements IntakeIO {

  private final TalonFX pivotMotor;
  private final TalonFX rightRollerMotor;
  private final TalonFX leftRollerMotor;

  private final TalonFXConfiguration pivotConfig;
  private final TalonFXConfiguration rightRollerConfig;
  private final TalonFXConfiguration leftRollerConfig;

  private final DutyCycleEncoder absEncoder;

  private final ProfiledPIDController controller;
  private final ArmFeedforward feedForward; 

  private boolean movePivot = false;

  private boolean holdPivot = false;

  public IntakeIOTalon() {

    this.pivotMotor = new TalonFX(IDConstants.INTAKE_PIVOT_ID);

    this.pivotConfig = new TalonFXConfiguration();
    pivotConfig.CurrentLimits.SupplyCurrentLimit = INTAKE_PIVOT_MOTOR_SUPPLY_CURRENT_LIMIT;
    pivotConfig.CurrentLimits.StatorCurrentLimit = INTAKE_PIVOT_MOTOR_STATOR_CURRENT_LIMIT;
    pivotConfig.Feedback.SensorToMechanismRatio = 1.0 / INTAKE_PIVOT_MOTOR_CONVERSION_FACTOR;
    pivotConfig.MotorOutput.Inverted = INTAKE_PIVOT_MOTOR_INVERTED ? InvertedValue.Clockwise_Positive
        : InvertedValue.CounterClockwise_Positive;
    pivotMotor.getConfigurator().apply(pivotConfig);

    this.rightRollerMotor = new TalonFX(IDConstants.INTAKE_RIGHT_ROLLER_ID);

    this.rightRollerConfig = new TalonFXConfiguration();
    rightRollerConfig.CurrentLimits.SupplyCurrentLimit = INTAKE_ROLLER_MOTOR_SUPPLY_CURRENT_LIMIT;
    rightRollerConfig.CurrentLimits.StatorCurrentLimit = INTAKE_ROLLER_MOTOR_STATOR_CURRENT_LIMIT;
    rightRollerConfig.Feedback.SensorToMechanismRatio = 1.0 / INTAKE_ROLLER_MOTOR_CONVERSION_FACTOR;
    rightRollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    rightRollerConfig.MotorOutput.Inverted = RIGHT_ROLLER_MOTOR_INVERTED ? InvertedValue.Clockwise_Positive
        : InvertedValue.CounterClockwise_Positive;
    pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    rightRollerMotor.getConfigurator().apply(rightRollerConfig);

    this.leftRollerMotor = new TalonFX(IDConstants.INTAKE_LEFT_ROLLER_ID);

    leftRollerConfig = rightRollerConfig.clone();
    leftRollerConfig.MotorOutput.Inverted = LEFT_ROLLER_MOTOR_INVERTED ? InvertedValue.Clockwise_Positive
        : InvertedValue.CounterClockwise_Positive;
    
    leftRollerMotor.getConfigurator().apply(leftRollerConfig);

    leftRollerMotor.setControl(new Follower(IDConstants.INTAKE_RIGHT_ROLLER_ID, MotorAlignmentValue.Opposed));
    

    this.absEncoder = new DutyCycleEncoder(IDConstants.INTAKE_ABS_ENCODER_ID, 1.0, PIVOT_EXPECTED_ZERO);
    this.absEncoder.setInverted(IS_EXTERNAL_ENCODER_INVERTED);
    controller = new ProfiledPIDController(PIVOT_KP.getAsDouble(), PIVOT_KI.getAsDouble(), PIVOT_KD.getAsDouble(),
        new Constraints(UnitConversions.degreesToRotations(INTAKE_PIVOT_MOTOR_MAX_VELOCITY),
            UnitConversions.degreesToRotations(INTAKE_PIVOT_MOTOR_MAX_ACCELERATION)),
        0.02);
    controller.setTolerance(UnitConversions.degreesToRotations(IntakeConstants.INTAKE_POSITION_TOLERANCE_DEG));
    feedForward = new ArmFeedforward(PIVOT_KS.getAsDouble(), PIVOT_KG.getAsDouble(), PIVOT_KV.getAsDouble());
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.isPivotConnected = pivotMotor.isConnected();
    inputs.pivotAppliedVolts = pivotMotor.getMotorVoltage().getValueAsDouble();
    inputs.pivotSupplyCurrent = pivotMotor.getSupplyCurrent().getValueAsDouble();
    inputs.pivotTorqueCurrent = pivotMotor.getTorqueCurrent().getValueAsDouble();
    inputs.pivotVelocity = pivotMotor.getVelocity().getValue();
    inputs.pivotPosition = new Rotation2d(UnitConversions.rotationsToRadians(absEncoder.get()));
    inputs.pivotTemp = pivotMotor.getDeviceTemp().getValueAsDouble();
    inputs.pivotCloseLoopError = pivotMotor.getClosedLoopError().getValue();
    inputs.isPivotMagicMotionPositionTarget = pivotMotor.getMotionMagicAtTarget().getValue();
    
    inputs.isRightRollerConnected = rightRollerMotor.isConnected();
    inputs.rightRollerAppliedVolts = rightRollerMotor.getMotorVoltage().getValueAsDouble();
    inputs.rightRollerSupplyCurrent = rightRollerMotor.getSupplyCurrent().getValueAsDouble();
    inputs.rightRollerTorqueCurrent = rightRollerMotor.getTorqueCurrent().getValueAsDouble();
    inputs.rightRollerDutyCycle = rightRollerMotor.getDutyCycle().getValueAsDouble();
    inputs.rightRollerVelocity = rightRollerMotor.getVelocity().getValue();
    inputs.rightRollerPosition = Rotation2d.fromRotations(rightRollerMotor.getPosition().getValueAsDouble());
    inputs.rightRollerTemp = rightRollerMotor.getDeviceTemp().getValueAsDouble();
    
    inputs.isLeftRollerConnected = leftRollerMotor.isConnected();
    inputs.leftRollerAppliedVolts = leftRollerMotor.getMotorVoltage().getValueAsDouble();
    inputs.leftRollerSupplyCurrent = leftRollerMotor.getSupplyCurrent().getValueAsDouble();
    inputs.leftRollerTorqueCurrent = leftRollerMotor.getTorqueCurrent().getValueAsDouble();
    inputs.leftRollerDutyCycle = leftRollerMotor.getDutyCycle().getValueAsDouble();
    inputs.leftRollerVelocity = rightRollerMotor.getVelocity().getValue();
    inputs.leftRollerPosition = Rotation2d.fromRotations(leftRollerMotor.getPosition().getValueAsDouble());
    inputs.leftRollerTemp = rightRollerMotor.getDeviceTemp().getValueAsDouble();
    
    inputs.pivotTargetPosition = Rotation2d.fromRotations(controller.getSetpoint().position);
    inputs.pivotTargetVelocity = RotationsPerSecond.of(controller.getSetpoint().velocity);
    }

  @Override
  public void setIntakePosition(Rotation2d position) {
    movePivot = true;
    holdPivot = false;
    controller.setGoal(position.getRotations());
    controller.reset(absEncoder.get());
  }
  
  @Override
  public void setPivotVoltage() {
    if (movePivot) {
      if (!holdPivot) {
        pivotMotor.setControl(new VoltageOut(
            controller.calculate(absEncoder.get()) + feedForward.calculate(
                UnitConversions.rotationsToRadians(controller.getSetpoint().position),
                UnitConversions.rotationsToRadians(controller.getSetpoint().velocity))));
      } else {
        pivotMotor.setControl(new VoltageOut(
            -2 + feedForward.calculate(
                UnitConversions.rotationsToRadians(controller.getGoal().position), 0)));
      }
    }
  }

  @Override
  public void runPivotVoltage(double volts) {
    movePivot = false;
    pivotMotor.setControl(new VoltageOut(volts));
  }
 


  @Override
  public void setPivotPercent(double percent) {
    movePivot = false;
    pivotMotor.setControl(new DutyCycleOut(percent));
  }

  @Override
  public void setRollerPercent(double percent) {
    rightRollerMotor.setControl(new DutyCycleOut(percent));
  }

  @Override
  public void resetIntakePivotEncoder() {
    pivotMotor.setPosition(absEncoder.get()); // Reset position to zero rotations
    controller.reset(absEncoder.get(), pivotMotor.getVelocity().getValue().in(RotationsPerSecond));
  }

  @Override
  public void setPivotMotorGain(double kP, double kI, double kD, double kG, double kS, double kV) {
      controller.setPID(kP, kI, kD);
      feedForward.setKg(kG);
      feedForward.setKs(kS);
      feedForward.setKv(kV);
    }

  @Override
  public void stopPivot() {
    pivotMotor.stopMotor();
    movePivot = false;
  }

  @Override
  public void stopRoller() {
      rightRollerMotor.stopMotor();
  }

  @Override
  public void holdPivot() {
    holdPivot = true;
  }

  @Override
  public void stop() {
    stopPivot();
    stopRoller();
  }
}
