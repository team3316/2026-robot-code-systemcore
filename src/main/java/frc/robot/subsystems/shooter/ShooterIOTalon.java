package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.*;
import static frc.robot.constants.ShooterConstants.*;

import com.ctre.phoenix6.StatusSignalCollection;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SlotConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

public class ShooterIOTalon implements ShooterIO {
  protected final TalonFX leaderTopRightMotor, followerOpposedTopLeftMotor, followerAlignedBottomRightMotor, followerOpposedBottomLeftMotor; // 4 motors for the drum, 2 on each side in a mirrored configuration
  protected final TalonFX leaderRightTopWheelMotor, followerLeftTopWheelMotor;

  protected final TalonFX feederMotor, feederFollowerMotor;

  public ShooterIOTalon() {
    leaderTopRightMotor = new TalonFX(DRUM_TOP_RIGHT_LEADER_ID);
    followerOpposedTopLeftMotor = new TalonFX(DRUM_TOP_LEFT_FOLLOWER_ID);
    followerAlignedBottomRightMotor = new TalonFX(DRUM_BOTTOM_RIGHT_FOLLOWER_ALIGNED_ID);
    followerOpposedBottomLeftMotor = new TalonFX(DRUM_BOTTOM_LEFT_FOLLOWER_OPPOSED_ID);
    leaderRightTopWheelMotor = new TalonFX(TOP_WHEEL_RIGHT_LEADER_MOTOR_ID);
    followerLeftTopWheelMotor = new TalonFX(TOP_WHEEL_LEFT_FOLLOWER_MOTOR_ID);
    feederMotor = new TalonFX(FEEDER_MOTOR_ID);
    feederFollowerMotor = new TalonFX(FEEDER_FOLLOWER_ID);

    var drumLeaderConfig = new TalonFXConfiguration();
    drumLeaderConfig.CurrentLimits.SupplyCurrentLimit = 50;
    drumLeaderConfig.CurrentLimits.SupplyCurrentLowerTime = 0;
    drumLeaderConfig.CurrentLimits.StatorCurrentLimit = 160;
    drumLeaderConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    drumLeaderConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

    leaderTopRightMotor.getConfigurator().apply(drumLeaderConfig);

    followerOpposedTopLeftMotor.getConfigurator().apply(drumLeaderConfig);
    followerOpposedTopLeftMotor.setControl(new Follower(DRUM_TOP_RIGHT_LEADER_ID, MotorAlignmentValue.Opposed));

    followerAlignedBottomRightMotor.getConfigurator().apply(drumLeaderConfig);
    followerAlignedBottomRightMotor.setControl(new Follower(DRUM_TOP_RIGHT_LEADER_ID, MotorAlignmentValue.Aligned));

    followerOpposedBottomLeftMotor.getConfigurator().apply(drumLeaderConfig);
    followerOpposedBottomLeftMotor.setControl(new Follower(DRUM_TOP_RIGHT_LEADER_ID, MotorAlignmentValue.Opposed));

    var topWheelConfig = drumLeaderConfig.clone();
    topWheelConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

    leaderRightTopWheelMotor.getConfigurator().apply(topWheelConfig);

    followerLeftTopWheelMotor.getConfigurator().apply(topWheelConfig);
    followerLeftTopWheelMotor.setControl(new Follower(TOP_WHEEL_RIGHT_LEADER_MOTOR_ID, MotorAlignmentValue.Opposed));

    var feederConfig = topWheelConfig.clone();
    feederConfig.CurrentLimits.SupplyCurrentLimit = 60;

    feederMotor.getConfigurator().apply(feederConfig);

    feederFollowerMotor.getConfigurator().apply(feederConfig);
    feederFollowerMotor.setControl(new Follower(FEEDER_MOTOR_ID, MotorAlignmentValue.Opposed));


    setSignalFrequencies(leaderTopRightMotor);
    setSignalFrequencies(followerOpposedTopLeftMotor);
    setSignalFrequencies(followerAlignedBottomRightMotor);
    setSignalFrequencies(followerOpposedBottomLeftMotor);
    setSignalFrequencies(leaderRightTopWheelMotor);
    setSignalFrequencies(followerLeftTopWheelMotor);
    setSignalFrequencies(feederMotor);
    setSignalFrequencies(feederFollowerMotor);
  }

  private static void setSignalFrequencies(TalonFX motor) {
    StatusSignalCollection signals50hz = new StatusSignalCollection();
    
    signals50hz.addSignals(
      motor.getSupplyCurrent(),
      motor.getVelocity(),
      motor.getPosition(),
      motor.getClosedLoopSlot()
    );

    signals50hz.setUpdateFrequencyForAll(Hertz.of(50));

    StatusSignalCollection signals100hz = new StatusSignalCollection();

    signals100hz.addSignals(
      motor.getDutyCycle(),
      motor.getTorqueCurrent(),
      motor.getMotorVoltage()
    );

    signals100hz.setUpdateFrequencyForAll(Hertz.of(100));

    motor.getDeviceTemp().setUpdateFrequency(Hertz.of(10));

    motor.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
      getMotorData(leaderTopRightMotor, inputs.leaderTopRightData);
      getMotorData(followerOpposedTopLeftMotor, inputs.followerOpposedTopLeftData);
      getMotorData(followerAlignedBottomRightMotor, inputs.followerAlignedBottomRightData);
      getMotorData(followerOpposedBottomLeftMotor, inputs.followerOpposedBottomLeftData);
      getMotorData(leaderRightTopWheelMotor, inputs.leaderRightTopWheelData);
      getMotorData(followerLeftTopWheelMotor, inputs.followerLeftTopWheelData);
      getMotorData(feederMotor, inputs.feederData);
      getMotorData(feederFollowerMotor, inputs.feederFollowerData);
  }

  @Override
  public void setFlywheelOpenLoop(double amps) {
    leaderTopRightMotor.setControl(new TorqueCurrentFOC(amps));
  }

  @Override
  public void setFlywheelVelocity(double rps, int slot) {
    leaderTopRightMotor.setControl(new VelocityTorqueCurrentFOC(rps).withSlot(slot));
  }

  @Override
  public void setTopWheelVelocity(double rps, int slot) {
    leaderRightTopWheelMotor.setControl(new VelocityTorqueCurrentFOC(rps).withSlot(slot));
  }

  @Override
  public void setFlywheelGains(int slot, double kP, double kD, double kV, double kS) {
    SlotConfigs cfg = new SlotConfigs();
    cfg.SlotNumber = slot;
    leaderTopRightMotor.getConfigurator().apply(cfg.withKP(kP).withKS(kS).withKV(kV).withKD(kD));
  }

  @Override
  public void setTopWheelGains(double kP, double kD, double kV, double kS) {
    Slot0Configs cfg = new Slot0Configs()
      .withKP(kP)
      .withKD(kD)
      .withKV(kV)
      .withKS(kS);
    leaderRightTopWheelMotor.getConfigurator().apply(cfg);
  }

  @Override
  public void setFeederGains(double kP, double kD, double kV, double kS) {
    Slot0Configs cfg = new Slot0Configs()
      .withKP(kP)
      .withKV(kV)
      .withKS(kS)
      .withKD(kD);
    feederMotor.getConfigurator().apply(cfg);
  }

  @Override
  public void setFeederVelocity(double rps) {
    feederMotor.setControl(new VelocityTorqueCurrentFOC(rps));
  }

  @Override
  public void stop() {
    leaderTopRightMotor.stopMotor();
    leaderRightTopWheelMotor.stopMotor();
    feederMotor.stopMotor();
  }

  private static void getMotorData(TalonFX motor, MotorData data) {
      data.isConnected = motor.isConnected();
      data.appliedVolts = motor.getMotorVoltage().getValueAsDouble();
      data.torqueCurrent = motor.getTorqueCurrent().getValueAsDouble();
      data.supplyCurrent = motor.getSupplyCurrent().getValueAsDouble();
      data.velocityRotationsPerSecond = motor.getVelocity().getValue().in(RotationsPerSecond);
      data.positionRot = motor.getPosition().getValue().in(Rotations);
      data.activeSlot = motor.getClosedLoopSlot().getValue().intValue();
      data.motorTempCelsius = motor.getDeviceTemp().getValue().in(Celsius);
  }
}
