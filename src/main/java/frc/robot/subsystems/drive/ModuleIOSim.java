package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.*;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.UnitConversions;
import frc.robot.constants.DrivetrainConstants;
import frc.robot.util.PhoenixUtil;
import java.util.Arrays;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.motorsims.SimulatedMotorController;

public class ModuleIOSim implements ModuleIO {
  private static final double DRIVE_KS = 0.03;
  private static final double DRIVE_KV_ROT = 0.91035;
  private static final double DRIVE_KV = 1.0 / UnitConversions.rotationsToRadians(DRIVE_KV_ROT);

  private final SwerveModuleSimulation moduleSim;
  private final SimulatedMotorController.GenericMotorController driveMotor;
  private final SimulatedMotorController.GenericMotorController steerMotor;

  private boolean driveClosedLoop = false;
  private boolean steerClosedLoop = false;

  private final PIDController driveController;
  private final PIDController steerController;

  private double driveFFVolts = 0.0;
  private double driveAppliedVolts = 0.0;
  private double steerAppliedVolts = 0.0;

  public ModuleIOSim(SwerveModuleSimulation moduleSim) {
    this.moduleSim = moduleSim;

    this.driveMotor =
        moduleSim
            .useGenericMotorControllerForDrive()
            .withCurrentLimit(Amps.of(DrivetrainConstants.FrontLeft.SlipCurrent));
    this.steerMotor = moduleSim.useGenericControllerForSteer().withCurrentLimit(Amps.of(60));

    this.driveController = new PIDController(0.05, 0, 0);
    this.steerController = new PIDController(8.0, 0, 0);
    steerController.enableContinuousInput(-Math.PI, Math.PI);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    if (driveClosedLoop) {
      driveAppliedVolts =
          driveFFVolts
              + driveController.calculate(moduleSim.getDriveWheelFinalSpeed().in(RadiansPerSecond));
    } else {
      driveController.reset();
    }

    if (steerClosedLoop) {
      steerAppliedVolts =
          steerController.calculate(moduleSim.getSteerAbsoluteFacing().getRadians());
    } else {
      steerController.reset();
    }

    driveMotor.requestVoltage(Volts.of(driveAppliedVolts));
    steerMotor.requestVoltage(Volts.of(steerAppliedVolts));

    inputs.driveConnected = true;

    inputs.drivePositionRad = moduleSim.getDriveWheelFinalPosition().in(Radians);
    inputs.driveVelocityRadPerSec = moduleSim.getDriveWheelFinalSpeed().in(RadiansPerSecond);
    inputs.driveAppliedVolts = steerAppliedVolts;
    inputs.driveSupplyCurrentAmps = Math.abs(moduleSim.getDriveMotorSupplyCurrent().in(Amps));

    inputs.turnConnected = true;
    inputs.turnEncoderConnected = true;
    inputs.turnAbsolutePosition = moduleSim.getSteerAbsoluteFacing();
    inputs.turnPosition = moduleSim.getSteerAbsoluteFacing();
    inputs.turnVelocityRadPerSec = moduleSim.getSteerAbsoluteEncoderSpeed().in(RadiansPerSecond);
    inputs.turnAppliedVolts = steerAppliedVolts;
    inputs.turnSupplyCurrentAmps = Math.abs(moduleSim.getSteerMotorSupplyCurrent().in(Amps));

    inputs.odometryTimestamps = PhoenixUtil.getSimOdometryTimestamps();
    inputs.odometryDrivePositionsRad =
        Arrays.stream(moduleSim.getCachedDriveWheelFinalPositions())
            .mapToDouble(angle -> angle.in(Radians))
            .toArray();
    inputs.odometryTurnPositions = moduleSim.getCachedSteerAbsolutePositions();
  }

  @Override
  public void setDriveOpenLoop(double output) {
    driveClosedLoop = false;
    driveAppliedVolts = output;
  }

  @Override
  public void setTurnOpenLoop(double output) {
    steerClosedLoop = false;
    steerAppliedVolts = output;
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    driveClosedLoop = true;
    driveFFVolts = DRIVE_KS * Math.signum(velocityRadPerSec) + DRIVE_KV * velocityRadPerSec;
    driveController.setSetpoint(velocityRadPerSec);
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    steerClosedLoop = true;
    steerController.setSetpoint(rotation.getRadians());
  }

  @Override
  public void stop() {
    driveMotor.requestVoltage(Volts.of(0));
    steerMotor.requestVoltage(Volts.of(0));
  }
}
