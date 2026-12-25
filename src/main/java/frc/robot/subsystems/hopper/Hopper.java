package frc.robot.subsystems.hopper;

import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import frc.robot.constants.HopperConstants;

import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;

public class Hopper extends SubsystemBase {
  private HopperIO _io;
  private HopperIOInputsAutoLogged _hopperInputs = new HopperIOInputsAutoLogged();

  public Hopper(HopperIO _io) {
    this._io = _io;
  }

  @Override
  public void periodic() {
    _io.updateInputs(_hopperInputs);
    Logger.processInputs("Hopper", _hopperInputs);
  }

  public Command spinFloorRollerCommand(DoubleSupplier rps) {
    return this.runEnd(
        () -> this._io.spinRoller(rps.getAsDouble()),
        _io::stop);
  }

  public Command spinFloorRollerCommand() {
    return spinFloorRollerCommand(HopperConstants.hopperVelocityRPS::get);
  }

  public Command ejectFloorRollerCommand() {
    return this.runEnd(
        () -> this._io.spinRoller(HopperConstants.hopperEjectVelocityRPS.get()),
        _io::stop);
  }

  public Command spinFloorRollerOutCommand() {
    return this.runEnd(() -> this._io.spinRoller(-HopperConstants.hopperVelocityRPS.get()), _io::stop);
  }

  public Command stopRollersCommand() {
    return this.runOnce(_io::stop);
  }

  public void stop() {
    _io.stop();
  }

  public void updateSuperStructureDashboard(String base) {
    //Logger.recordOutput(base + "/Hopper/Connected", _hopperInputs.isRollerConnected);
    Logger.recordOutput(base + "/Hopper/RollerRPM", _hopperInputs.rollerVelocityRPM);
    Logger.recordOutput(base + "/Hopper/RollerCurrent", _hopperInputs.rollerStatorCurrent);
  }
}
