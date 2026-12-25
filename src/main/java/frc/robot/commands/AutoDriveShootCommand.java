package frc.robot.commands;

import java.util.Set;
import java.util.function.Supplier;

import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.command2.Subsystem;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.shooter.ShotCalculator.ShotParameters;

public class AutoDriveShootCommand extends DriveShootCommand {
  private double requestedOmega = 0;

  public AutoDriveShootCommand(Drive drive, Supplier<ShotParameters> paramsSupplier) {
    super(drive, () -> 0, () -> 0, paramsSupplier);
  }

  @Override
  public boolean atSetpoint() {
    return true;
  }

  @Override
  public void initialize() {
    super.initialize();
    super.thetaController.setConstraints(new TrapezoidProfile.Constraints(9999, 9999));

    PPHolonomicDriveController.overrideRotationFeedback(() -> requestedOmega);
  }

  @Override
  public void end(boolean interrupted) {
    PPHolonomicDriveController.clearRotationFeedbackOverride();

    super.end(interrupted);
  }

  @Override
  protected void lockDrive() {}

  @Override
  protected void runDrive(ChassisVelocities robotRelativeSpeeds) {
    requestedOmega = robotRelativeSpeeds.omega;
  }

  @Override
  public Set<Subsystem> getRequirements() {
    return Set.of();
  }
}
