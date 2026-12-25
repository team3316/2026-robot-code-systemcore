package frc.robot.commands;

import static org.wpilib.units.Units.MetersPerSecond;

import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.command2.Command;
import frc.robot.constants.DrivetrainConstants;
import frc.robot.subsystems.drive.Drive;

public class DriveSnappedCommand extends Command {
    private final Drive drive;
    private final DoubleSupplier xSupplier, ySupplier;

    private final ProfiledPIDController angleController;

    private double snappedAngle;
    private double axisX, axisY;

    /**
     * Drives the robot with heading snapped to the nearest 90 degrees.
     *
     * <p>
     * While active:
     * <ul>
     * <li>The heading is locked to the nearest cardinal direction (0°, 90°, 180°,
     * 270°) using a
     * ProfiledPIDController — the same gains as all other angle-hold commands.
     * <li>Joystick translation is projected onto the snapped heading's
     * forward/backward axis only.
     * Lateral (perpendicular) input is discarded, so the robot can only drive
     * straight along
     * the aligned axis.
     * </ul>
     *
     * @param drive     The drive subsystem to control
     * @param xSupplier Field-relative X speed as a fraction of max speed (before
     *                  projection)
     * @param ySupplier Field-relative Y speed as a fraction of max speed (before
     *                  projection)
     */
    public DriveSnappedCommand(
        Drive drive, DoubleSupplier xSupplier, DoubleSupplier ySupplier) {
        angleController = new ProfiledPIDController(
                DriveCommands.ANGLE_KP.getAsDouble(),
                0.0,
                DriveCommands.ANGLE_KD.getAsDouble(),
                new TrapezoidProfile.Constraints(DriveCommands.ANGLE_MAX_VELOCITY,
                        DriveCommands.ANGLE_MAX_ACCELERATION));
        angleController.enableContinuousInput(-Math.PI, Math.PI);
        this.drive = drive;
        this.xSupplier = xSupplier;
        this.ySupplier = ySupplier;
    }

    @Override
    public void initialize() {
        double currentAngle = drive.getRotation().getRadians();
        snappedAngle = Math.round(currentAngle / (Math.PI / 2.0)) * (Math.PI / 2.0);
        Logger.recordOutput("DriveSnapped/snappedAngleDeg", Math.toDegrees(snappedAngle));

        // Build the forward-axis unit vector from the snapped heading
        axisX = Math.cos(snappedAngle);
        axisY = Math.sin(snappedAngle);

        angleController.reset(drive.getRotation().getRadians());
    }

    @Override
    public void execute() {
        double currentAngle = drive.getRotation().getRadians();

        double omega = angleController.calculate(currentAngle, snappedAngle);

        // Project the joystick vector onto the forward axis
        double rawX = xSupplier.getAsDouble();
        double rawY = ySupplier.getAsDouble();
        double projection = rawX * axisX + rawY * axisY; // dot product

        double maxLinearVel = DrivetrainConstants.MAX_LINEAR_VELOCITY.in(MetersPerSecond);
        double vx = projection * axisX * maxLinearVel;
        double vy = projection * axisY * maxLinearVel;

        // Flip for red alliance (field origin is always blue)
        if (Drive.isRedAlliance()) {
            vx *= -1;
            vy *= -1;
        }

        Logger.recordOutput("DriveSnapped/headingErrorDeg",
                Math.toDegrees(UnitConversions.radiansToDegrees(angleController.getPositionError())));
        Logger.recordOutput("DriveSnapped/projection", projection);
        Logger.recordOutput("DriveSnapped/omega", omega);

        drive.runVelocity(
                ChassisVelocities.fromFieldRelativeSpeeds(
                        new ChassisVelocities(vx, vy, omega), drive.getRotation()));
    }
}