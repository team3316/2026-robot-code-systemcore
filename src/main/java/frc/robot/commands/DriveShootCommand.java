package frc.robot.commands;

import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.shooter.ShotCalculator.ShotParameters;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TranslationSlewRateLimiter;

public class DriveShootCommand extends Command {
    protected static final LoggedTunableNumber SOTM_MAX_ACCEL = new LoggedTunableNumber("Drive/SOTM Max Acceleration", 1.5);
    protected static final LoggedTunableNumber SOTM_MAX_VELOCITY = new LoggedTunableNumber("Drive/SOTM Max Velocity", 2);
    protected static final LoggedTunableNumber SETPOINT_DEBOUNCE = new LoggedTunableNumber("Drive/SOTM Static Debounce", 0.04);
    protected static final LoggedTunableNumber ANGLE_FF_SCALAR = new LoggedTunableNumber("Drive/Angle FF Scalar", 0);

    protected final Drive drive;
    protected final Supplier<ShotParameters> paramsSupplier;
    protected DoubleSupplier xSupplier, ySupplier;

    protected TranslationSlewRateLimiter accelerationLimiter;
    protected ProfiledPIDController thetaController;
    protected Timer timer;
    private Rotation2d lastAngleTarget = null;

    private boolean wasNear = false;
    private boolean isStatic;

    public DriveShootCommand(Drive drive, DoubleSupplier xSupplier, DoubleSupplier ySupplier, Supplier<ShotParameters> paramsSupplier) {
        this.drive = drive;
        this.paramsSupplier = paramsSupplier;
        this.xSupplier = xSupplier;
        this.ySupplier = ySupplier;
    }

    public boolean atSetpoint() {
        return thetaController != null && thetaController.atGoal();
    }
    
    @Override
    public void initialize() {
        accelerationLimiter = new TranslationSlewRateLimiter(SOTM_MAX_ACCEL.get());
        thetaController = new ProfiledPIDController(DriveCommands.ANGLE_KP.get(), DriveCommands.ANGLE_KI.get(), DriveCommands.ANGLE_KD.get(),
            new TrapezoidProfile.Constraints(DriveCommands.ANGLE_MAX_VELOCITY, 9999));
        thetaController.enableContinuousInput(-Math.PI, Math.PI);
        thetaController.setTolerance(UnitConversions.degreesToRadians(3), 999); // Disable velocity tolerance

        timer = new Timer();

        // Seed limiter with current speeds
        ChassisVelocities speeds = drive.getChassisVelocities();
        accelerationLimiter.reset(Translation2d.kZero);

        // Seed angle controller with current state
        thetaController.reset(new TrapezoidProfile.State(drive.getRotation().getRadians(), speeds.omega));
    }

    protected void runDrive(ChassisVelocities robotRelativeSpeeds) {
        drive.runVelocity(robotRelativeSpeeds);
    }

    protected void lockDrive() {
        drive.stopWithX();
    }

    @Override
    public void execute() {
        ShotParameters params = paramsSupplier.get();

        double ffVelocityRadPerSec = lastAngleTarget == null
            ? 0
            : Rotation2d.fromRadians(params.driveAngleRads()).minus(lastAngleTarget).getRadians() / 0.02;

        Logger.recordOutput("DriveShootCommand/ffVelocityRadPerSec", ffVelocityRadPerSec);

        lastAngleTarget = Rotation2d.fromRadians(params.driveAngleRads());

        Rotation2d rot = drive.getRotation();

        var targetState = new TrapezoidProfile.State(params.driveAngleRads(), ffVelocityRadPerSec);

        // Calculate angular speed
        double omega = thetaController.calculate(rot.getRadians(), targetState)
            + ffVelocityRadPerSec * ANGLE_FF_SCALAR.get();

        Logger.recordOutput("DriveShootCommand/thetaController/error", thetaController.getPositionError());
        Logger.recordOutput("DriveShootCommand/thetaController/target", targetState);
        Logger.recordOutput("DriveShootCommand/thetaController/setpoint", thetaController.getSetpoint());
        Logger.recordOutput("DriveShootCommand/thetaController/atSetpoint", thetaController.atSetpoint());
        Logger.recordOutput("DriveShootCommand/thetaController/atGoal", thetaController.atGoal());

        Translation2d wantedLinearSpeeds = new Translation2d(
            xSupplier.getAsDouble() * SOTM_MAX_VELOCITY.get(),
            ySupplier.getAsDouble() * SOTM_MAX_VELOCITY.get()
        );

        double errorDegrees = Math.abs(UnitConversions.radiansToDegrees(thetaController.getPositionError()));

        boolean isNear = errorDegrees < 7;

        if (isNear && !wasNear) {
            timer.restart();
        }

        wasNear = isNear;

        if (!isStatic && (errorDegrees < 1 || (errorDegrees < timer.get() * 10)) 
        && thetaController.atGoal() 
        && wantedLinearSpeeds.getSquaredNorm() == 0) {
            isStatic = true;
        } else if (isStatic && (!thetaController.atGoal() || wantedLinearSpeeds.getSquaredNorm() > 0)) {
            isStatic = false;
        }
        
        Logger.recordOutput("DriveShootCommand/isStatic", isStatic);

        if (isStatic) {
            Logger.recordOutput("DriveShootCommand/isLocking", true);
            lockDrive();
            timer.stop();
            return;
        }

        Logger.recordOutput("DriveShootCommand/isLocking", false);
        Translation2d limitedLinearSpeeds = accelerationLimiter.calculate(wantedLinearSpeeds);

        ChassisVelocities speeds = new ChassisVelocities(
                limitedLinearSpeeds.getX(),
                limitedLinearSpeeds.getY(),
                omega);

        runDrive(
                ChassisVelocities.fromFieldRelativeSpeeds(
                        speeds,
                        Drive.isRedAlliance()
                                ? rot.plus(Rotation2d.k180deg)
                                : rot));
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Set.of(drive);
    }
}
