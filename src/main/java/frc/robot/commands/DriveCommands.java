// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.commands;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import frc.robot.constants.DrivetrainConstants;
import frc.robot.constants.FieldConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TranslationSlewRateLimiter;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;

public class DriveCommands {
  public static final LoggedTunableNumber ANGLE_KP = new LoggedTunableNumber("Drive/Angle/kP",5);
  public static final LoggedTunableNumber ANGLE_KI = new LoggedTunableNumber("Drive/Angle/kI",0);
  public static final LoggedTunableNumber ANGLE_KD = new LoggedTunableNumber("Drive/Angle/kD",0);
  public static final double ANGLE_MAX_VELOCITY = Math.PI * 2;
  public static final double ANGLE_MAX_ACCELERATION = 10.0;
  public static final LoggedTunableNumber DRIVE_POSE_KP = new LoggedTunableNumber("Drive/pose kP",4);
  public static final LoggedTunableNumber DRIVE_POSE_KD = new LoggedTunableNumber("Drive/pose kD",0);
  public static final double FF_START_DELAY = 2.0; // Secs
  public static final double FF_RAMP_RATE = 0.1; // Volts/Sec
  public static final double WHEEL_RADIUS_MAX_VELOCITY = 0.25; // Rad/Sec
  public static final double WHEEL_RADIUS_RAMP_RATE = 0.05; // Rad/Sec^2
  private static TranslationSlewRateLimiter accelerationLimiter = new TranslationSlewRateLimiter(DrivetrainConstants.MAX_LINEAR_ACCELERATION.in(MetersPerSecondPerSecond));

  private DriveCommands() {}

  /**
   * Runs the drive at the desired velocity.
   * @param drive The drive subsystem to control
   * @param xSupplier A supplier for the x speed as a percentage of max speed
   * @param ySupplier A supplier for the y speed as a percentage of max speed
   * @param omegaSupplier A supplier for the angular velocity as a percentage of max angular velocity
   */

  public static Command driveCmd(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier,
      BooleanSupplier limitAccel) {
    double maxLinearVel = DrivetrainConstants.MAX_LINEAR_VELOCITY.in(MetersPerSecond);
    double maxAngularVel = DrivetrainConstants.MAX_ANGULAR_VELOCITY.in(RadiansPerSecond);

    return drive.startRun(
        () -> {
          ChassisVelocities speeds = ChassisVelocities.fromRobotRelativeSpeeds(drive.getChassisVelocities(),
              Drive.isRedAlliance() ? drive.getRotation().plus(Rotation2d.kPi) : drive.getRotation());
          accelerationLimiter.reset(new Translation2d(speeds.vx, speeds.vy));
        },
        () -> {
          Translation2d wantedVelocity = new Translation2d(
              xSupplier.getAsDouble() * maxLinearVel,
              ySupplier.getAsDouble() * maxLinearVel);

          if (limitAccel.getAsBoolean()) {
            wantedVelocity = accelerationLimiter.calculate(wantedVelocity);
          }

          // Convert to field relative speeds & send command
          ChassisVelocities speeds = new ChassisVelocities(
              wantedVelocity.getX(),
              wantedVelocity.getY(),
              omegaSupplier.getAsDouble() * maxAngularVel);

          drive.runVelocity(
              ChassisVelocities.fromFieldRelativeSpeeds(
                  speeds,
                  Drive.isRedAlliance()
                      ? drive.getRotation().plus(Rotation2d.k180deg)
                      : drive.getRotation()));
        });
  }

  /**
   * Sets the maximum acceleration for the drive. This will affect any commands
   * that use driveAccelerationLimitCmd.
   * 
   * @param accelerationLimit The maximum acceleration in meters/sec^2
   */

  public static void setAccelerationLimit(double accelerationLimit) {
    accelerationLimiter = new TranslationSlewRateLimiter(accelerationLimit);
  }

public static LoggedTunableNumber TRENCH_TIME_CONSTANT = new LoggedTunableNumber("trenchAlignment/t", 0.15); 
  public static Command driveUnderTrenchCmd(
      Drive drive, DoubleSupplier xSupplier, DoubleSupplier ySupplier) {
    ProfiledPIDController yPoseController =
        new ProfiledPIDController(
            DRIVE_POSE_KP.getAsDouble(),
            0.0,
            DRIVE_POSE_KD.getAsDouble(),
            new TrapezoidProfile.Constraints(
                DrivetrainConstants.MAX_LINEAR_VELOCITY.in(MetersPerSecond),
                DrivetrainConstants.MAX_LINEAR_ACCELERATION.in(MetersPerSecondPerSecond)));
    ProfiledPIDController angleController = new ProfiledPIDController(
      ANGLE_KP.getAsDouble(),
      0.0,
      ANGLE_KD.getAsDouble(),
      new TrapezoidProfile.Constraints(ANGLE_MAX_VELOCITY, ANGLE_MAX_ACCELERATION));
    angleController.enableContinuousInput(-Math.PI, Math.PI);

    // Construct command
    return Commands.run(
            () -> {
              double targetY = drive.getPose().getY() > FieldConstants.LinesHorizontal.center ? FieldConstants.RightTrench.openingCenter : FieldConstants.LeftTrench.openingCenter;
              double y = Drive.isRedAlliance()
                  ? yPoseController.calculate(targetY - drive.getPose().getY(), 0)
                  : yPoseController.calculate(drive.getPose().getY() - targetY, 0);

              double targetAngle = Math.round(drive.getRotation().getRadians() / Math.PI) * Math.PI;
              double omega = angleController.calculate(
                  drive.getRotation().getRadians() - targetAngle,
                  0);

              Logger.recordOutput("Y Controller", y);

              // Calculate y speed

              // Convert to field relative speeds & send command
              ChassisVelocities speeds =
                  new ChassisVelocities(
                      xSupplier.getAsDouble()
                          * DrivetrainConstants.MAX_LINEAR_VELOCITY.in(MetersPerSecond),
                      y,
                      omega);

              drive.runVelocity(
                  ChassisVelocities.fromFieldRelativeSpeeds(
                      speeds,
                      Drive.isRedAlliance()
                          ? drive.getRotation().plus(new Rotation2d(Math.PI))
                          : drive.getRotation()));
            },
            drive)

        // Reset PID controller when command starts
        .beforeStarting(() -> {
          double targetY = drive.getPose().getY() > FieldConstants.LinesHorizontal.center
              ? FieldConstants.RightTrench.openingCenter
              : FieldConstants.LeftTrench.openingCenter;
          yPoseController.reset(Drive.isRedAlliance() ? (targetY - drive.getPose().getY()) : (drive.getPose().getY() - targetY), ySupplier.getAsDouble() * DrivetrainConstants.MAX_LINEAR_VELOCITY.in(MetersPerSecond));
          yPoseController.setPID(DRIVE_POSE_KP.get(), 0, DRIVE_POSE_KD.get());
          double targetAngle = Math.round(drive.getRotation().getRadians() / Math.PI) * Math.PI;
          angleController.reset(drive.getRotation().getRadians() - targetAngle, 0);
        });
  }

  /**
   * Runs the drive at the desired velocity while maintaining the x position to align with the tower.
   * @param drive The drive subsystem to control
   * @param ySupplier A supplier for the y speed as a percentage of max speed
  * @param isInverted A supplier for whether the robot is inverted (i.e. aligning with the tower from the left side)
   *
  */
  
  public static Command climbAlignCmd(
      Drive drive, DoubleSupplier ySupplier, BooleanSupplier isInverted) {
    ProfiledPIDController xPoseController =
        new ProfiledPIDController(
            DRIVE_POSE_KP.getAsDouble(),
            0.0,
            DRIVE_POSE_KD.getAsDouble(),
            new TrapezoidProfile.Constraints(
                DrivetrainConstants.MAX_LINEAR_VELOCITY.in(MetersPerSecond),
                DrivetrainConstants.MAX_LINEAR_ACCELERATION.in(MetersPerSecondPerSecond)));
    ProfiledPIDController angleController =
        new ProfiledPIDController(

            ANGLE_KP.getAsDouble(),
            0.0,
            ANGLE_KD.getAsDouble(),
            new TrapezoidProfile.Constraints(ANGLE_MAX_VELOCITY, ANGLE_MAX_ACCELERATION));
    angleController.enableContinuousInput(-Math.PI, Math.PI);
    // Construct command
    return drive.run(
            () -> {
              double targetX = Drive.isRedAlliance() ? FieldConstants.Tower.oppLeftUpright.getX() + 0.045 : FieldConstants.Tower.leftUpright.getX() - 0.045;
              double x = xPoseController.calculate(drive.getPose().getX(), targetX);
              
              double omega =
                  angleController.calculate(
                      drive.getRotation().getRadians(), isInverted.getAsBoolean()? Math.PI/2: -Math.PI/2);
              

              // Calculate y speed

              // Convert to field relative speeds & send command
              ChassisVelocities speeds =
                  new ChassisVelocities(
                      x,
                      ySupplier.getAsDouble()
                          * DrivetrainConstants.MAX_LINEAR_VELOCITY.in(MetersPerSecond),
                      omega);

              drive.runVelocity(
                  ChassisVelocities.fromFieldRelativeSpeeds(
                      speeds,
                      drive.getRotation()));
            })

        // Reset PID controller when command starts
        .beforeStarting(() -> xPoseController.reset(drive.getPose().getX()))
        .beforeStarting(() -> angleController.reset(drive.getRotation().getRadians()))
        .beforeStarting(() -> xPoseController.setPID(DRIVE_POSE_KP.get(), 0, DRIVE_POSE_KD.get()))
        .beforeStarting(() -> angleController.setPID(ANGLE_KP.getAsDouble(), 0, ANGLE_KD.get()));
  }


  /**
   * Measures the velocity feedforward constants for the drive motors.
   *
   * <p>This command should only be used in voltage control mode.
   */
  public static Command feedforwardCharacterization(Drive drive) {
    List<Double> velocitySamples = new LinkedList<>();
    List<Double> voltageSamples = new LinkedList<>();
    Timer timer = new Timer();

    return Commands.sequence(
        // Reset data
        Commands.runOnce(
            () -> {
              velocitySamples.clear();
              voltageSamples.clear();
            }),

        // Allow modules to orient
        Commands.run(
                () -> {
                  drive.runCharacterization(0.0);
                },
                drive)
            .withTimeout(FF_START_DELAY),

        // Start timer
        Commands.runOnce(timer::restart),

        // Accelerate and gather data
        Commands.run(
                () -> {
                  double voltage = timer.get() * FF_RAMP_RATE;
                  drive.runCharacterization(voltage);
                  velocitySamples.add(drive.getFFCharacterizationVelocity());
                  voltageSamples.add(voltage);
                },
                drive)

            // When cancelled, calculate and print results
            .finallyDo(
                () -> {
                  int n = velocitySamples.size();
                  double sumX = 0.0;
                  double sumY = 0.0;
                  double sumXY = 0.0;
                  double sumX2 = 0.0;
                  for (int i = 0; i < n; i++) {
                    sumX += velocitySamples.get(i);
                    sumY += voltageSamples.get(i);
                    sumXY += velocitySamples.get(i) * voltageSamples.get(i);
                    sumX2 += velocitySamples.get(i) * velocitySamples.get(i);
                  }
                  double kS = (sumY * sumX2 - sumX * sumXY) / (n * sumX2 - sumX * sumX);
                  double kV = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);

                  NumberFormat formatter = new DecimalFormat("#0.00000");
                  System.out.println("********** Drive FF Characterization Results **********");
                  System.out.println("\tkS: " + formatter.format(kS));
                  System.out.println("\tkV: " + formatter.format(kV));
                }));
  }

  /** Measures the robot's wheel radius by spinning in a circle. */
  public static Command wheelRadiusCharacterization(Drive drive) {
    SlewRateLimiter limiter = new SlewRateLimiter(WHEEL_RADIUS_RAMP_RATE);
    WheelRadiusCharacterizationState state = new WheelRadiusCharacterizationState();

    return Commands.parallel(
        // Drive control sequence
        Commands.sequence(
            // Reset acceleration limiter
            Commands.runOnce(
                () -> {
                  limiter.reset(0.0);
                }),

            // Turn in place, accelerating up to full speed
            Commands.run(
                () -> {
                  double speed = limiter.calculate(WHEEL_RADIUS_MAX_VELOCITY);
                  drive.runVelocity(new ChassisVelocities(0.0, 0.0, speed));
                },
                drive)),

        // Measurement sequence
        Commands.sequence(
            // Wait for modules to fully orient before starting measurement
            Commands.waitSeconds(1.0),

            // Record starting measurement
            Commands.runOnce(
                () -> {
                  state.positions = drive.getWheelRadiusCharacterizationPositions();
                  state.lastAngle = drive.getRotation();
                  state.gyroDelta = 0.0;
                }),

            // Update gyro delta
            Commands.run(
                    () -> {
                      var rotation = drive.getRotation();
                      state.gyroDelta += Math.abs(rotation.minus(state.lastAngle).getRadians());
                      state.lastAngle = rotation;
                    })

                // When cancelled, calculate and print results
                .finallyDo(
                    () -> {
                      double[] positions = drive.getWheelRadiusCharacterizationPositions();
                      double wheelDelta = 0.0;
                      for (int i = 0; i < 4; i++) {
                        wheelDelta += Math.abs(positions[i] - state.positions[i]) / 4.0;
                      }
                      double wheelRadius =
                          (state.gyroDelta * DrivetrainConstants.DRIVE_BASE_RADIUS) / wheelDelta;

                      NumberFormat formatter = new DecimalFormat("#0.000");
                      System.out.println(
                          "********** Wheel Radius Characterization Results **********");
                      System.out.println(
                          "\tWheel Delta: " + formatter.format(wheelDelta) + " radians");
                      System.out.println(
                          "\tGyro Delta: " + formatter.format(state.gyroDelta) + " radians");
                      System.out.println(
                          "\tWheel Radius: "
                              + formatter.format(wheelRadius)
                              + " meters, "
                              + formatter.format(UnitConversions.metersToInches(wheelRadius))
                              + " inches");
                    })));
  }

  private static class WheelRadiusCharacterizationState {
    double[] positions = new double[4];
    Rotation2d lastAngle = Rotation2d.kZero;
    double gyroDelta = 0.0;
  }
}
