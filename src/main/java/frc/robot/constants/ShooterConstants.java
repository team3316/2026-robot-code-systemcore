package frc.robot.constants;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import frc.robot.util.LoggedTunableNumber;

public class ShooterConstants {
  public static final LoggedTunableNumber flywheelVelocityTolerance =
      new LoggedTunableNumber("Shooter/FlywheelVelocityTolerance", 7); // RPS

  public static final LoggedTunableNumber flywheelKp =
      new LoggedTunableNumber("Shooter/Flywheel/kP", 30); // Amps/RPS
  public static final LoggedTunableNumber flywheelCloseKp =
      new LoggedTunableNumber("Shooter/Flywheel/CloseKp", 7); // Amps/RPS
  public static final LoggedTunableNumber flywheelKs =
      new LoggedTunableNumber("Shooter/Flywheel/kS", 5); // Amps
  public static final LoggedTunableNumber flywheelKv =
      new LoggedTunableNumber("Shooter/Flywheel/kV", 0);
  public static final LoggedTunableNumber flywheelKd =
      new LoggedTunableNumber("Shooter/Flywheel/kD", 0);

  public static final LoggedTunableNumber topWheelKp =
      new LoggedTunableNumber("Shooter/TopWheel/kP", 5); // Amps/RPS
  public static final LoggedTunableNumber topWheelKs =
      new LoggedTunableNumber("Shooter/TopWheel/kS", 9); // Amps
  public static final LoggedTunableNumber topWheelKv =
      new LoggedTunableNumber("Shooter/TopWheel/kV", 0);
  public static final LoggedTunableNumber topWheelKd =
      new LoggedTunableNumber("Shooter/TopWheel/kD", 0);


  public static final LoggedTunableNumber feederKp =
      new LoggedTunableNumber("Shooter/Feeder/kP", 12); // Amps/RPS
  public static final LoggedTunableNumber feederKv =
      new LoggedTunableNumber("Shooter/Feeder/kV", 0);
  public static final LoggedTunableNumber feederKs =
      new LoggedTunableNumber("Shooter/Feeder/kS", 4.5); // Amps
  public static final LoggedTunableNumber feederKd =
      new LoggedTunableNumber("Shooter/Feeder/kD", 0);

    
  public static final LoggedTunableNumber topWheelRPS =
    new LoggedTunableNumber("Shooter/TopWheelRPS", 40);
  public static final LoggedTunableNumber flyWheelRPS =
    new LoggedTunableNumber("Shooter/FlyWheelRPS", 40);
  public static final LoggedTunableNumber feederRPS =
        new LoggedTunableNumber("Shooter/FeederRPS", 50);
  public static final LoggedTunableNumber feederEjectRPS =
    new LoggedTunableNumber("Shooter/FeederEjectRPS", -30);
  public static final LoggedTunableNumber flywheelEjectRPS =
    new LoggedTunableNumber("Shooter/FlywheelEjectRPS", -30);

  public static final int DRUM_TOP_RIGHT_LEADER_ID = 45, DRUM_TOP_LEFT_FOLLOWER_ID = 44;
  public static final int DRUM_BOTTOM_RIGHT_FOLLOWER_ALIGNED_ID = 47, DRUM_BOTTOM_LEFT_FOLLOWER_OPPOSED_ID = 46;
  public static final int TOP_WHEEL_RIGHT_LEADER_MOTOR_ID = 42;
  public static final int TOP_WHEEL_LEFT_FOLLOWER_MOTOR_ID = 43;
  public static final int FEEDER_MOTOR_ID = 41, FEEDER_FOLLOWER_ID = 40;

  public static final Translation2d robotToShooter = new Translation2d(-0.136, 0);

  public static final LoggedTunableNumber passingDistance = new LoggedTunableNumber("Shooter/PassingDistance", 6);

  // Maps relating distance from hub to shot parameters
  public static final InterpolatingDoubleTreeMap flywheelSpeedMap = new InterpolatingDoubleTreeMap();
  public static final InterpolatingDoubleTreeMap feederSpeedMap = new InterpolatingDoubleTreeMap();
  public static final InterpolatingDoubleTreeMap shotTimeMap = new InterpolatingDoubleTreeMap();

  static {
    flywheelSpeedMap.put(2.0, 36.0);
    shotTimeMap.put(2.0, 1.06);
    feederSpeedMap.put(2.0, 24.0);

    flywheelSpeedMap.put(2.5, 37.5);
    shotTimeMap.put(2.5, 1.08);
    feederSpeedMap.put(2.5, 25.125);
    
    flywheelSpeedMap.put(3.0, 41.0);
    shotTimeMap.put(3.0, 1.12);
    feederSpeedMap.put(3.0, 27.75);
    
    flywheelSpeedMap.put(3.5, 47.0);
    shotTimeMap.put(3.5, 1.19);
    feederSpeedMap.put(3.5, 28.5);

    flywheelSpeedMap.put(4.0, 60.0);
    shotTimeMap.put(4.0, 1.18);
    feederSpeedMap.put(4.0, 32.0);

    flywheelSpeedMap.put(4.5, 70.0);
    shotTimeMap.put(4.5, 1.08);
    feederSpeedMap.put(4.5, 35.0);
  }
}
