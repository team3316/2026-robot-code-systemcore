package frc.robot.constants;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RadiansPerSecond;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.units.measure.AngularVelocity;
import frc.robot.util.LoggedTunableNumber;

public class IntakeConstants {
    public static final double INTAKE_PIVOT_MOTOR_CONVERSION_FACTOR = 1.0 / 48;
    public static final double INTAKE_ROLLER_MOTOR_CONVERSION_FACTOR = 1.0 / 2.7;

    public static final int INTAKE_PIVOT_MOTOR_SUPPLY_CURRENT_LIMIT = 40;
    public static final int INTAKE_PIVOT_MOTOR_STATOR_CURRENT_LIMIT = 120;
    public static final double INTAKE_PIVOT_MOTOR_MAX_VELOCITY = 360;
    public static final double INTAKE_PIVOT_MOTOR_MAX_ACCELERATION = 540;
    public static final boolean INTAKE_PIVOT_MOTOR_INVERTED = false;
    public static final Rotation2d INTAKE_PIVOT_GRAVITY_POSITION_OFFSET =  Rotation2d.fromDegrees(0);
    public static final LoggedTunableNumber PIVOT_KP = new LoggedTunableNumber("Intake/Pivot/Kp", 10);
    public static final LoggedTunableNumber PIVOT_KI = new LoggedTunableNumber("Intake/Pivot/Ki", 0.0);
    public static final LoggedTunableNumber PIVOT_KD = new LoggedTunableNumber("Intake/Pivot/Kd", 0.0);
    public static final LoggedTunableNumber PIVOT_KS = new LoggedTunableNumber("Intake/Pivot/Ks", 0.5);
    public static final LoggedTunableNumber PIVOT_KG = new LoggedTunableNumber("Intake/Pivot/Kg", 0.4);
    public static final LoggedTunableNumber PIVOT_KV = new LoggedTunableNumber("Intake/Pivot/Kv", 0.85);
   
    public static final int INTAKE_ROLLER_MOTOR_SUPPLY_CURRENT_LIMIT = 80;
    public static final int INTAKE_ROLLER_MOTOR_STATOR_CURRENT_LIMIT = 120;
    public static final boolean RIGHT_ROLLER_MOTOR_INVERTED = true;
    public static final boolean LEFT_ROLLER_MOTOR_INVERTED = false;
    public static final Rotation2d OPEN_POSITION = new Rotation2d(UnitConversions.degreesToRadians(15));
    public static final Rotation2d CLOSED_POSITION = new Rotation2d(UnitConversions.degreesToRadians(91));
    public static final double INTAKE_ROLLER_PERCENT = 0.7;
    public static final double AUTO_INTAKE_ROLLER_PERCENT = 1.0;
    public static final double EJECT_ROLLER_PERCENT = -0.5;
    public static final double CLOSED_ROLLER_PERCENT = 0.0;
    public static final double AUTO_START_ROLLER_PERCENT = -0.1;
    public static final double INTAKE_POSITION_TOLERANCE_DEG = 5.0; // in degs
    public static final double INTAKE_ROLLER_PERCENT_TOLERANCE = 0.01; // in +- pct
    public static final double INTAKE_FEED_CURRENT_THRESHOLD = 60;
    public static final double INTAKE_FEED_DOWN_TIMEOUT = 0.1;
    public static final double INTAKE_FEED_START_TIME = 0.5;

    public static final double INTAKE_SEQ_CLOSED_THRESH = 80; // Degrees
    public static final double INTAKE_SEQ_OPEN_THRESH = 20; // Degrees

    public static final double ROLLER_FEED_PERCENTAGE = 1.0;

    public static final double PIVOT_EXPECTED_ZERO = UnitConversions.degreesToRotations(-6);
    public static final boolean IS_EXTERNAL_ENCODER_INVERTED = true;

    public static final LoggedTunableNumber FEED_TORQUE_CURRENT = new LoggedTunableNumber("Intake/FeedTorqueCurrent", 35.0); // in amps
}
