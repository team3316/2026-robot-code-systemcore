package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix.sensors.PigeonIMU;
import com.ctre.phoenix.sensors.PigeonIMU.PigeonState;
import org.wpilib.math.geometry.Rotation2d;
import java.util.Queue;

public class GyroIOPigeon implements GyroIO {
  private final PigeonIMU imu;

  private final Queue<Double> timestampQueue;
  private final Queue<Double> yawQueue;

  double rates[] = new double[3];

  double angles[] = new double[3];

  /** Holds [yaw, pitch, roll] in degrees from getYawPitchRoll(). */
  double yawPitchRoll[] = new double[3];

  public GyroIOPigeon(int port) {
    imu = new PigeonIMU(port);

    timestampQueue = PhoenixOdometryThread.getInstance().makeTimestampQueue();
    yawQueue = PhoenixOdometryThread.getInstance().registerSignal(imu::getFusedHeading);
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.connected = imu.getState() == PigeonState.Ready;

    imu.getAccumGyro(angles);

    inputs.yawPosition = Rotation2d.fromRadians(Math.toRadians(angles[2]));

    // Angular velocity on the Pigeon 1 is funky
    imu.getRawGyro(rates);
    inputs.yawVelocityRadPerSec = DegreesPerSecond.of(rates[2]).in(RadiansPerSecond);

    // Read pitch and roll from getYawPitchRoll: indices [0]=yaw, [1]=pitch, [2]=roll (degrees)
    imu.getYawPitchRoll(yawPitchRoll);
    inputs.pitchPositionRad = Math.toRadians(yawPitchRoll[1]);
    inputs.rollPositionRad = Math.toRadians(yawPitchRoll[2]);

    // Cursed java streams
    inputs.odometryYawTimestamps = timestampQueue.stream().mapToDouble((x) -> x).toArray();
    inputs.odometryYawPositions =
        yawQueue.stream()
            .map((Double value) -> Rotation2d.fromDegrees(value))
            .toArray(Rotation2d[]::new);

    timestampQueue.clear();
    yawQueue.clear();
  }
}
