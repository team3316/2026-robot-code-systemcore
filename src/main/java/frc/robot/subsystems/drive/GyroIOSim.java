package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.*;

import frc.robot.util.PhoenixUtil;
import org.ironmaple.simulation.drivesims.GyroSimulation;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class GyroIOSim implements GyroIO {
  private final GyroSimulation sim;

  private final LoggedNetworkNumber simPitchDeg =
      new LoggedNetworkNumber("Sim/Gyro/PitchDeg", 0.0);

  private final LoggedNetworkNumber simRollDeg =
      new LoggedNetworkNumber("Sim/Gyro/RollDeg", 0.0);

  public GyroIOSim(GyroSimulation gyroSim) {
    sim = gyroSim;
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.connected = true;
    inputs.yawPosition = sim.getGyroReading();
    inputs.yawVelocityRadPerSec = sim.getMeasuredAngularVelocity().in(RadiansPerSecond);
    inputs.odometryYawTimestamps = PhoenixUtil.getSimOdometryTimestamps();
    inputs.odometryYawPositions = sim.getCachedGyroReadings();
    inputs.pitchPositionRad = Math.toRadians(simPitchDeg.get());
    inputs.rollPositionRad = Math.toRadians(simRollDeg.get());
  }
}
