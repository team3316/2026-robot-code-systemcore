package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.*;
import static frc.robot.constants.ShooterConstants.*;

import org.wpilib.util.Pair;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;
import frc.robot.commands.TorqueCurrentSysIdRoutine;
import frc.robot.commands.TorqueCurrentSysIdRoutine.Config;
import frc.robot.commands.TorqueCurrentSysIdRoutine.Mechanism;
import frc.robot.constants.Constants;
import frc.robot.constants.ShooterConstants;
import frc.robot.subsystems.shooter.ShotCalculator.ShotParameters;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.Within;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import java.util.stream.Stream;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Shooter extends SubsystemBase {
  private ShooterIO io;
  private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();

  private boolean spinningUp = false;
  private boolean shooting = false;
  Supplier<ShotParameters> paramsSupplier;

  private Debouncer isReadyDebouncer = new Debouncer(0.05);
  
  @AutoLogOutput(key="Shooter/CurrentSlot")
  private int currentSlot = 0;

  public Shooter(ShooterIO io) {
    this.io = io;

    io.setFlywheelGains(0, flywheelKp.get(), flywheelKd.get(), flywheelKv.get(), flywheelKs.get());
    io.setFlywheelGains(1, flywheelCloseKp.get(), flywheelKd.get(), flywheelKv.get(), flywheelKs.get());

    io.setTopWheelGains(topWheelKp.get(), topWheelKd.get(), topWheelKv.get(), topWheelKs.get());

    io.setFeederGains(feederKp.get(), feederKd.get(), feederKv.get(), feederKs.get());
  }

  private final TorqueCurrentSysIdRoutine flywheelSysId =
      new TorqueCurrentSysIdRoutine(
          new Config(
              Amps.of(50).div(Seconds.of(3)),
              Amps.of(30),
              Seconds.of(3),
              state -> Logger.recordOutput("Shooter/SysIdState", state.toString())),
          new Mechanism(
              c -> io.setFlywheelOpenLoop(c.in(Amps)),
              log -> {
                log.motor("shooter-flywheel")
                    .voltage(Volts.of(inputs.leaderTopRightData.torqueCurrent))
                    .angularPosition(Rotations.of(inputs.leaderTopRightData.positionRot))
                    .angularVelocity(
                        RotationsPerSecond.of(inputs.leaderTopRightData.velocityRotationsPerSecond));
              },
              this));

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Shooter", inputs);

    if (Constants.tuningMode) updateTunables();

    Command currentCommand = super.getCurrentCommand();
    Logger.recordOutput(
        "Shooter/currentCommand", currentCommand == null ? "" : currentCommand.getName());

    if (!RobotState.isEnabled()) {
      this.stop();
    }
  }

  private boolean anyChanged(LoggedTunableNumber... vals) {
    return Stream.of(vals).anyMatch(v -> v.hasChanged(hashCode()));
  }

  public Command passCommand(BooleanSupplier shouldPass, Command hopper) {
    return spinUp(() -> flywheelSpeedMap.get(passingDistance.get()))
      .andThen(Commands.repeatingSequence(
        spinUp().until(shouldPass),
        shoot().alongWith(hopper).onlyWhile(shouldPass)
      )); 
  }

  private void updateTunables() {
    if (anyChanged(flywheelKp, flywheelKv, flywheelKd, flywheelCloseKp, flywheelKs)) {
      io.setFlywheelGains(0, flywheelKp.get(), flywheelKd.get(), flywheelKv.get(), flywheelKs.get());
      io.setFlywheelGains(1, flywheelCloseKp.get(), flywheelKd.get(), flywheelKv.get(), flywheelKs.get());
    }

    if (anyChanged(topWheelKp, flywheelKd, topWheelKs, topWheelKv)) {
      io.setTopWheelGains(topWheelKp.get(), topWheelKd.get(), topWheelKv.get(), topWheelKs.get());
    }

    if (anyChanged(feederKp, feederKv, feederKs, feederKd)) {
      io.setFeederGains(feederKp.get(), feederKd.get(), feederKv.get(), feederKs.get());
    }
  }

  public Command shoot(Supplier<Pair<Double, Double>> supp) {
    return this.startRun(
            () -> {
              currentSlot = 0;
              shooting = true;
            },
            () -> {
              var p = supp.get();
              double error = Math.abs(p.getFirst() - inputs.leaderTopRightData.velocityRotationsPerSecond);
              if (error < flywheelVelocityTolerance.get()) {
                currentSlot = 1;
              } else if (error > flywheelVelocityTolerance.get() * 1.5) {
                currentSlot = 0;
              }
              io.setFlywheelVelocity(p.getFirst(), currentSlot);
              io.setTopWheelVelocity(p.getFirst(), 0);
              io.setFeederVelocity(p.getSecond());
            })
        .finallyDo(this::stop);
  }

  /**
   * Spin up the flywheel and top wheel with the calculated velocities.
   *
   * <p><b>Ends only when interrupted</b>; stops motors at end
   */
  public Command shoot() {
    return shoot(() -> {
      var p = paramsSupplier.get();
      return Pair.of(p.flywheelVelocityRPS(), p.feederVelocityRPS());
    });
  }

  public double getFlywheelTargetRPS() {
    return paramsSupplier.get().flywheelVelocityRPS();
  }

  public Command flywheelOutCommand() {
    return this.startEnd(() -> io.setFlywheelVelocity(ShooterConstants.flywheelEjectRPS.get()), this::stop);
  }

  public Command feederOutCommand(){
    return this.startEnd(() -> io.setFeederVelocity(ShooterConstants.feederEjectRPS.get()), this::stop);
  }

  public Command stopCommand(){
    return this.runOnce(
      this::stop
    );
  }
  
  public Command spinUp(DoubleSupplier flywheelVelocity) {
    return this.run(
            () -> {
              currentSlot = 0;
              spinningUp = true;
              io.setFlywheelVelocity(flywheelVelocity.getAsDouble(), 0);
              io.setTopWheelVelocity(flywheelVelocity.getAsDouble());
            })
        .until(this::isReady)
        .finallyDo(() -> {
          currentSlot = 1;
          io.setFlywheelVelocity(flywheelVelocity.getAsDouble(), 1);
          spinningUp = false;
        })
        .handleInterrupt(this::stop);
  }

  public Command spinUp() {
    return spinUp(() -> {
      return paramsSupplier.get().flywheelVelocityRPS();
    });
  }

  /**
   * Check whether the shooter is ready to shoot, i.e. the flywheel velocity is within tolerance of
   * the target velocity
   */
  @AutoLogOutput
  public boolean isReady() {
    return isReadyDebouncer.calculate(Within.range(
        paramsSupplier.get().flywheelVelocityRPS(),
        inputs.leaderTopRightData.velocityRotationsPerSecond,
        flywheelVelocityTolerance.get()) && Within.range(
          paramsSupplier.get().flywheelVelocityRPS(),
          inputs.leaderRightTopWheelData.velocityRotationsPerSecond, flywheelVelocityTolerance.get()));
  }

  public double getSpinUpProgress() {
    return inputs.leaderTopRightData.velocityRotationsPerSecond / paramsSupplier.get().flywheelVelocityRPS();
  }

  public boolean isSpinningUp() {
    return spinningUp;
  }

  public boolean isShooting() {
    return shooting;
  }

  /**
   * Set the shot parameter supplier for the subsystem
   */
  public void setParamsSupplier(Supplier<ShotParameters> paramsSupplier) {
    this.paramsSupplier = paramsSupplier;
  }

  public Command flywheelSysIdQuasistatic(SysIdRoutine.Direction dir) {
    return flywheelSysId.quasistatic(dir);
  }

  public Command flywheelSysIdDynamic(SysIdRoutine.Direction dir) {
    return flywheelSysId.dynamic(dir);
  }

  public double getFlywheelLeaderCurrent() {
    return inputs.leaderTopRightData.torqueCurrent;
  }

  /** Stops all shooter motors and cancels any running commands */
  public void stop() {
    io.stop();
    spinningUp = false;
    shooting = false;
  }

  public void updateSuperStructureDashboard(String base) {
    boolean leaderTopRightConnected = inputs.leaderTopRightData.isConnected;
    boolean followerOpposedTopLeftConnected = inputs.followerOpposedTopLeftData.isConnected;
    boolean followerAlignedBottomRightConnected = inputs.followerAlignedBottomRightData.isConnected;
    boolean followerOpposedBottomLeftConnected = inputs.followerOpposedBottomLeftData.isConnected;
    boolean leaderRightTopWheelConnected = inputs.leaderRightTopWheelData.isConnected;
    boolean followerLeftTopWheelConnected = inputs.followerLeftTopWheelData.isConnected;
    boolean feederConnected = inputs.feederData.isConnected;

    Logger.recordOutput(base + "/Shooter/Ready", isReady());
    Logger.recordOutput(base + "/Shooter/SpinUp", isSpinningUp());
    Logger.recordOutput(base + "/Shooter/Connected", leaderTopRightConnected && followerOpposedTopLeftConnected && followerAlignedBottomRightConnected && followerOpposedBottomLeftConnected && leaderRightTopWheelConnected && followerLeftTopWheelConnected && feederConnected);
    Logger.recordOutput(base + "/Shooter/LeaderTopRightConnected", leaderTopRightConnected);
    Logger.recordOutput(base + "/Shooter/FollowerOpposedTopLeftConnected", followerOpposedTopLeftConnected);
    Logger.recordOutput(base + "/Shooter/FollowerAlignedBottomRightConnected", followerAlignedBottomRightConnected);
    Logger.recordOutput(base + "/Shooter/FollowerOpposedBottomLeftConnected", followerOpposedBottomLeftConnected);
    Logger.recordOutput(base + "/Shooter/LeaderRightTopWheelConnected", leaderRightTopWheelConnected);
    Logger.recordOutput(base + "/Shooter/FollowerLeftTopWheelConnected", followerLeftTopWheelConnected);
    Logger.recordOutput(base + "/Shooter/FeederConnected", feederConnected);
    
    Logger.recordOutput(base + "/Shooter/FlywheelRPM_Leader", inputs.leaderTopRightData.velocityRotationsPerSecond * 60.0);
    Logger.recordOutput(base + "/Shooter/FlywheelRPM_Follower", inputs.followerOpposedTopLeftData.velocityRotationsPerSecond * 60.0);
    Logger.recordOutput(base + "/Shooter/FlywheelRPM_FollowerAligned", inputs.followerAlignedBottomRightData.velocityRotationsPerSecond * 60.0);
    Logger.recordOutput(base + "/Shooter/FlywheelRPM_FollowerOpposed2", inputs.followerOpposedBottomLeftData.velocityRotationsPerSecond * 60.0);
    Logger.recordOutput(base + "/Shooter/TopWheelRPM", inputs.leaderRightTopWheelData.velocityRotationsPerSecond * 60.0);
    Logger.recordOutput(base + "/Shooter/FeederRPM", inputs.feederData.velocityRotationsPerSecond * 60.0);
    
    Logger.recordOutput(base + "/Shooter/FlywheelTempC_Leader", inputs.leaderTopRightData.motorTempCelsius);
    Logger.recordOutput(base + "/Shooter/FlywheelTempC_Follower", inputs.followerOpposedTopLeftData.motorTempCelsius);
    Logger.recordOutput(base + "/Shooter/FlywheelTempC_FollowerAligned", inputs.followerAlignedBottomRightData.motorTempCelsius);
    Logger.recordOutput(base + "/Shooter/FlywheelTempC_FollowerOpposed2", inputs.followerOpposedBottomLeftData.motorTempCelsius);
  }
}
