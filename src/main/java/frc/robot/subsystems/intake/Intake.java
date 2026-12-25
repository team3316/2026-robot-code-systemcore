package frc.robot.subsystems.intake;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.ConditionalCommand;
import org.wpilib.command2.SubsystemBase;

import static frc.robot.constants.IntakeConstants.*;

import java.util.function.BooleanSupplier;

import frc.robot.constants.IntakeConstants;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class Intake extends SubsystemBase {
  private IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
  private IntakeState targetState = IntakeState.CLOSED;
  private IntakeState currentState = IntakeState.CLOSED;
  private Command currentCommand = Commands.none();
  private boolean isIntakeInitialized = false;

  public static enum IntakeState {
    INTAKE(OPEN_POSITION, INTAKE_ROLLER_PERCENT),
    INTAKE_AUTO(OPEN_POSITION, AUTO_INTAKE_ROLLER_PERCENT),
    OPEN(OPEN_POSITION, CLOSED_ROLLER_PERCENT),
    EJECT(OPEN_POSITION, EJECT_ROLLER_PERCENT),
    CLOSED(CLOSED_POSITION, CLOSED_ROLLER_PERCENT),
    FEED_MAX(CLOSED_POSITION, INTAKE_ROLLER_PERCENT),
    OPEN_AT_AUTO_START(OPEN_POSITION, AUTO_START_ROLLER_PERCENT);

    public final Rotation2d intakePosition;
    public final double intakeRollerPercent;

    private IntakeState(Rotation2d intakePosition, double intakeRollerPercent) {
      this.intakePosition = intakePosition;
      this.intakeRollerPercent = intakeRollerPercent;
    }
  }

  public Intake(IntakeIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);
    currentCommand = getCurrentCommand();
    IntakeState newState = getCurrentState();
    Logger.recordOutput("Intake/currentCommand", currentCommand == null ? "None" : currentCommand.getName());
    Logger.recordOutput("Intake/targetState", targetState.toString());
    Logger.recordOutput("Intake/currentState", newState.toString());

    if (!RobotState.isEnabled()) {
      stop();
    }

    if (!isIntakeInitialized) {
      io.resetIntakePivotEncoder();
      isIntakeInitialized = true;
    }

    updateTunables();

    if (newState != currentState && newState == targetState) {
      if (newState == IntakeState.INTAKE || newState == IntakeState.INTAKE_AUTO || newState == IntakeState.EJECT) {
        io.holdPivot();
      } else {
        io.stopPivot();
      }
    }

    currentState = newState;

    io.setPivotVoltage();
  }

  private void setIntakeState(IntakeState state) {
    targetState = state;
    io.setIntakePosition(state.intakePosition);
    io.setRollerPercent(state.intakeRollerPercent);
  }

  public IntakeState getCurrentState() { // Determine the current state based on position and roller speed
    for (IntakeState state : IntakeState.values()) {
      if (Math.abs(state.intakePosition.minus(inputs.pivotPosition).getDegrees()) < INTAKE_POSITION_TOLERANCE_DEG) {
        if (Math.abs(inputs.rightRollerDutyCycle - state.intakeRollerPercent) < INTAKE_ROLLER_PERCENT_TOLERANCE) {
          return state;
        }
      }
    }
    return currentState;
  }

  public boolean anyChanged(LoggedTunableNumber... vals) {
    for(LoggedTunableNumber val : vals) {
      if(val.hasChanged(hashCode())){
        return true;
      }
    }
    return false;
  }

  public void updateTunables(){
    if (anyChanged(PIVOT_KP, PIVOT_KI, PIVOT_KD, PIVOT_KG, PIVOT_KS, PIVOT_KV)) {
      io.setPivotMotorGain(
        PIVOT_KP.getAsDouble(),
        PIVOT_KI.getAsDouble(),
        PIVOT_KD.getAsDouble(),
        PIVOT_KG.getAsDouble(),
        PIVOT_KS.getAsDouble(),
        PIVOT_KV.getAsDouble()
      );
    }
  }

  public Command IntakeRollerOnOut(){
    return this.startEnd(() -> io.setRollerPercent(-0.6), this::stop);
  }

  public void updateSuperStructureDashboard(String base) {
    Logger.recordOutput(base + "/Intake/Connected", inputs.isRightRollerConnected && inputs.isLeftRollerConnected&& inputs.isPivotConnected);
    Logger.recordOutput(base + "/Intake/PivotConnected", inputs.isPivotConnected);
    Logger.recordOutput(base + "/Intake/rightRollerConnected", inputs.isRightRollerConnected);
    Logger.recordOutput(base + "/Intake/leftRollerConnected", inputs.isLeftRollerConnected);
    Logger.recordOutput(base + "/Intake/State", currentState.toString());
    Logger.recordOutput(base + "/Intake/PivotPositionDeg", inputs.pivotPosition.getDegrees());
    Logger.recordOutput(base + "/Intake/RollerVelocityRPM", inputs.rightRollerVelocity);
  }
  

  public void stop() {
    io.stop();
  }
  
  /**  
   * Description: This command sets the intake state.
  */
  public Command setIntakeStateCmd(IntakeState state) {
    return this.runOnce(() -> setIntakeState(state)).andThen(Commands.waitUntil(() -> currentState == state));
  }

  /**
   * Description: This command stops the intake subsystem.
   * <p>Termination: This command terminates immediately after execution.
   */
  public Command stopIntakeCmd() {
    return Commands.runOnce(() -> stop());
  }

  public Command intakeCmd() {
    return Commands
        .repeatingSequence(
            setIntakeStateCmd(IntakeState.INTAKE).until(() -> inputs.pivotTorqueCurrent < -45),
            setIntakeStateCmd(IntakeState.CLOSED)
                .andThen(Commands.waitUntil(() -> inputs.pivotPosition.getDegrees() > IntakeConstants.INTAKE_SEQ_CLOSED_THRESH)))
        .until(() -> inputs.pivotPosition.getDegrees() < IntakeConstants.INTAKE_SEQ_OPEN_THRESH)
        .andThen(setIntakeStateCmd(IntakeState.INTAKE)).andThen(
            Commands.waitUntil(() -> false))
        .finallyDo(() -> setIntakeState(IntakeState.OPEN));
  }

  public Command ejectCmd() {
    return setIntakeStateCmd(IntakeState.EJECT).andThen(Commands.waitUntil(() -> false)).finallyDo(() -> setIntakeState(IntakeState.OPEN));
  }

  public Command timedSetStateCmd(IntakeState state, double seconds) {
    return setIntakeStateCmd(state).until(() -> currentState == state).withTimeout(seconds).finallyDo(this::stop);
  }

  public Command feedCmd() {
    return Commands.repeatingSequence(
        setIntakeStateCmd(IntakeState.INTAKE).withTimeout(INTAKE_FEED_DOWN_TIMEOUT),
        setIntakeStateCmd(IntakeState.FEED_MAX).until(() -> inputs.pivotTorqueCurrent > INTAKE_FEED_CURRENT_THRESHOLD))
        .until(() -> currentState == IntakeState.FEED_MAX).andThen(Commands.waitUntil(() -> false))
        .finallyDo(() -> setIntakeState(IntakeState.OPEN));
  }

  public Command runPivotVoltage(double volts) {
    return this.runOnce(() -> io.runPivotVoltage(volts));
  }

}
