package frc.robot.commands;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.command2.Command;
import frc.robot.constants.LevelCommandConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

/**
 * Autonomously levels the robot with the field surface.
 *
 * Linear-Algebra Math
 *
 * The robot's chassis surface has a <em>normal vector</em> derived from the gyro's pitch (θ_p,
 * nose-up positive) and roll (θ_r, right-lean positive):
 *
 *   n_robot = [ sin(θ_r),
 *               sin(θ_p) * cos(θ_r),
 *               cos(θ_p) * cos(θ_r) ]
 *
 * A level robot has normal n_level = [0, 0, 1]. The tilt vector
 * t is the projection of n_robot onto the XY-plane — i.e., the
 * horizontal deviation of the normal from "straight up":
 *
 *   t = n_robot - (n_robot · n_level) * n_level
 *     = [ sin(θ_r), sin(θ_p)*cos(θ_r), 0 ]
 *
 * The magnitude ‖t‖ is the total tilt angle. Two PIDControllers close the
 * loop: pitch error → robot-relative vX correction, roll error → robot-relative vY correction.
 * The command finishes when both controllers are simultaneously within
 * LevelCommandConstants#TOLERANCE_RAD.
 *
 * Sign convention (verified on physical robot with Pigeon2):
 *   Nose-up   → pitchRad > 0 → normalY > 0 → vX = Kp*(0-normalY) < 0 → drives backward ✓
 *   Right-lean → rollRad  > 0 → normalX < 0 → vY = Kp*(0-normalX) > 0 → strafes right  ✓
 *   (Roll axis is physically inverted on this robot's Pigeon2 mounting.)
 */
public class LevelRobotCommand extends Command {

    private final Drive drive;
    private final PIDController pitchController;
    private final PIDController rollController;

    public LevelRobotCommand(Drive drive) {
        this.drive = drive;
        pitchController = new PIDController(
                LevelCommandConstants.PITCH_KP.get(),
                LevelCommandConstants.PITCH_KI.get(),
                LevelCommandConstants.PITCH_KD.get());
        rollController = new PIDController(
                LevelCommandConstants.ROLL_KP.get(),
                LevelCommandConstants.ROLL_KI.get(),
                LevelCommandConstants.ROLL_KD.get());
        addRequirements(drive);
    }

    /**
     * Returns true when the robot's tilt magnitude (‖tilt vector‖) is within the
     * configured {@link LevelCommandConstants#TOLERANCE_RAD}.
     *
     * Use this as a gate condition in autonomous shooting sequences — only allow a shot if this
     * returns true.
     *
     * @param drive The drive subsystem to query pitch and roll from.
     */
    public static boolean isLevel(Drive drive) {
        double pitch = drive.getPitchRad();
        double roll = drive.getRollRad();
        double tiltX = -Math.sin(roll); // sign matches normalX in execute() — Pigeon2 roll is inverted
        double tiltY = Math.sin(pitch) * Math.cos(roll); // sign matches normalY in execute()
        double tiltMagnitude = Math.hypot(tiltX, tiltY);
        return tiltMagnitude <= LevelCommandConstants.TOLERANCE_RAD.get();
    }

    @Override
    public void initialize() {
        pitchController.setPID(
                LevelCommandConstants.PITCH_KP.get(),
                LevelCommandConstants.PITCH_KI.get(),
                LevelCommandConstants.PITCH_KD.get());
        rollController.setPID(
                LevelCommandConstants.ROLL_KP.get(),
                LevelCommandConstants.ROLL_KI.get(),
                LevelCommandConstants.ROLL_KD.get());

        double tol = LevelCommandConstants.TOLERANCE_RAD.get();
        pitchController.setTolerance(tol);
        rollController.setTolerance(tol);

        pitchController.reset();
        rollController.reset();

        Logger.recordOutput("Level/Active", true);
    }

    @Override
    public void execute() {
        //1. Read tilt angles from the gyro
        double pitchRad = drive.getPitchRad();
        double rollRad = drive.getRollRad();

        //2. Compute the 3-D robot surface tilt vector (XY-plane projection of the normal)
        //   tilt_X = -sin(θ_r)           — roll  component: negated to match physical Pigeon2 mounting
        //   tilt_Y =  sin(θ_p) * cos(θ_r)— pitch component: nose-up positive
        //   tilt_Z = 0                    — by definition (projected onto XY plane)
        //
        //   NOTE on signs: both the pitch (normalY) and roll (normalX) components are verified
        //   against the physical robot. The Pigeon2's roll axis is inverted relative to the
        //   robot-relative vY convention, so normalX uses -sin(θ_r).
        double normalX = -Math.sin(rollRad); // BUG FIX: negated to correct inverted roll axis
        double normalY = Math.sin(pitchRad) * Math.cos(rollRad); // BUG FIX: was -sin(θ_p)
        // normalZ = cos(θ_p)*cos(θ_r)  — not needed for control but logged for visualization
        double normalZ = Math.cos(pitchRad) * Math.cos(rollRad);

        // ── 3. Tilt magnitude — the Euclidean norm of the XY tilt components
        double tiltMagnitude = Math.hypot(normalX, normalY);

        // ── 4. Hot-reload PID gains if changed on the dashboard
        LoggedTunableNumber.ifChanged(
                hashCode(),
                () -> {
                    pitchController.setPID(
                            LevelCommandConstants.PITCH_KP.get(),
                            LevelCommandConstants.PITCH_KI.get(),
                            LevelCommandConstants.PITCH_KD.get());
                    rollController.setPID(
                            LevelCommandConstants.ROLL_KP.get(),
                            LevelCommandConstants.ROLL_KI.get(),
                            LevelCommandConstants.ROLL_KD.get());
                    double t = LevelCommandConstants.TOLERANCE_RAD.get();
                    pitchController.setTolerance(t);
                    rollController.setTolerance(t);
                },
                LevelCommandConstants.PITCH_KP, LevelCommandConstants.PITCH_KI, LevelCommandConstants.PITCH_KD,
                LevelCommandConstants.ROLL_KP,  LevelCommandConstants.ROLL_KI,  LevelCommandConstants.ROLL_KD,
                LevelCommandConstants.TOLERANCE_RAD);

        //5. PID outputs (robot-relative)
        //   Tilt-vector error → velocity corrections:
        //     normalY = +sin(θ_p)*cos(θ_r) is the pitch component of the tilt vector;
        //               driving to zero normalY eliminates the forward/back tilt → vX
        //     normalX =  sin(θ_r)          is the roll component of the tilt vector;
        //               driving to zero normalX eliminates the side-to-side tilt → vY
        //
        //   Using the tilt-vector components (not raw angles) is correct because:
        //     1. The cross-coupling term cos(rollRad) in normalY is captured.
        //     2. Correct sign convention:
        //        - nose-up  (normalY > 0) → vX = Kp*(0-normalY) < 0 → backward ✓
        //        - right-lean(normalX > 0) → vY = Kp*(0-normalX) < 0 → strafe left ✓
        double maxSpeed = LevelCommandConstants.MAX_CORRECTION_MPS.get();

        double vX = Math.clamp(
                pitchController.calculate(normalY, 0.0),
                -maxSpeed, maxSpeed);

        double vY = Math.clamp(
                rollController.calculate(normalX, 0.0),
                -maxSpeed, maxSpeed);

        //6. AdvantageKit logging
        Logger.recordOutput("Level/PitchRad", pitchRad);
        Logger.recordOutput("Level/RollRad", rollRad);
        Logger.recordOutput("Level/NormalVector/X", normalX);
        Logger.recordOutput("Level/NormalVector/Y", normalY);
        Logger.recordOutput("Level/NormalVector/Z", normalZ);
        Logger.recordOutput("Level/TiltMagnitudeRad", tiltMagnitude);
        Logger.recordOutput("Level/TiltMagnitudeDeg", Math.toDegrees(tiltMagnitude));
        // Log the actual error values fed into each PID (tilt-vector components)
        Logger.recordOutput("Level/PitchTiltError", normalY);
        Logger.recordOutput("Level/RollTiltError", normalX);
        Logger.recordOutput("Level/CorrectionVX_MPS", vX);
        Logger.recordOutput("Level/CorrectionVY_MPS", vY);
        Logger.recordOutput("Level/AtSetpoint",
                pitchController.atSetpoint() && rollController.atSetpoint());

        //7. Drive output — robot-relative chassis speeds
        // Robot-relative is correct here: we always want to counteract gravity
        // along the robot's own axes, regardless of field heading.
        drive.runVelocity(new ChassisVelocities(vX, vY, 0.0));
    }

    @Override
    public boolean isFinished() {
        return pitchController.atSetpoint() && rollController.atSetpoint();
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop();
        Logger.recordOutput("Level/Active", false);
        Logger.recordOutput("Level/Interrupted", interrupted);
    }
}
