// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.constants;

import frc.robot.util.LoggedTunableNumber;

/**
 * Tunable constants for {@link frc.robot.commands.LevelRobotCommand}.
 *
 * <p>All values are exposed as {@link LoggedTunableNumber} so they can be live-tuned from the
 * dashboard (AdvantageScope / Elastic) without redeploying code.
 */
public final class LevelCommandConstants {

    private LevelCommandConstants() {}

    // ── Pitch axis PID gains (controls robot-relative vX: forward / back) ────────
    /** Proportional gain for pitch correction. */
    public static final LoggedTunableNumber PITCH_KP =
            new LoggedTunableNumber("Level/PitchKP", 5);

    /** Integral gain for pitch correction. */
    public static final LoggedTunableNumber PITCH_KI =
            new LoggedTunableNumber("Level/PitchKI", 0.0);

    /** Derivative gain for pitch correction. */
    public static final LoggedTunableNumber PITCH_KD =
            new LoggedTunableNumber("Level/PitchKD", 0.08);

    // ── Roll axis PID gains (controls robot-relative vY: strafe left / right) ────
    /** Proportional gain for roll correction. */
    public static final LoggedTunableNumber ROLL_KP =
            new LoggedTunableNumber("Level/RollKP", 5);

    /** Integral gain for roll correction. */
    public static final LoggedTunableNumber ROLL_KI =
            new LoggedTunableNumber("Level/RollKI", 0.0);

    /** Derivative gain for roll correction. */
    public static final LoggedTunableNumber ROLL_KD =
            new LoggedTunableNumber("Level/RollKD", 0.08);

    // ── Safety / completion thresholds ───────────────────────────────────────────

    /**
     * Maximum translational correction speed in metres per second.
     *
     * <p>Clamping the PID output prevents unsafe speeds on steep ramps.
     */
    public static final LoggedTunableNumber MAX_CORRECTION_MPS =
            new LoggedTunableNumber("Level/MaxCorrectionMPS", 3);

    /**
     * Tilt magnitude (radians) below which the robot is considered level and shooting is
     * permitted.
     *
     * <p>1.5° ≈ 0.0262 rad — a practical tolerance for typical FRC field surfaces.
     */
    public static final LoggedTunableNumber TOLERANCE_RAD =
            new LoggedTunableNumber("Level/ToleranceRad", Math.toRadians(1.5));
}
