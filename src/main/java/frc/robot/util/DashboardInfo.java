package frc.robot.util;

import java.util.Optional;

import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Alliance;
import frc.robot.util.Elastic.Notification;
import frc.robot.util.Elastic.NotificationLevel;

public class DashboardInfo {

    public static boolean isHubActive() {
      Optional<Alliance> alliance = MatchState.getAlliance();
      // If we have no alliance, we cannot be enabled, therefore no hub.
      if (alliance.isEmpty()) {
        return false;
      }
      // Hub is always enabled in autonomous.
      if (RobotState.isAutonomousEnabled()) {
        return true;
      }
      // At this point, if we're not teleop enabled, there is no hub.
      if (!RobotState.isTeleopEnabled()) {
        return false;
      }

      // We're teleop enabled, compute.
      double matchTime = MatchState.getMatchTime();
      String gameData = MatchState.getGameData();
      // If we have no game data, we cannot compute, assume hub is active, as its likely early in teleop.
      if (gameData.isEmpty()) {
        return true;
      }
      boolean redInactiveFirst = false;
      switch (gameData.charAt(0)) {
        case 'R' -> redInactiveFirst = true;
        case 'B' -> redInactiveFirst = false;
        default -> {
          // If we have invalid game data, assume hub is active.
          return true;
        }
      }

      // Shift was is active for blue if red won auto, or red if blue won auto.
      boolean shift1Active = switch (alliance.get()) {
        case Red -> !redInactiveFirst;
        case Blue -> redInactiveFirst;
      };

      if (matchTime > 130) {
        // Transition shift, hub is active.
        return true;
      } else if (matchTime > 105) {
        // Shift 1
        return shift1Active;
      } else if (matchTime > 80) {
        // Shift 2
        return !shift1Active;
      } else if (matchTime > 55) {
        // Shift 3
        return shift1Active;
      } else if (matchTime > 30) {
        // Shift 4
        return !shift1Active;
      } else {
        // End game, hub always active.
        return true;
      }
    }

    /**
     * Returns a human-readable name for the current match shift.
     */
    public static String getCurrentShiftName() {
        double matchTime = MatchState.getMatchTime();
        if (matchTime > 130) return "Transition Shift";
        if (matchTime > 105) return "Shift One";
        if (matchTime > 80) return "Shift Two";
        if (matchTime > 55) return "Shift Three";
        if (matchTime > 30) return "Shift Four";
        return "End Game";
    }

    /**
     * Returns true if our alliance won the autonomous period.
     */
    public static boolean didWeWinAuto() {
        Optional<Alliance> alliance = MatchState.getAlliance();
        if (alliance.isEmpty()) {
            return false;
        }

        String gameData = MatchState.getGameData();
        if (gameData.isEmpty()) {
            return false;
        }

        char winner = gameData.charAt(0);
        return switch (alliance.get()) {
            case Red -> winner == 'R';
            case Blue -> winner == 'B';
        };
    }

    /**
     * Publishes the current shift time and whether it is our alliance's shift to NetworkTables.
     * Shift colors: Green if ours, Gray if opponent's.
     */
    public static void updateShiftTimer() {
        double matchTime = MatchState.getMatchTime();
        boolean isHubActive = isHubActive();
        boolean wonAuto = didWeWinAuto();
        double shiftRemaining = 0;
        String shiftName = getCurrentShiftName();

        // Determine remaining time in current shift
        if (matchTime > 130) {
            shiftRemaining = matchTime - 130; // Transition shift (20s)
        } else if (matchTime > 105) {
            shiftRemaining = matchTime - 105; // Shift 1 (25s)
        } else if (matchTime > 80) {
            shiftRemaining = matchTime - 80;  // Shift 2 (25s)
        } else if (matchTime > 55) {
            shiftRemaining = matchTime - 55;  // Shift 3 (25s)
        } else if (matchTime > 30) {
            shiftRemaining = matchTime - 30;  // Shift 4 (25s)
        } else {
            shiftRemaining = matchTime;       // End game
        }

        org.wpilib.smartdashboard.Telemetry.log("Dashboard/ShiftTimeRemaining", Math.max(0, shiftRemaining));
        org.wpilib.smartdashboard.Telemetry.log("Dashboard/IsOurShiftActive", isHubActive);
        org.wpilib.smartdashboard.Telemetry.log("Dashboard/CurrentShiftStatus", shiftName);
        org.wpilib.smartdashboard.Telemetry.log("Dashboard/DidWeWinAuto", wonAuto);
    }
}

