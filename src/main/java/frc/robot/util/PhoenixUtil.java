// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.util;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import org.wpilib.system.Timer;
import java.util.function.Supplier;
import org.ironmaple.simulation.SimulatedArena;

public class PhoenixUtil {
  /** Attempts to run the command until no error is produced. */
  public static void tryUntilOk(int maxAttempts, Supplier<StatusCode> command) {
    for (int i = 0; i < maxAttempts; i++) {
      var error = command.get();
      if (error.isOK()) break;
    }
  }

  public static double[] getSimOdometryTimestamps() {
    final double[] odometryTimestamps = new double[SimulatedArena.getSimulationSubTicksIn1Period()];

    for (int i = 0; i < odometryTimestamps.length; i++) {
      odometryTimestamps[i] =
          Timer.getMonotonicTimestamp() - 0.02 + i * SimulatedArena.getSimulationDt().in(Seconds);
    }

    return odometryTimestamps;
  }

  private static BaseStatusSignal[] rioSignals = new BaseStatusSignal[0];

  public static void registerSignals(BaseStatusSignal... signals) {

    BaseStatusSignal[] newSignals = new BaseStatusSignal[rioSignals.length + signals.length];
    System.arraycopy(rioSignals, 0, newSignals, 0, rioSignals.length);
    System.arraycopy(signals, 0, newSignals, rioSignals.length, signals.length);
    rioSignals = newSignals;
  }
}
