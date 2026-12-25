package frc.robot.constants;

import frc.robot.util.LoggedTunableNumber;

public class HopperConstants {
  public static final LoggedTunableNumber hopperVelocityRPS = new LoggedTunableNumber("Hopper/VelocityRPS", 77);
  public static final LoggedTunableNumber hopperEjectVelocityRPS = new LoggedTunableNumber("Hopper/EjectRPS", -30);

  public static final double rollerKP = 20.67;
  public static final double rollerKS = 10;

  public static final int floorRollerID = 11;

  public static final double floorRollerConversionFactor = 16.0 / 12.0;

  public static final double floorRollerMotorSupplyCurrentLimit = 40.0;
}
