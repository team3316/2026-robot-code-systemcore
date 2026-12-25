package frc.robot.subsystems.hopper;

import frc.robot.constants.HopperConstants;
import frc.robot.motors.DBugSparkMax;

public class HopperIOSpark implements HopperIO {
    private DBugSparkMax rollerMotor;

    public HopperIOSpark() {
        try {
            this.rollerMotor = DBugSparkMax.create(HopperConstants.floorRollerID, 40);
        } catch (Exception e) {
            this.rollerMotor = null;
            e.printStackTrace();
        }
    }


    @Override
    public void spinRoller(double volts) {
        if (rollerMotor != null)
            this.rollerMotor.setVoltage(volts);
    }

    @Override
    public void stop() {
        if (rollerMotor != null)
            this.rollerMotor.stopMotor();
    }

    @Override
    public void updateInputs(HopperIOInputs inputs) {
        if (rollerMotor != null) {
            inputs.rollerStatorCurrent = this.rollerMotor.getOutputCurrent();
            inputs.rollerVoltage = this.rollerMotor.getAppliedOutput() * rollerMotor.getBusVoltage();
            inputs.rollerVelocityRPM = this.rollerMotor.getVelocity();
        }
    }

}