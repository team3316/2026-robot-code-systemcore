package frc.robot.subsystems.hopper;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import frc.robot.constants.HopperConstants;

public class HopperIOTalon implements HopperIO {
    
    private TalonFX rollerMotor;
    private final TalonFXConfiguration rollerConfig;

    public HopperIOTalon() {
        this.rollerMotor = new TalonFX(HopperConstants.floorRollerID);
        this.rollerConfig = new TalonFXConfiguration();

        this.rollerConfig.CurrentLimits.SupplyCurrentLimit = HopperConstants.floorRollerMotorSupplyCurrentLimit;
        this.rollerConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        this.rollerConfig.Slot0.kP = HopperConstants.rollerKP;
        this.rollerConfig.Slot0.kP = HopperConstants.rollerKS;

        this.rollerConfig.Feedback.SensorToMechanismRatio = HopperConstants.floorRollerConversionFactor;

        this.rollerMotor.getConfigurator().apply(rollerConfig);
    }

    @Override
    public void spinRoller(double rps) {
        rollerMotor.setControl(new VelocityTorqueCurrentFOC(rps));
    }
    
    @Override
    public void stop() {
        this.rollerMotor.stopMotor();
    }

    @Override
    public void updateInputs(HopperIOInputs inputs) {
        inputs.rollerStatorCurrent = this.rollerMotor.getStatorCurrent().getValueAsDouble();
        inputs.rollerSupplyCurrent = this.rollerMotor.getSupplyCurrent().getValueAsDouble();
        inputs.rollerVoltage = this.rollerMotor.getMotorVoltage().getValueAsDouble();
        inputs.rollerVelocityRPM = this.rollerMotor.getVelocity().getValueAsDouble()* 60;
    }
}
