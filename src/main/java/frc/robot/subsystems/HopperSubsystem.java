package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Volt;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class HopperSubsystem extends SubsystemBase{

    private final TalonFX HopperMotor;
    private final VoltageOut VoltageRequest = new VoltageOut(0).withEnableFOC(false);


    public HopperSubsystem(){
        HopperMotor = new TalonFX(Constants.CANID.hopperRoller, Constants.CANivore);
        var config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.Feedback.SensorToMechanismRatio = (24.0/14.0);
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 60;       
        config.CurrentLimits.StatorCurrentLimit = 120;
        config.CurrentLimits.SupplyCurrentLowerTime = 2;
        config.CurrentLimits.SupplyCurrentLowerLimit = 40;
        config.Slot0.kS = 0.25; 
        config.Slot0.kV = 0.12; 
        config.Slot0.kP = 0.11;
        
        HopperMotor.getConfigurator().apply(config);
    }

    public void enableHopper(){
        HopperMotor.setVoltage(-12);
        HopperMotor.setControl(VoltageRequest.withOutput(12));
    }

    public void stopRoller(){
        HopperMotor.setControl(VoltageRequest.withOutput(0));
    }

    public Command setState(SuperStructure.HopperStates state){
        Command command;
        switch (state) {
            case FEED:
                command = runOnce(()->{
                    enableHopper();
                });
            break;

            case OFF:
                command = runOnce(()->{
                    enableHopper();
                });
        
            default:
                command = runOnce(()->{
                    stopRoller();
                });
                break;
        }
        return command;
    }

    
}
