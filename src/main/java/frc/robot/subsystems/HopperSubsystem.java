package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class HopperSubsystem extends SubsystemBase{

    private final TalonFX HopperMotor;
    private final VelocityVoltage m_velocityRequest = new VelocityVoltage(0).withEnableFOC(true);


    public HopperSubsystem(){
        HopperMotor = new TalonFX(Constants.CANID.hopperRoller, Constants.CANivore);
        var config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.Feedback.SensorToMechanismRatio = (24.0/14.0);
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 30;
        config.CurrentLimits.StatorCurrentLimit = 50;
        config.Slot0.kS = 0.25; 
        config.Slot0.kV = 0.12; 
        config.Slot0.kP = 0.11;
        
        HopperMotor.getConfigurator().apply(config);
    }

    public void setRollerRPS(double rps){
        rps = Units.degreesToRotations(rps);
        HopperMotor.setControl(m_velocityRequest.withVelocity(rps));
    }

    public void stopRoller(){
        HopperMotor.stopMotor();
    }

    public Command setState(SuperStructure.HopperStates state){
        Command command;
        switch (state) {
            case FEED:
                command = runOnce(()->{
                    setRollerRPS(45);
                });
            break;

            case OFF:
                command = runOnce(()->{
                    setRollerRPS(0);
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
