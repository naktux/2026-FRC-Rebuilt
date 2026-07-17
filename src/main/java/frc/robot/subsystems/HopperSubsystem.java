package frc.robot.subsystems;

import java.lang.Thread.State;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.subsystems.SuperStructure.HopperStates;

public class HopperSubsystem extends SubsystemBase{

    private final TalonFX HopperMotor;
    private final VelocityVoltage m_velocityRequest = new VelocityVoltage(0).withEnableFOC(true);
    private HopperStates hopperStates;


    public HopperSubsystem(){
        hopperStates = HopperStates.OFF;
        HopperMotor = new TalonFX(Constants.CANID.hopperRoller, Constants.CANivore);
        var config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.Feedback.SensorToMechanismRatio = (24.0/14.0);
        config.CurrentLimits.SupplyCurrentLimit = Constants.CurrentLimits.HopperSupply;
        config.CurrentLimits.StatorCurrentLimit = Constants.CurrentLimits.HopperStator;
        config.CurrentLimits.SupplyCurrentLowerTime = 2;
        config.CurrentLimits.SupplyCurrentLowerLimit = 40;
        config.Slot0.kS = 0.25; 
        config.Slot0.kV = 0.12; 
        config.Slot0.kP = 0.11;
        config.Voltage.PeakReverseVoltage = -65;
        
        HopperMotor.getConfigurator().apply(config);
    }

    public void enableHopper(){
        HopperMotor.setControl(m_velocityRequest.withVelocity(10));
    }

    public void reverseHopper(){
        HopperMotor.setControl(m_velocityRequest.withVelocity(-20));
        
    }

    public void stopRoller(){
        HopperMotor.setControl(m_velocityRequest.withVelocity(0));
    }

    @Override
    public void periodic() {
        SmartDashboard.putString("Hopper State", hopperStates.toString());
    }

    public Command setState(SuperStructure.HopperStates state){
        this.hopperStates = state;
        Command command;
        switch (state) {
            case FEED:
                command = run(()->{
                    enableHopper();
                });
            break;

            case OUTTAKE:
                command = run(()->{
                    reverseHopper();
                });
            break;

            case OFF:
                command = run(()->{
                    enableHopper();
                });
        
            default:
                command = run(()->{
                    stopRoller();
                });
                break;
        }
        return command;
    }

    
}
