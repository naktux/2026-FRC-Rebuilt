package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.RobotContainer.positions;
import frc.robot.subsystems.SuperStructure.ClimbStates;
import frc.robot.subsystems.SuperStructure.IntakeStates;
import frc.robot.subsystems.SuperStructure.ShooterStates;

public class ClimberSubsystem extends SubsystemBase{

    private final TalonFX climberMotor;
    private final MotionMagicVoltage m_motionMagic = new MotionMagicVoltage(0).withEnableFOC(true);
    private final Debouncer m_currentDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
    private boolean isExtended;
    private ClimbStates currentState;



    public ClimberSubsystem(){
        climberMotor = new TalonFX(Constants.CANID.climber,Constants.CANivore);
        currentState = ClimbStates.HOME;
        var climberMotorConfig = new TalonFXConfiguration();
        climberMotorConfig.CurrentLimits.StatorCurrentLimit = 80;
        climberMotorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        climberMotorConfig.CurrentLimits.SupplyCurrentLimit = 60;
        climberMotorConfig.Feedback.SensorToMechanismRatio = 4.0*4.0*(40.0/30.0);
        climberMotorConfig.Slot0.kS = 0.25;
        climberMotorConfig.Slot0.kV = 0.124*4.0*4.0*(40.0/30.0);
        climberMotorConfig.Slot0.kP = 50;
        climberMotorConfig.Slot0.kI = 0;
        climberMotorConfig.Slot0.kD = 0.05;
        climberMotorConfig.MotionMagic.MotionMagicAcceleration = 5;
        climberMotorConfig.MotionMagic.MotionMagicCruiseVelocity = 10;
        climberMotorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive; //figure out which way u wrapped the rope
        climberMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        climberMotor.getConfigurator().apply(climberMotorConfig);

        isExtended = false;
        SmartDashboard.putNumber("Climber Test Pos (rotations)", 0);
        climberMotor.setPosition(0);
        
    }

    public void setPosition(double rotations){
        climberMotor.setControl(m_motionMagic.withPosition(rotations));
    }

    public boolean isExtended(){
        return isExtended;
    }

    public void stopMotor(){
        climberMotor.stopMotor();
    }

     public void driveClimberVoltage(double voltage){
        climberMotor.setVoltage(voltage);
    }

    public void resetClimberEncoder(){
        climberMotor.setPosition(0);
    }

    @Override
    public void periodic(){
        SmartDashboard.putNumber("climberRotations", climberMotor.getPosition().getValueAsDouble());
        SmartDashboard.putString("current Climb State", currentState.toString());
        if ((m_currentDebouncer.calculate(climberMotor.getStatorCurrent().getValueAsDouble() > 20)&& climberMotor.getVelocity().getValueAsDouble() < 1)&& currentState == ClimbStates.REZERO){
            driveClimberVoltage(0);
            resetClimberEncoder();
            System.out.println("Climber rezeroed");
        }
    }

    public Command setState(SuperStructure.ClimbStates states){
        this.currentState = states;
        Command command = null;
        switch (states){
            case EXTENDED:
            command = run (()-> {
                setPosition(-3.6);
                isExtended = true;
            });
            break;

            case RETRACTED:
            command = run(()->{
                setPosition(-0.1);
                isExtended = false;
            });
            break;

            case REZERO:
            command = runOnce(()->{
                m_currentDebouncer.calculate(false);
                driveClimberVoltage(2);
                System.out.println("Climber rezeroing...");
            });
            isExtended = false;
            break;

            case TEST:
            command = run(() -> {
                Double testPos = SmartDashboard.getNumber("Climber Test Pos (rotations)", 0.2);
                setPosition(testPos);
                System.out.println("Climber position set to: " + testPos);
            });
            break;

            default://sarting config
            command = run(()->{
                setPosition(0.2);
                stopMotor();
            });
        }
        return command;

    }


    
}
