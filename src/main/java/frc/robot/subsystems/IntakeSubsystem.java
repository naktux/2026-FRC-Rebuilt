package frc.robot.subsystems;



import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.intakeConstants;
import frc.robot.subsystems.SuperStructure.IntakeRollerState;
import frc.robot.subsystems.SuperStructure.IntakeStates;

public class IntakeSubsystem extends SubsystemBase{
    // motors
    private final TalonFX intakePivotMotor;
    private final TalonFX intakeRollerMotor;
    private SuperStructure.IntakeStates currentIntakeState;
    private SuperStructure.IntakeRollerState currenIntakeRollerState;
    
    private boolean isDeployed;


    // sensor
    private final CANcoder intakePivotCANcoder;

    // Control Requests with FOC enabled
    private final VelocityVoltage m_velocityRequest = new VelocityVoltage(0).withEnableFOC(true);
    private final MotionMagicVoltage m_motionMagic = new MotionMagicVoltage(0).withEnableFOC(true);
    private final PositionVoltage m_positionVoltage = new PositionVoltage(0).withEnableFOC(true);

    private final Debouncer m_currentDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);

    // START_POS,HOME,INTAKE_DEPLOYED,INTAKE_ACTIVE,SHOOTING,SHOOTING_INTAKE

    public IntakeSubsystem (){
        currentIntakeState = IntakeStates.START_POS;
        currenIntakeRollerState = IntakeRollerState.INTAKE_OFF;
        intakePivotMotor = new TalonFX(Constants.CANID.intakePivot,Constants.CANivore);
        intakeRollerMotor = new TalonFX(Constants.CANID.intakeRoller,Constants.CANivore);
        intakePivotCANcoder = new CANcoder(Constants.CANID.intakeCANcoder,Constants.CANivore);

        //configure CANcoder
        var cancoderConfig = new CANcoderConfiguration();
        cancoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
        cancoderConfig.MagnetSensor.MagnetOffset = Constants.intakeConstants.CANCoderMagnetOffset;

        intakePivotCANcoder.getConfigurator().apply(cancoderConfig);

        // Intake pivot configuration
        var pivotConfig = new TalonFXConfiguration();
        pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        pivotConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        pivotConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        pivotConfig.CurrentLimits.StatorCurrentLimit = 120;
        pivotConfig.CurrentLimits.SupplyCurrentLimit = 40;
        pivotConfig.CurrentLimits.SupplyCurrentLowerLimit = 40;
        pivotConfig.CurrentLimits.SupplyCurrentLowerTime = 2;
        
        pivotConfig.MotionMagic.MotionMagicCruiseVelocity = 2; 
        pivotConfig.MotionMagic.MotionMagicAcceleration = 3.5; 

        // Gear Ratio: 63:1 = 9/1*48/24*42/12 
        pivotConfig.Feedback.SensorToMechanismRatio = 1;
        pivotConfig.Feedback.RotorToSensorRatio = 63;
        pivotConfig.Feedback.FeedbackRemoteSensorID = intakePivotCANcoder.getDeviceID();
        pivotConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;

        pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 135.0 / 360.0; // degrees
        pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        pivotConfig.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        
        pivotConfig.Slot0.kG = 0;
        pivotConfig.Slot0.kS = 0.25;
        pivotConfig.Slot0.kV = (0.124*63.0); // placeholder, 63 gr 
        pivotConfig.Slot0.kP = 65; // 50, 60 good
        pivotConfig.ClosedLoopGeneral.ContinuousWrap = true;
        // pivotConfig.Slot0.kI = 0;
        // pivotConfig.Slot0.kD = 0.2;
        intakePivotMotor.getConfigurator().apply(pivotConfig);
        
        var intakeRollerConfig = new TalonFXConfiguration();
        intakeRollerConfig.Feedback.SensorToMechanismRatio = (24.0/12.0);
        intakeRollerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        intakeRollerConfig.CurrentLimits.StatorCurrentLimit = 50;
        intakeRollerConfig.CurrentLimits.SupplyCurrentLimit = 30;
        intakeRollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        intakeRollerConfig.Slot0.kS = 0.25; 
        intakeRollerConfig.Slot0.kV = 0.12; 
        intakeRollerConfig.Slot0.kP = 0.11;

        intakeRollerMotor.getConfigurator().apply(intakeRollerConfig);

        isDeployed = false;
    }

    @Override
    public void periodic(){
        SmartDashboard.putNumber("Intake/Current Intake Angle", intakePivotMotor.getPosition().getValueAsDouble()*360);
        SmartDashboard.putNumber("Intake/Intake CANCoder (degree)", intakePivotCANcoder.getPosition().getValueAsDouble()*360);
        SmartDashboard.putString("Intake/Current Intake State", currentIntakeState.toString());
        SmartDashboard.putString("Intake/Current Roller State", currenIntakeRollerState.toString());

    }
    public void setIntakePosition (double targetDegrees){
        targetDegrees = Units.degreesToRotations(targetDegrees);
        intakePivotMotor.setControl(m_motionMagic
        .withPosition(targetDegrees));
    }

    public IntakeStates getState(){
        return this.currentIntakeState;
    }

    public void setRollerVelocity (double rps){
        intakeRollerMotor.setControl(m_velocityRequest.withVelocity(rps));
    }
    
    public void stopRoller (){
        intakeRollerMotor.stopMotor();
    }

    public boolean isDeployed(){
        return isDeployed;
    }

    public double getIntakeAngle(){
        //degree
        return intakePivotMotor.getPosition().getValueAsDouble()*360;
    }

    public Command setRollerState(SuperStructure.IntakeRollerState state){
        this.currenIntakeRollerState = state;
        Command command;
        switch (state) {
            case INTAKE_ACTIVE:
                command = runOnce(() ->{
                    setRollerVelocity(Constants.intakeConstants.intakeRollerRPS);
                });
                break;
            case INTAKE_OFF:
                command = runOnce(()->{
                    setRollerVelocity(0);
                });
                break;
            
            case INTAKE_SLOW:
                command = runOnce(()->{
                    setRollerVelocity(Constants.intakeConstants.intakeRollerShootRPS);
                });
                break;

            case INTAKE_AUTO:
                command = runOnce(()->{
                    setRollerVelocity(Constants.intakeConstants.autoIntakeRollerRPS);
                });
                break;

            case INTAKE_OUTTAKE:
                command = runOnce(()->{
                    setRollerVelocity(Constants.intakeConstants.outtakeRollerRPS);
                });
                break;

            default: //off
                command = runOnce(()->{
                    setRollerVelocity(0);
                });
                break;
        }
        return command;
    }

    public Command getAgitateCommand() {
        return Commands.sequence(
            // Move to shooting angle and wait
            Commands.runOnce(() -> setIntakePosition(Constants.intakeConstants.shootingAngle)),
            Commands.waitSeconds(Constants.intakeConstants.agitateTimer / 2.0),
            
            // Move to deployed angle and wait
            Commands.runOnce(() -> setIntakePosition(Constants.intakeConstants.deployedAngle)),
            Commands.waitSeconds(Constants.intakeConstants.agitateTimer / 2.0)
        ).repeatedly();
    }

    public Command setState (SuperStructure.IntakeStates state){
        currentIntakeState = state;
        Command command;
        switch(state){
            case HOME:
                command = runOnce(()->{
                    setIntakePosition(Constants.intakeConstants.homeAngle);
                    stopRoller();
                    isDeployed = false;
                });
                break;
            case INTAKE_TRAVEL:
                command = runOnce(()->{
                    setIntakePosition(Constants.intakeConstants.travelAngle);
                    stopRoller(); 
                    isDeployed = true;
                    });
                break;

            case INTAKE_DEPLOYED:
                command = runOnce(()->{
                    setIntakePosition(Constants.intakeConstants.deployedAngle);
                    stopRoller(); 
                    isDeployed = true;
                    });
                    break;

            case AGITATING: //do NOT use rn
                command = runOnce(()->{
                    setIntakePosition(Constants.intakeConstants.shootingAngle);
                    });
                break;

            default: // starting position
                command = runOnce(()->{
                    setIntakePosition(Constants.intakeConstants.startingPosAngle);
                    stopRoller(); 
                    });
                break;
        }
        return command;
    }



}