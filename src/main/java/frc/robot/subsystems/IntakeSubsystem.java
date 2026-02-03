package frc.robot.subsystems;

import org.opencv.features2d.FlannBasedMatcher;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.wpilibj.Timer;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;

public class IntakeSubsystem {
    // motors
    private final TalonFX intakePivotMotor;
    private final TalonFX intakeRollerMotor;

    // sensor
    private final CANcoder intakePivotCANcoder;

    // Control Requests with FOC enabled
    private final VelocityVoltage m_velocityRequest = new VelocityVoltage(0).withEnableFOC(true);
    private final MotionMagicVoltage m_motionMagic = new MotionMagicVoltage(0).withEnableFOC(true);
    private final PositionVoltage m_positionVoltage = new PositionVoltage(0).withEnableFOC(true);
    private final double MOTION_MAGIC_THRESHOLD = 0.2;

    private final Debouncer m_currentDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);

    // START_POS,HOME,INTAKE_DEPLOYED,INTAKE_ACTIVE,SHOOTING,SHOOTING_INTAKE

    public IntakeSubsystem (){
        intakePivotMotor = new TalonFX(Constants.CANID.intakePivot,Constants.CANivore);
        intakeRollerMotor = new TalonFX(Constants.CANID.intakeRoller,Constants.CANivore);
        intakePivotCANcoder = new CANcoder(Constants.CANID.intakeCANcoder,Constants.CANivore);

        //configure CANcoder
        var cancoderConfig = new CANcoderConfiguration();
        cancoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
        // cancoderConfig.MagnetSensor.AbsoluteSensorRange = AbsoluteSensorRangeValu

        intakePivotCANcoder.getConfigurator().apply(cancoderConfig);

        // Intake pivot configuration
        var pivotConfig = new TalonFXConfiguration();
        pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        pivotConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        
        pivotConfig.MotionMagic.MotionMagicCruiseVelocity = 50; //placeholder
        pivotConfig.MotionMagic.MotionMagicAcceleration = 100; //placeholder

        // Gear Ratio: 63:1 = 9/1*48/24*42/12 
        pivotConfig.Feedback.SensorToMechanismRatio = 63;
        pivotConfig.Feedback.FeedbackRemoteSensorID = intakePivotCANcoder.getDeviceID();
        pivotConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;

        pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 80.0 / 360.0; // degrees
        pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 0.0; // 0 degrees
        pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        
        pivotConfig.Slot0.kS = 0.25; 
        pivotConfig.Slot0.kV = (0.12*63); // placeholder, 63 gr 
        pivotConfig.Slot0.kP = 20; // mkae big
        pivotConfig.Slot0.kI = 0;
        pivotConfig.Slot0.kD = 0.2;

        intakePivotMotor.getConfigurator().apply(pivotConfig);
    }

    public void setIntakePosition (double targetRotations){
        targetRotations = Units.degreesToRotations(targetRotations);
        double currentPosition = intakePivotMotor.getPosition().getValueAsDouble();
        double error = Math.abs(targetRotations-currentPosition);
        
        if (error > MOTION_MAGIC_THRESHOLD) {
            // USE MOTION MAGIC for large travel to prevent mechanical jar
            intakePivotMotor.setControl(m_motionMagic
                .withPosition(targetRotations));
        } else {
            // USE POSITION VOLTAGE for small, high-frequency tracking elinating trailing lag
            intakePivotMotor.setControl(m_positionVoltage
                .withPosition(targetRotations)); 
        }
    }

    public void setRollerVelocity (double rps){
        intakeRollerMotor.setControl(m_velocityRequest.withVelocity(rps));
    }
    
    public void stopRoller (){
        intakeRollerMotor.stopMotor();
    }

    public Command setState (SuperStructure.IntakeStates state){
        Command command;
        switch(state){
            case INTAKE_DEPLOYED:
                command = runOnce(()->{
                    setIntakePosition(70);
                    stopRoller(); 
                    });
                break;

            case INTAKE_ACTIVE: //driving + intaking (no shooting, center field/aiming)
                command = runOnce(()->{
                    setIntakePosition(70);
                    setRollerVelocity(30); 
                    });
                break;

            case SHOOTING: // shooting sans intaking, shaking pivot
                command = runOnce(()->{
                    setIntakePosition(70);
                    stopRoller(); 
                    });
                break;

            case SHOOTING_INTAKE: // what the flippy is this supposed ot look like
                // shooting while intaking
                command = runOnce(()->{
                    setIntakePosition(70);
                    setRollerVelocity(30); 
                    });
                break;

            default: // starting position
                command = runOnce(()->{
                    setIntakePosition(70);
                    stopRoller(); 
                    });
                break;
        }
        return command;
    }



}
