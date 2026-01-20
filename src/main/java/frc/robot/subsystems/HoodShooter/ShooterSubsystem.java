package frc.robot.subsystems.HoodShooter;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.StrictFollower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.subsystems.SuperStructure;
import frc.robot.subsystems.SuperStructure.SuperstructureState;

public class ShooterSubsystem extends SubsystemBase {
    // Shooter Motors
    private final TalonFX shooterLeftMotor;
    private final TalonFX shooterCenterMotor;
    private final TalonFX shooterRightMotor;
    private final TalonFX backspinMotor;

    // Logic Motors
    private final TalonFX feederMotor;
    private final TalonFX hoodPivotMotor;
    

    // Control Requests with FOC enabled
    private final VelocityVoltage m_velocityRequest = new VelocityVoltage(0).withEnableFOC(true);
    private final MotionMagicVoltage m_positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);

    private SuperStructure.SuperstructureState curentState;

    public ShooterSubsystem() {
        shooterLeftMotor = new TalonFX(Constants.CANID.shooterLeft);
        shooterCenterMotor = new TalonFX(Constants.CANID.shooterMiddle);
        shooterRightMotor = new TalonFX(Constants.CANID.shooterRight);
        backspinMotor = new TalonFX(Constants.CANID.shooterBackSpin);
        feederMotor = new TalonFX(Constants.CANID.shooterFeed);
        hoodPivotMotor = new TalonFX(Constants.CANID.shooterHoodPivot);

        /* --- Global Configuration --- */
        var commonConfig = new TalonFXConfiguration();
        commonConfig.CurrentLimits.StatorCurrentLimit = 60;
        commonConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        commonConfig.CurrentLimits.SupplyCurrentLimit = 40;

        /* --- Shooter & Backspin Config (Velocity) --- */
        var shooterSlot0 = commonConfig.Slot0;
        shooterSlot0.kS = 0.25; 
        shooterSlot0.kV = 0.12; 
        shooterSlot0.kP = 0.11; 

        shooterLeftMotor.getConfigurator().apply(commonConfig);
        backspinMotor.getConfigurator().apply(commonConfig);
        backspinMotor.getConfigurator().apply(new TalonFXConfiguration().withMotorOutput(new MotorOutputConfigs().withInverted(InvertedValue.Clockwise_Positive)));

        // Setup Followers
        shooterCenterMotor.setControl(new StrictFollower(shooterLeftMotor.getDeviceID()));
        shooterRightMotor.setControl(new StrictFollower(shooterLeftMotor.getDeviceID()));

        shooterLeftMotor.getConfigurator().apply(new TalonFXConfiguration().withMotorOutput(new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive)));
        shooterCenterMotor.getConfigurator().apply(new TalonFXConfiguration().withMotorOutput(new MotorOutputConfigs().withInverted(InvertedValue.Clockwise_Positive)));
        shooterRightMotor.getConfigurator().apply(new TalonFXConfiguration().withMotorOutput(new MotorOutputConfigs().withInverted(InvertedValue.Clockwise_Positive)));

        /* --- Hood Pivot Config (Position) --- */
        var pivotConfig = new TalonFXConfiguration();
        pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        
        // Motion Magic Profile for smooth movement
        var pivotMagic = pivotConfig.MotionMagic;
        pivotMagic.MotionMagicCruiseVelocity = 50; // Rotations per second
        pivotMagic.MotionMagicAcceleration = 100; // Rotations per second^2
        pivotConfig.Feedback.SensorToMechanismRatio = (48/12*160/10);
        pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 0.0;
        pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 45/360;
        pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        pivotConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        
        var pivotSlot0 = pivotConfig.Slot0;
        pivotSlot0.kP = 12.0; // Higher P for position control
        pivotSlot0.kS = 0.2;  // Overcome gravity/friction
        pivotSlot0.kV = 0.12; 

        hoodPivotMotor.getConfigurator().apply(pivotConfig);

        /* --- Feeder Config --- */
        feederMotor.getConfigurator().apply(commonConfig);
        feederMotor.getConfigurator().apply(new TalonFXConfiguration().withMotorOutput(new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive)));
    }

    /**
     * Set Shooter Speed
     * @param mainRPS The speed of the main 3-motor flywheel
     * @param backspinRPS The speed of the backspin roller
     */
    public void setShooterSpeeds(double mainRPS, double backspinRPS) {
        shooterLeftMotor.setControl(m_velocityRequest.withVelocity(mainRPS));
        backspinMotor.setControl(m_velocityRequest.withVelocity(backspinRPS));
    }

    /**
     * Set Hood Position
     * @param rotations Target position in rotations
     */
    public void setHoodPosition(double rotations) {
        hoodPivotMotor.setControl(m_positionRequest.withPosition(rotations));
    }

    public void setFeederVelocity(double rps) {
        feederMotor.setControl(m_velocityRequest.withVelocity(rps));
    }

    public void stopFeeder(){
        feederMotor.setControl(m_velocityRequest.withVelocity(0));
    }

    public void stopShooter(){
        shooterLeftMotor.setControl(m_velocityRequest.withVelocity(0));
    }

    public void stopAll() {
        shooterLeftMotor.stopMotor();
        backspinMotor.stopMotor();
        feederMotor.stopMotor();
        hoodPivotMotor.stopMotor();
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Shooter Vel RPM", shooterLeftMotor.getVelocity().getValueAsDouble());
        SmartDashboard.putNumber("Hood Angle (degrees)", hoodPivotMotor.getPosition().getValueAsDouble()*360);
        super.periodic();
    }

    public Command setState(SuperStructure.SuperstructureState state){
        Command command;
        switch (state){
            case AIMING:
                command = run(()->{
                    var params = ShotCalculator.getInstance().getParameters();
                    setHoodPosition(params.hoodAngle());
                    setShooterSpeeds(params.flywheelSpeed(), params.flywheelSpeed());
                    stopFeeder();
                });
                break;

            case TEST:
                command = run(()-> {
                    double testRPS = SmartDashboard.getNumber("Input RPM", 0);
                    double testAngle = SmartDashboard.getNumber("Input Pivot Angle", 10);
                    Boolean runFeeder = SmartDashboard.getBoolean("activate feeder?", false);
                    setHoodPosition(testAngle);
                    setShooterSpeeds(testRPS, testRPS);
                    setFeederVelocity((runFeeder) ? 0 : 3000);
                    
                });
                break;

            case SHOOTING:
                break;

            case SHOOTING_INTAKE:
                break;

            default: //home
                break;
        };
        return command;
   }
}