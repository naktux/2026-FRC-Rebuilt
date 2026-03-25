package frc.robot.subsystems.HoodShooter;

import static edu.wpi.first.units.Units.Rotation;

import java.util.function.BooleanSupplier;
import java.util.stream.IntStream;

import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.StrictFollower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.CAN;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.Tracer;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants;
import frc.robot.Constants.shooterConstants;
import frc.robot.subsystems.SuperStructure;
import frc.robot.subsystems.SuperStructure.ShooterStates;


    public class ShooterSubsystem extends SubsystemBase {
        private ShooterStates currentState;
        private double inputRPS;
        private double inputHoodAngle;
        private boolean enableFeeder;
            // Shooter Motors
        private final TalonFX shooterLeftMotor;
        private final TalonFX shooterCenterMotor;
        private final TalonFX shooterRightMotor;
        private final TalonFX shooterLeftMotorTwo;
        private final TalonFX shooterRightMotorTwo;


        // Logic Motors
        private final TalonFX feederMotor;
        private final TalonFX feederMotorTwo;
        private final TalonFX hoodPivotMotor;
        
        //sensors
        private final CANrange leftCANrange;
        private final CANrange rightCANrange;

        // Control Requests with FOC enabled
        private final VelocityVoltage m_velocityRequest = new VelocityVoltage(0).withEnableFOC(true);

        private final MotionMagicVoltage m_motionMagic = new MotionMagicVoltage(0).withEnableFOC(true);
        private final PositionVoltage m_positionVoltage = new PositionVoltage(0).withEnableFOC(true);

        private final Debouncer m_currentDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising);
        private final Debouncer m_detectionDebouncer = new Debouncer(0.1, Debouncer.DebounceType.kRising); // 100ms debounce

        private final Tracer tracer = new Tracer();


        public ShooterSubsystem() {
            currentState = ShooterStates.HOME;
            inputRPS = 0;
            inputHoodAngle = 2;
            enableFeeder = false;
            SmartDashboard.putNumber("Shooter Inputs/Input RPS", inputRPS);
            SmartDashboard.putNumber("Shooter Inputs/Input Hood Angle", inputHoodAngle);
            SmartDashboard.putBoolean("Shooter Inputs/Enable Feeder", enableFeeder);
            shooterLeftMotor = new TalonFX(Constants.CANID.shooterLeft,Constants.CANivore);
            shooterCenterMotor = new TalonFX(Constants.CANID.shooterMiddle,Constants.CANivore);
            shooterRightMotor = new TalonFX(Constants.CANID.shooterRight,Constants.CANivore);
            feederMotor = new TalonFX(Constants.CANID.shooterFeed,Constants.CANivore);
            feederMotorTwo = new TalonFX(Constants.CANID.shooterFeed2,Constants.CANivore);
            hoodPivotMotor = new TalonFX(Constants.CANID.shooterHoodPivot,Constants.CANivore);
            leftCANrange = new CANrange(Constants.CANID.leftCANrange,Constants.CANivore);
            rightCANrange = new CANrange(Constants.CANID.rightCANrange,Constants.CANivore);
            shooterLeftMotorTwo = new TalonFX(Constants.CANID.shooterLeft2, Constants.CANivore);
            shooterRightMotorTwo = new TalonFX(Constants.CANID.shooterRight2, Constants.CANivore);
            


            /* --- Flywheel Configuration (Left, Center, Right, Backspin) --- */
            var flywheelConfig = new TalonFXConfiguration();
            flywheelConfig.CurrentLimits.StatorCurrentLimit = Constants.CurrentLimits.flywheelStator;
            flywheelConfig.CurrentLimits.SupplyCurrentLimit = Constants.CurrentLimits.flywheelSupply;
            flywheelConfig.Voltage.PeakReverseVoltage = 0;
            // PID for Velocity
            flywheelConfig.Slot0.kS = 0.25; 
            flywheelConfig.Slot0.kV = 0.12; 
            flywheelConfig.Slot0.kP = 0.5; //0.11, 0.2
            flywheelConfig.Slot0.kD = 0;
            flywheelConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

            // Apply to Left (Leader)
            flywheelConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
            
            shooterLeftMotor.getConfigurator().apply(flywheelConfig);
            shooterLeftMotorTwo.getConfigurator().apply(flywheelConfig);
            shooterLeftMotorTwo.setControl(new Follower(shooterRightMotor.getDeviceID(), MotorAlignmentValue.Aligned));
            
            // Apply to Backspin (Independent but similar)
            flywheelConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
            shooterRightMotor.getConfigurator().apply(flywheelConfig);
            shooterRightMotorTwo.getConfigurator().apply(flywheelConfig);
            shooterRightMotorTwo.setControl(new Follower(shooterLeftMotor.getDeviceID(), MotorAlignmentValue.Aligned));

            shooterLeftMotor.getVelocity().setUpdateFrequency(50);
            shooterRightMotor.getVelocity().setUpdateFrequency(50);
            shooterLeftMotorTwo.getVelocity().setUpdateFrequency(50);
            shooterRightMotorTwo.getVelocity().setUpdateFrequency(50);

            // Configure Followers: Using the boolean parameter to oppose leader direction
  

            /* --- Hood Pivot Config (Position) --- */
            var pivotConfig = new TalonFXConfiguration();
            pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
            pivotConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

            pivotConfig.CurrentLimits.StatorCurrentLimit = Constants.CurrentLimits.hoodStator;
            pivotConfig.CurrentLimits.SupplyCurrentLimit = Constants.CurrentLimits.hoodSupply;
            
            pivotConfig.MotionMagic.MotionMagicCruiseVelocity = 1; 
            pivotConfig.MotionMagic.MotionMagicAcceleration = 3; 

            // Gear Ratio: (48/12) * (160/10) = 4 * 16 = 64:1
            pivotConfig.Feedback.SensorToMechanismRatio = ((48.0 / 12.0) * (160.0 / 10.0));

            pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 45.0 / 360.0; // 45 degrees
            pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
            pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 0.0; // 0 degrees
            pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
            
            pivotConfig.Slot0.kS = 0.25; 
            pivotConfig.Slot0.kV = (0.124*64.0); //64:1 ratio and 0.12 kV  
            pivotConfig.Slot0.kP = 350; 
            pivotConfig.Slot0.kI = 0;
            pivotConfig.Slot0.kD = 0.35;

            hoodPivotMotor.getConfigurator().apply(pivotConfig);
            hoodPivotMotor.setPosition(0);
            hoodPivotMotor.getPosition().setUpdateFrequency(50);
            hoodPivotMotor.getStatorCurrent().setUpdateFrequency(50);
            hoodPivotMotor.getVelocity().setUpdateFrequency(50);


            /* --- Feeder Config --- */
            var feederConfig = new TalonFXConfiguration();
            feederConfig.CurrentLimits.StatorCurrentLimit = Constants.CurrentLimits.feedStator;
            feederConfig.CurrentLimits.SupplyCurrentLimit = Constants.CurrentLimits.feedSupplyUpper;
            feederConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
            feederConfig.CurrentLimits.SupplyCurrentLowerTime = 1;
            feederConfig.CurrentLimits.SupplyCurrentLowerLimit = Constants.CurrentLimits.feedSupplyLower;
            feederConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
            feederConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
            feederConfig.Slot0.kS = 0.25; 
            feederConfig.Slot0.kV = 0.12; 
            feederConfig.Slot0.kP = 0.11;
            feederConfig.Feedback.SensorToMechanismRatio = (20.0/14.0);
            
            feederMotor.getConfigurator().apply(feederConfig);

            // reverse to feederMotorTwo
            feederConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
            feederMotorTwo.getConfigurator().apply(feederConfig);
            feederMotorTwo.setControl(new Follower(feederMotor.getDeviceID(), MotorAlignmentValue.Aligned));
            
            feederMotor.getVelocity().setUpdateFrequency(50);
            feederMotorTwo.getVelocity().setUpdateFrequency(50);

            CANrangeConfiguration CANrangeConfig = new CANrangeConfiguration();
            CANrangeConfig.ProximityParams.ProximityThreshold = Constants.shooterConstants.CANRangeProximity;
            CANrangeConfig.ToFParams.UpdateFrequency = 50; 
            leftCANrange.getConfigurator().apply(CANrangeConfig);
            leftCANrange.getIsDetected().setUpdateFrequency(50);
            rightCANrange.getConfigurator().apply(CANrangeConfig);
            rightCANrange.getIsDetected().setUpdateFrequency(50);
        }

        /**
         * Set Shooter Speed
         * @param mainRPS The speed of the main 3-motor flywheel
         * @param backspinRPS The speed of the backspin roller
         */
        public void setShooterSpeeds(double mainRPS) {
            shooterLeftMotor.setControl(m_velocityRequest.withVelocity(mainRPS));
            if (Constants.is11270){
                shooterCenterMotor.setControl(m_velocityRequest.withVelocity(mainRPS));
            }
            shooterRightMotor.setControl(m_velocityRequest.withVelocity(mainRPS));
            
        }

        /**
         * Set Hood Position
         * @param rotations Target position in degrees
         */
        public void setHoodPosition(double targetDegrees) {
            targetDegrees = Units.degreesToRotations(targetDegrees);
            hoodPivotMotor.setControl(m_motionMagic.withPosition(targetDegrees));
        }

        public void driveHoodVoltage(double voltage){
            hoodPivotMotor.setVoltage(voltage);
        }

        public void resetHoodEncoder(){
            hoodPivotMotor.setPosition(0);
        }

        public void setFeederVelocity(double rps) {
            feederMotor.setControl(m_velocityRequest.withVelocity(rps));
            feederMotorTwo.setControl(m_velocityRequest.withVelocity(rps));
        }

        public void stopFeeder(){
            feederMotor.setControl(m_velocityRequest.withVelocity(0));
            feederMotorTwo.setControl(m_velocityRequest.withVelocity(0));
        }

        public void stopShooter(){
            shooterLeftMotor.stopMotor();
            if (Constants.is11270){
                shooterCenterMotor.stopMotor();
            }
            shooterRightMotor.stopMotor();
            
        }

        public void stopAll() {
            shooterLeftMotor.stopMotor();
            if (Constants.is11270){
                shooterCenterMotor.stopMotor();

            }
            shooterRightMotor.stopMotor();
            feederMotor.stopMotor();
            feederMotorTwo.stopMotor();
            hoodPivotMotor.stopMotor();
           
        }

        public double getTimeSinceLastDetected() {
            return Timer.getFPGATimestamp() - m_lastDetectedTime;
        }

        public void setSoftLimits(boolean active){
            var limitConfigs = new SoftwareLimitSwitchConfigs();
            limitConfigs.ForwardSoftLimitEnable = active;
            limitConfigs.ReverseSoftLimitEnable = false;
            hoodPivotMotor.getConfigurator().apply(limitConfigs);     
            hoodPivotMotor.getConfigurator().apply(limitConfigs);     
        }

        public ShooterStates getState(){
            return this.currentState;
        }


        private double m_lastDetectedTime = Timer.getFPGATimestamp();

        @Override
        public void periodic() {
            // tracer.clearEpochs(); 

            SmartDashboard.putNumber("Shooter/Shooter RPS", shooterLeftMotor.getVelocity().getValueAsDouble());
            SmartDashboard.putNumber("Shooter/Hood Angle (degrees)", hoodPivotMotor.getPosition().getValueAsDouble()*360);
            SmartDashboard.putString("Shooter/Shooter State", this.currentState.toString());
            SmartDashboard.putBoolean("Shooter/Ball In Shooter", isBallDetected().getAsBoolean());
            // tracer.addEpoch("SmartDashboard Updates");

            if ((m_currentDebouncer.calculate(hoodPivotMotor.getStatorCurrent().getValueAsDouble() > 20) && 
                hoodPivotMotor.getVelocity().getValueAsDouble() < 1) && 
                currentState == ShooterStates.REZERO) {
                
                driveHoodVoltage(0);
                resetHoodEncoder();
                setSoftLimits(false);
                this.currentState = ShooterStates.IDLE;
            }
            // tracer.addEpoch("Rezero Logic");

            boolean detected = leftCANrange.getIsDetected().getValue() || rightCANrange.getIsDetected().getValue();

            if (detected) {
                m_lastDetectedTime = Timer.getFPGATimestamp();
            }
            // tracer.addEpoch("Sensor Checking");
            // tracer.printEpochs(); 
        }

        public BooleanSupplier isBallDetected(){
            return () -> (getTimeSinceLastDetected() > 1);
        }

        public boolean shooterAtSpeed(double velocityTolerance){
            return (shooterLeftMotor.getClosedLoopError().getValueAsDouble() < velocityTolerance);
        }

        public boolean atState(double angleTolerance, double velocityTolerance){
            return (Units.rotationsToDegrees(Math.abs(hoodPivotMotor.getClosedLoopError().getValueAsDouble())) < angleTolerance) &&
            shooterAtSpeed(velocityTolerance);
        }

        public Command setState(SuperStructure.ShooterStates state){
            this.currentState = state;
            Command command;
            switch (state){
                case AIMING:
                    command = run(()->{
                        var params = ShotCalculator.getInstance().getParameters();
                        setHoodPosition(params.hoodAngle());
                        setShooterSpeeds(params.flywheelSpeed());
                        stopFeeder();
                    });
                    break;

                case TEST:
                    command = run(() -> {

                        double targetRPS = SmartDashboard.getNumber("Shooter Inputs/Input RPS",0 );
                        double targetAngle = SmartDashboard.getNumber("Shooter Inputs/Input Hood Angle", 0);
                        boolean shouldFeed = SmartDashboard.getBoolean("Shooter Inputs/Enable Feeder", false);

                        // Apply to hardware
                        setHoodPosition(targetAngle);
                        setShooterSpeeds(targetRPS);
                        setFeederVelocity(shouldFeed ? 75 : 0);
                    });
                    break;

                case SHOOTING:
                    command = run(()->{
                        var params = ShotCalculator.getInstance().getParameters();
                        setHoodPosition(params.hoodAngle());
                        setShooterSpeeds(params.flywheelSpeed());
                        setFeederVelocity(75);
                    });
                    break;

                case IDLE:
                    command = runOnce(()->{
                        setHoodPosition(2);
                        stopFeeder();
                        setShooterSpeeds(shooterConstants.idleRPS);
                    });
                    break;

                case REZERO:
                    command = runOnce(()->{
                        currentState = ShooterStates.REZERO;
                        m_currentDebouncer.calculate(false);
                        driveHoodVoltage(-2);
                        setSoftLimits(false);
                    });
                    break;
                
                case PRESET:
                    command = run(()->{
                    setHoodPosition(25.8);
                    setShooterSpeeds(56.5);
                    setFeederVelocity(75);
                });
                    break;

                case UNJAM:
                    command = runOnce(()->{
                        var params = ShotCalculator.getInstance().getParameters();
                        setHoodPosition(params.hoodAngle());
                        setShooterSpeeds(params.flywheelSpeed());
                        setFeederVelocity(-10);
                    });
                    break;
                    
                default: //home
                    command = run(()->{
                        setHoodPosition(10.0);
                        stopShooter();
                        stopFeeder();
                    });
                    break;
            };
            return command;
    }
    }