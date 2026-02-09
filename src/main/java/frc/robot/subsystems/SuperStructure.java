package frc.robot.subsystems;

import java.util.function.DoubleSupplier;
import com.ctre.phoenix6.signals.RGBWColor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.HoodShooter.ShooterSubsystem;
import frc.robot.subsystems.HoodShooter.ShotCalculator;
import frc.robot.subsystems.LEDSubsystem.animation;

public class SuperStructure extends SubsystemBase {
    public static final RGBWColor kGreen = new RGBWColor(0, 217, 0, 0);
    public static final RGBWColor kWhite = new RGBWColor(0, 0, 0, 217);
    public static final RGBWColor kBlue = new RGBWColor(0, 0, 217, 0);
    public static final RGBWColor kRed = new RGBWColor(217, 0, 0, 0);
    public static final RGBWColor kPurple = new RGBWColor(217, 0, 217, 0);

    public enum ShooterStates { HOME, AIMING, SHOOTING, TEST, IDLE, REZERO }
    public enum HopperStates { OFF, FEED }
    public enum IntakeStates { START_POS, HOME, INTAKE_DEPLOYED, AGITATING, SHOOTING_INTAKE }
    public enum IntakeRollerState { INTAKE_ACTIVE, INTAKE_OFF }
    public enum DriveStates { FIELD, AIMING, SOTF }
    public enum ClimbStates { HOME, EXTENDED, RETRACTED, REZERO, TEST }

    private final IntakeSubsystem m_intake;
    private final ShooterSubsystem m_shooter;
    private final ClimberSubsystem m_climber;
    private final CommandSwerveDrivetrain m_drive;
    private final HopperSubsystem m_hopper;
    private final LEDSubsystem m_LED;

    private ShooterStates shooterState = ShooterStates.HOME;
    private HopperStates hopperState = HopperStates.OFF;
    private IntakeStates intakeState = IntakeStates.START_POS;
    private DriveStates driveState = DriveStates.FIELD;
    private ClimbStates climbStates = ClimbStates.HOME;
    public boolean intaking;

    public SuperStructure(IntakeSubsystem intake, ShooterSubsystem shooter, CommandSwerveDrivetrain drive, ClimberSubsystem climb, HopperSubsystem hopper, LEDSubsystem LED) {
        this.m_intake = intake;
        this.m_shooter = shooter;
        this.m_drive = drive;
        this.m_climber = climb;
        this.m_hopper = hopper;
        this.m_LED = LED;
        intaking = false;
        ShotCalculator.getInstance(m_drive);

    }

    // --- INTERNAL SETTERS (Non-Command) ---

    private void setShooterState(ShooterStates requestedState) {
        boolean isActionState = (requestedState == ShooterStates.AIMING || 
                                requestedState == ShooterStates.SHOOTING || 
                                requestedState == ShooterStates.TEST);
        boolean isIntakeSafe = (m_intake.getIntakeAngle() < 120);

        final ShooterStates finalState = (isActionState && !isIntakeSafe) 
                                        ? this.shooterState 
                                        : requestedState;

        if (this.shooterState == ShooterStates.REZERO){
            if (m_shooter.atState()) this.shooterState = finalState;
        } else {
            this.shooterState = finalState;
        } 
        if (requestedState == ShooterStates.TEST){
            this.shooterState = ShooterStates.TEST;
        }
        Command stateCommand = m_shooter.setState(this.shooterState);
        stateCommand.schedule();
    }

    private void setHopperState(HopperStates requestedState) {
        this.hopperState = requestedState;
        Command stateCommand = m_hopper.setState(requestedState);

        stateCommand.schedule();
    }

    private void setIntakeState(IntakeStates requestedState) {
        this.intakeState = requestedState;
        
        // Get the command from the method
        Command stateCommand = m_intake.setState(requestedState);
        
        // Schedule it so the robot actually executes the logic
        stateCommand.schedule();
    }

    private void setIntakeRollerState(IntakeRollerState rollerState) {
        this.intaking = (rollerState == IntakeRollerState.INTAKE_ACTIVE);
        Command stateCommand = m_intake.setRollerState(rollerState);
        stateCommand.schedule();
        
    }

    // --- PUBLIC COMMANDS ---

    public Command driveRequest(DriveStates requestedState, DoubleSupplier xSupplier, DoubleSupplier ySupplier, double maxSpeed) {
        return run(() -> {
            this.driveState = requestedState;
            if (driveState == DriveStates.AIMING) {
                m_drive.DriveWithAngle(xSupplier, ySupplier, ()-> ShotCalculator.getInstance().getParameters().robotHeadingRadians(), maxSpeed);
            } else if (driveState == DriveStates.SOTF) {
                m_drive.DriveWithAngle(xSupplier, ySupplier, ()-> ShotCalculator.getInstance().getParameters().robotHeadingRadians(), maxSpeed * 0.5);
            }
            updateLED();
        }).finallyDo((interrupted) -> {
            this.driveState = DriveStates.FIELD;
        });
    }

    public Command intakeRequest(IntakeStates requestedState) {
        this.intakeState = requestedState;
        return run(() -> setIntakeState(requestedState));
    }

    public Command intakeRollerRequest(IntakeRollerState rollerState) {
        return runOnce(() -> setIntakeRollerState(rollerState));
    }

    public Command shooterRequest(ShooterStates requestedState) {
        return run(() -> {
            setShooterState(requestedState);
            updateLED();
        }).finallyDo((interrupted) -> {
            setShooterState(ShooterStates.IDLE);
            updateLED();
        });
    }

    public Command climbRequest(ClimbStates requestedState) {
        return runOnce(() -> {
            this.climbStates = requestedState;
            m_climber.setState(requestedState);
        });
    }

    public Command hopperRequest(HopperStates requestedState) {
    return run(() -> setHopperState(requestedState))
           .finallyDo((interrupted) -> setHopperState(HopperStates.OFF));
    }
    /**
     * Unified Command to fire: Combines Shooter, Hopper, and Drive.
     * This avoids the "Multiple Requirements" crash because it is ONE command.
     */
    public Command firingCommand(ShooterStates sState, HopperStates hState, DriveStates dState, DoubleSupplier x, DoubleSupplier y, double maxSpeed) {
        // 1. Create the Drive Command from the drivetrain subsystem itself
        Command drivePart = m_drive.run(() -> {
            if (dState == DriveStates.AIMING) {
                m_drive.DriveWithAngle(x, y, () -> ShotCalculator.getInstance().getParameters().robotHeadingRadians(), maxSpeed);
            } else if (dState == DriveStates.SOTF) {
                m_drive.DriveWithAngle(x, y, () -> ShotCalculator.getInstance().getParameters().robotHeadingRadians(), maxSpeed * 0.5);
            }
        });

        // 2. Create the Shooter/Hopper Part
        Command shooterPart = run(() -> {
            setShooterState(sState);
            setHopperState(hState);
            updateLED();
        });

        // 3. Compose them together in Parallel
        return shooterPart.alongWith(drivePart)
            .finallyDo((interrupted) -> {
                setShooterState(ShooterStates.IDLE);
                setHopperState(HopperStates.OFF);
                this.driveState = DriveStates.FIELD;
                updateLED();
            });
    }

    public Command intaking(IntakeRollerState rollerStateInput, HopperStates hopperStateInput) {
        return run(() -> {
            setIntakeRollerState(rollerStateInput);
            setHopperState(hopperStateInput);
            updateLED();
        }).finallyDo((interrupted) -> {
            setIntakeRollerState(IntakeRollerState.INTAKE_OFF);
            setHopperState(HopperStates.OFF);
            updateLED();
        });
    }

    // --- HELPERS ---

    public boolean readyToShoot() {
        return m_shooter.atState() 
            && m_drive.getRotationalError() < Units.degreesToRadians(5) 
            && m_drive.getTimeSinceLastTagSeen() < 0.1;
    }

    @Override
    public void periodic() {
        // Standard WPILib periodic loop if needed
        SmartDashboard.putBoolean("is deployed", m_intake.isDeployed());
    }

    public void updateLED() {
        var params = ShotCalculator.getInstance().getParameters();
        RGBWColor color = kWhite;
        var anim = animation.solid;

        if (this.shooterState == ShooterStates.AIMING || this.shooterState == ShooterStates.SHOOTING) {
            color = params.isPassing() ? kPurple : kGreen;
            anim = readyToShoot() ? animation.solid : animation.strobe;
        } 
        else if (intaking) {
            color = kBlue;
            anim = animation.strobe;
        } 
        else if (DriverStation.isDisabled()) {
            color = kWhite;
            anim = animation.rgbFade;
        } 
        else if (DriverStation.isAutonomous()) {
            color = kRed;
            anim = animation.strobe;
        } 
        else if (DriverStation.isTeleop()) {
            color = kWhite;
            anim = animation.solid;
        }
        m_LED.setCandle(color, anim);
    }
}