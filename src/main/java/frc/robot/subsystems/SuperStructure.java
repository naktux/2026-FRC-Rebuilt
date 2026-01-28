package frc.robot.subsystems;

import java.util.function.DoubleSupplier;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands.*;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.HoodShooter.ShooterSubsystem;
import frc.robot.subsystems.HoodShooter.ShotCalculator;


public class SuperStructure extends SubsystemBase{

    public enum ShooterStates{
        HOME,
        AIMING,
        SHOOTING,
        TEST,
        IDLE,
        PASSING,
        REZERO
    }

    public enum HopperStates{
        OFF,
        FEED,
        PULSE
    }

    public enum IntakeStates{
        START_POS,
        HOME,
        INTAKE_DEPLOYED,
        INTAKE_ACTIVE,
        SHOOTING,
        SHOOTING_INTAKE
    }

    public enum DriveStates{
        FIELD,
        AIMING,
        SOTF
    }

    public enum ClimbStates{
        HOME,
        CLIMB
    }




    // References to the real subsystems
    private final IntakeSubsystem m_intake;
    private final ShooterSubsystem m_shooter;
    private final ClimberSubsystem m_climber;
    private final CommandSwerveDrivetrain m_drive;
    private final HopperSubsystem m_hopper;


    private ShooterStates shooterState = ShooterStates.HOME;
    private HopperStates hopperState = HopperStates.OFF;
    private IntakeStates intakeState = IntakeStates.START_POS;
    private DriveStates driveState = DriveStates.FIELD;
    private ClimbStates climbStates = ClimbStates.HOME;

    public SuperStructure(IntakeSubsystem intake, ShooterSubsystem shooter, CommandSwerveDrivetrain drive, ClimberSubsystem climb, HopperSubsystem hopper) {
        this.m_intake = intake;
        this.m_shooter = shooter;
        this.m_drive = drive;
        this.m_climber = climb;
        this.m_hopper = hopper;
    }

    public Command driveRequest(DriveStates requestedState, DoubleSupplier xSupplier, DoubleSupplier ySupplier, double maxSpeed){
        return run(()->{
            this.driveState = requestedState;
            if (driveState == DriveStates.AIMING){
                var params = ShotCalculator.getInstance().getParameters();
                m_drive.DriveWithAngle(xSupplier, ySupplier, params.robotHeadingRadians(), maxSpeed);
            } else if (driveState == DriveStates.SOTF){
                var params = ShotCalculator.getInstance().getParameters();
                m_drive.DriveWithAngle(xSupplier, ySupplier, params.robotHeadingRadians(), maxSpeed*0.5); //50%
            } else{
                //just update state to regular drive
            }
        });
    }

    public Command shooterRequest(ShooterStates requestedState) {
        // Determine the logical state first  (Home and Idle do nothing to position)
        boolean isActionState = (requestedState == ShooterStates.AIMING || 
                                requestedState == ShooterStates.SHOOTING || 
                                requestedState == ShooterStates.TEST ||
                                requestedState == ShooterStates.PASSING);

        boolean isIntakeSafe = (intakeState != IntakeStates.START_POS && intakeState != IntakeStates.HOME);

        //Assign the final result to a new variable
        final ShooterStates finalState = (isActionState && !isIntakeSafe) 
                                        ? this.shooterState 
                                        : requestedState;

        //Update the class member
        if (this.shooterState == ShooterStates.REZERO){
            if (m_shooter.atState()){
                this.shooterState = finalState;
            }
        } else{
            this.shooterState = finalState;
        } 
        return runOnce(() -> m_shooter.setState(finalState));
    }


}