package frc.robot.commands;

public class IntakeCommands {
    public Command deployIntake(Intake intake){
        return runOnce( 
            () -> setDesiredPivotState(PivotState.DEPLOYING),
            intake
        );
    }
}
