package frc.robot.subsystems;

public class IntakeConstants {

    public static enum RollerState {
        FAST(8.0),
        SLOW(3.0),
        REVERSE(-3.0),
        STOP(0.0);

        public final double voltage;

        private RollerState(double voltage) {
            this.voltage = voltage;
        }
    }

    public enum PivotState {
        STOW(0.05),
        UP(0.3),
        DEPLOYING(2.15),
        DEPLOYED(2.15),
        OFF(0.0);

        public final double positionRad;

        private PivotState(double positionRad) {
            this.positionRad = positionRad;
        }
    }

}
