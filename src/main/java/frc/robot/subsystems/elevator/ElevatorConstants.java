public enum ElevatorState {

    STOW(stowHeight),
    LOW(lowHeight),
    MID(midHeight),
    HIGH(highHeight),
    STOPPED(0.0);

    public final double heightMeters;

    ElevatorState(double heightMeters) {
        this.heightMeters = heightMeters;
    }
}

