package first.robot;

public final class Constants {
    private Constants() {}
    
    // DRIVETRAIN
    public static final class Drivetrain {
        // motor
        public static final int PORT_LEFTMOTOR = 0;
        public static final int PORT_RIGHTMOTOR = 1;

        // encoder
        public static final int LEFTENCODER_A = 4;
        public static final int LEFTENCODER_B = 5;
        public static final int RIGHTENCODER_A = 6;
        public static final int RIGHTENCODER_B = 7;

        // dimensions
        public static final double WHEEL_DIAMETER_MM = 60.0;
        public static final double ENC_COUNTS_PER_ROTATION = 585.0;
        public static final double TRACK_WIDTH_MM = 155.0;

        // drive. CHOREO SHOULD TAKE CARE OF THIS, WE PROBABLY DON'T NEED THESE CONSTANTS ANYMORE
        // public static final double DRIVE_KP = 0.02;
        // public static final double HEADING_ERROR_ALLOWANCE_DRIVE = 0.0;
        // public static final double HEADING_ERROR_ALLOWANCE_TURN = 1.0;
    }

    // ARM
    public static final class Arm {
        // servo
        public static final int PORT_SERVO = 4;

        // angle limits
        public static final double MIN_ANGLE = 0.0;
        public static final double MAX_ANGLE = 135.0;
    }
}
