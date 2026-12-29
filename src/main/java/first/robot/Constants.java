package first.robot;

public final class Constants {
    private Constants() {}
    
    // DRIVETRAIN
    public static final class Drivetrain {
        // voltage
        public static final double BATT_VOLTAGE = 6.0;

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

        // drive (choreo)
        public static final double MAX_SPEED_MPS = 0.6;

        // pid
        // currently the PID needs tuning
        public static final double DriveLeftKP = 1;
        public static final double DriveLeftKI = 0;
        public static final double DriveLeftKD = 0;

        public static final double DriveRightKP = 1;
        public static final double DriveRightKI = 0;
        public static final double DriveRightKD = 0;

        // feedforward, TUNE VIA SYSID
        public static final double DriveKS = 0;
        public static final double DriveKV = 0;
        public static final double DriveKA = 0;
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
