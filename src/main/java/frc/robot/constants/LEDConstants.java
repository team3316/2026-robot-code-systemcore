package frc.robot.constants;

import static org.wpilib.units.Units.Hertz;

import org.wpilib.units.measure.Frequency;
import org.wpilib.hardware.led.AddressableLED.ColorOrder;
import org.wpilib.util.Color;
import frc.robot.util.LoggedTunableNumber;

public class LEDConstants {
    public static final int LED_PORT = 8;
    public static final int LED_LENGTH = 42;
    public static final ColorOrder LED_COLOR_ORDER = ColorOrder.RGB;

    public static final int LED_LEFT_START = 20, LED_LEFT_END = 0, LED_RIGHT_START = 21, LED_RIGHT_END = 41;

    /** 0xFF9933. */
    public static final Color DBUG_ORANGE = new Color("#ff9933");
    /** 0xFF6200 */
    public static final Color ALT_DBUG_ORANGE = new Color("#ff6200");
    /** 0xDEDA00 */
    public static final Color FUEL_YELLOW = new Color("#deda00");
    
    public static final Frequency SHOOTER_FREQUENCY = Hertz.of(4);

    public static final double GAMMA = 2.2;

    public static final LoggedTunableNumber R_GAIN = new LoggedTunableNumber("LED/Corrector/RGain", 1.0);
    public static final LoggedTunableNumber G_GAIN = new LoggedTunableNumber("LED/Corrector/GGain", 0.75);
    public static final LoggedTunableNumber B_GAIN = new LoggedTunableNumber("LED/Corrector/BGain", 0.4);

    public static final double AUTO_ALIGNMENT_TOLERANCE = 0.05; // Meters
}
