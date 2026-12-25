package frc.robot.subsystems;

import static org.wpilib.units.Units.Hertz;

import java.util.Map;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.networktables.IntegerArrayPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.RawPublisher;
import org.wpilib.hardware.led.AddressableLED;
import org.wpilib.hardware.led.AddressableLEDBuffer;
import org.wpilib.hardware.led.AddressableLEDBufferView;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.hardware.led.LEDPattern;
import org.wpilib.system.Timer;
import org.wpilib.hardware.led.LEDPattern.GradientType;
import org.wpilib.util.Color;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import frc.robot.constants.LEDConstants;
import frc.robot.subsystems.drive.Drive;

public class LED extends SubsystemBase {
    private final AddressableLED led;
    private final AddressableLEDBuffer buffer;

    private final AddressableLEDBufferView leftView;
    private final AddressableLEDBufferView rightView;

    private LEDPattern pattern = LEDPattern.kOff;

    private LEDCorrector corrector = new LEDCorrector();

    private DoubleSupplier shooterProgressSupplier;

    private final Timer blinkTimer = new Timer();

    private final RawPublisher bufferPublisher;
    private final IntegerArrayPublisher rangesPublisher;

    private final byte[] ntBuffer;

    public LED() {
        NetworkTable ledTable = NetworkTableInstance.getDefault().getTable("SmartDashboard").getSubTable("LED");

        ledTable.getStringTopic(".type").publish().set("LED Strips");

        bufferPublisher = ledTable.getRawTopic("buffer").publish("uint8[]");
        rangesPublisher = ledTable.getIntegerArrayTopic("ranges").publish();

        led = new AddressableLED(LEDConstants.LED_PORT);
        buffer = new AddressableLEDBuffer(LEDConstants.LED_LENGTH);

        leftView = buffer.createView(LEDConstants.LED_LEFT_START, LEDConstants.LED_LEFT_END);
        rightView = buffer.createView(LEDConstants.LED_RIGHT_START, LEDConstants.LED_RIGHT_END);

        led.setLength(buffer.getLength());
        led.setColorOrder(LEDConstants.LED_COLOR_ORDER);

        led.start();

        setDefaultCommand(setStateCMD(LEDState.IDLE));

        rangesPublisher.set(new long[] { 0, LEDConstants.LED_LENGTH - 1 });

        ntBuffer = new byte[buffer.getLength() * 3];
    }

    public void setShooterProgressSupplier(DoubleSupplier supplier) {
        shooterProgressSupplier = supplier;
    }

    private void setPattern(LEDPattern pattern) {
        this.pattern = pattern;
    }

    public Command setStateCMD(LEDState state) {
        return switch (state) {
            case SHOOTER_SPIN_UP ->
                setPatternCMD(
                        LEDPattern.solid(Color.RED).mask(LEDPattern.progressMaskLayer(shooterProgressSupplier)));
            case SHOOTER_READY -> setPatternCMD(LEDPattern.solid(Color.GREEN));
            case SHOOTER_SHOOTING -> setPatternCMD(LEDPattern.steps(Map.of(0.0, LEDConstants.FUEL_YELLOW, 0.25, Color.BLACK))
                    .scrollAtRelativeVelocity(LEDConstants.SHOOTER_FREQUENCY));
            case IDLE -> setPatternCMD(
                    LEDPattern.gradient(GradientType.CONTINUOUS, LEDConstants.DBUG_ORANGE, LEDConstants.ALT_DBUG_ORANGE)
                            .scrollAtRelativeVelocity(Hertz.of(0.5)));
            case ROBOT_ENABLE -> this.runOnce(blinkTimer::restart).andThen(
                    setPatternCMD(LEDPattern.solid(LEDConstants.DBUG_ORANGE) // .blink(Seconds.of(0.25))
                            .synchronizedBlink(() -> ((int) (blinkTimer.get() / 0.25)) % 2 == 0))
                            .withTimeout(1.0)
                    .finallyDo(blinkTimer::stop));
        };
    }

    public Command displayAlignmentCMD(Pose2d wantedPose, Supplier<Pose2d> currentPoseSupplier) {
        return this.run(() -> {
            Pose2d currentPose = currentPoseSupplier.get();
            if (currentPose == null) return;

            double flipScale = Drive.isRedAlliance() ? -1 : 1;
            double xDiff = (wantedPose.getX() - currentPose.getX()) * flipScale;
            double yDiff = (wantedPose.getY() - currentPose.getY()) * flipScale;
            // backPattern = LEDPattern.solid(Within.range(xDiff, 0, LEDConstants.AUTO_ALIGNMENT_TOLERANCE) ? Color.GREEN
            //         : xDiff > 0 ? new Color(0, 0, Math.abs(xDiff) + 0.1) : new Color(Math.abs(xDiff) + 0.1, 0, 0));
            // sidePattern = LEDPattern.solid(Within.range(yDiff, 0, LEDConstants.AUTO_ALIGNMENT_TOLERANCE) ? Color.GREEN
            //         : yDiff < 0 ? new Color(0, 0, Math.abs(yDiff) + 0.1) : new Color(Math.abs(yDiff) + 0.1, 0, 0));
        }).until(DriverStation::isEnabled).ignoringDisable(true);
    }

    private static LEDPattern splitProgressPattern(LEDPattern left, LEDPattern right, DoubleSupplier progressSupplier) {
        return (reader, writer) -> {
            double progress = Math.clamp(progressSupplier.getAsDouble(), 0, 1);

            int bufLen = reader.getLength();
            int max = (int) (bufLen * progress);

            left.applyTo(reader, writer);

            right.applyTo(reader, (i, r, g, b) -> {
                if (i > max)
                    writer.setRGB(i, r, g, b);
            });
        };
    }

    public Command setPatternCMD(LEDPattern pattern) {
        return this.startRun(() -> setPattern(pattern), () -> {}).ignoringDisable(true);
    }

    @Override
    public void periodic() {
        pattern.applyTo(leftView);
        pattern.applyTo(rightView);
        
        for (int i = 0; i < buffer.getLength(); i++) {
            ntBuffer[i * 3] = (byte) buffer.getRed(i);
            ntBuffer[i * 3 + 1] = (byte) buffer.getGreen(i);
            ntBuffer[i * 3 + 2] = (byte) buffer.getBlue(i);
        }
        
        bufferPublisher.set(ntBuffer);

        corrector.applyTo(buffer);
        led.setData(buffer);
    }

    public static enum LEDState {
        SHOOTER_SPIN_UP, SHOOTER_READY, SHOOTER_SHOOTING, IDLE, ROBOT_ENABLE;
    }

    private static final class LEDCorrector {
        private static final int[] gammaTable = new int[256];

        static {
            for (int i = 0; i < 256; i++) {
                gammaTable[i] = (int) (Math.pow(i / 255.0, LEDConstants.GAMMA) * 255.0 + 0.5);
            }
        }

        private static int scale(int value, double gain) {
            return Math.min(255, (int) (value * gain + 0.5));
        }

        private void applyTo(AddressableLEDBuffer buffer) {
            buffer.forEach((i, r, g, b) -> {
                r = gammaTable[scale(r, LEDConstants.R_GAIN.get())];
                g = gammaTable[scale(g, LEDConstants.G_GAIN.get())];
                b = gammaTable[scale(b, LEDConstants.B_GAIN.get())];
                buffer.setRGB(i, r, g, b);
            });
        }
    }
}