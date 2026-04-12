package frc.robot.vision;

import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.util.Vector;
import java.util.concurrent.locks.Lock;
import java.util.function.BiConsumer;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.function.ObjDoubleConsumer;
import java.util.function.Supplier;

import javax.naming.OperationNotSupportedException;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.vision.LimelightHelpers.PoseEstimate;

public class VisionManager {
    private VisionManager() {}

    /**
     * Light "slave" scanner subsystem.
     * Intentionally dead dumb, zero logic, zero data.
     */
    private static class VisionScanner implements Subsystem {
        private boolean running = true;

        public VisionScanner() {
            register();
        }

        @Override
        public void periodic() {
            if (running) VisionManager.scan();
        }
 
        public void pause() { running = false; }
        public void start() { running = true; }
    }

    private static Vector<String> limelist = new Vector<>();
    private static boolean initialized = false;

    private static boolean lastScanWasMT2 = false;

    private static Exception notInitialized = new Exception("VisionManager is not initialized!");

    // Consumers/Suppliers.
    /// Consumes the pose/timestamp when a good pose is attained.
    private static ObjDoubleConsumer<Pose2d> goodPoseCallback = (_pose, _t) -> {}; 
    /// Supplies the robot yaw for MegaTag2.
    private static Supplier<Rotation2d> yawSupplier = () -> new Rotation2d();
    /// Supplies the robot yaw rate for MegaTag2.
    private static Supplier<AngularVelocity> yawRateSupplier = () -> RotationsPerSecond.of(0);
    /// Confirms measurements are somewhat OK (IMU connected, etc...) to pass to MegaTag2
    private static BooleanSupplier sanityCheckSupplier = () -> true;
    
    private static VisionScanner scanner;

    // Will only list as megaTag2OK if yaw supplier is given.
    // Defaults to MegaTag1
    private static boolean megaTag2OK = false;

    /**
     * Ran at the head of functions which require the vision context to be initialized.
     * Throws an exception if it is not.
     * @throws Exception
     */
    private static void ensureInit() throws Exception {
        if (!initialized) throw notInitialized;
    }

    /**
     * Initialize VisionManager context.
     */
    public static void init() {
        if (!initialized) {
            scanner = new VisionScanner();
            initialized = true;
        }
    }

    public static void addLimelight(String name) {
        limelist.add(name);
    }

    public static void goodVisionMeasurement(Pose2d pos, double time) {
        goodPoseCallback.accept(pos, time);
    }

    /**
     * Scans for pose estimates.
     * Root function.
     */
    public static void scan() {
        //if (megaTag2OK) {
        //    scanMT2();
        //    return;
        //}

        scanMT1();
    }

    private static void scanMT2() {
        Rotation2d yaw = yawSupplier.get();
        AngularVelocity yawRate = yawRateSupplier.get();
        Alliance alliance = DriverStation.getAlliance().orElse(Alliance.Blue);

        for (String name : limelist) {
            LimelightHelpers.SetRobotOrientation(
                name
            ,   yaw.getDegrees()
            ,   yawRate.in(DegreesPerSecond)
            ,   0, 0, 0, 0);
        }

        Vector<PoseEstimate> estimates = new Vector<PoseEstimate>();

        for (String name : limelist) {
            if (goodToPose(name)) try {
                PoseEstimate estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(name);

                if (estimate.pose == new Pose2d()) continue;
                if (estimate.avgTagDist >= 4.5) continue;
                estimates.add(estimate);
            } catch (NullPointerException e) {
                e.printStackTrace(); 
            }
        }

        // No valid estimates.
        if (estimates.size() < 1) return;

        for (PoseEstimate estimate : estimates) {
            lastScanWasMT2 = true;
            goodVisionMeasurement(estimate.pose, estimate.timestampSeconds);
        }
    }

    private static void scanMT1() {
        Vector<PoseEstimate> estimates = new Vector<PoseEstimate>();

        for (String name : limelist) {
            if (goodToPose(name)) try {
                PoseEstimate estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(name);
                if (estimate.pose == new Pose2d()) continue;
                if (estimate.avgTagDist >= 4.5) continue;
                estimates.add(estimate);
            } catch (NullPointerException e) {
                e.printStackTrace();
            }
        }
        
        // No valid estimates.
        if (estimates.size() < 1) return;

        for (PoseEstimate estimate : estimates) {
            lastScanWasMT2 = false;
            goodVisionMeasurement(estimate.pose, estimate.timestampSeconds);
        }
    }

    private static boolean goodToPose(String name) {
        if (!LimelightHelpers.getTV(name)) return false;
        return true;
    }

    /**
     * Set a callback for when a good measurement is given
     * This callback is of the signature `void(Pose2d, Double)`
     * This will immediately start the scanner. the scanner has no purpose until it has somewhere to scan to.
     * @param callback The callback
     */
    public static void onGoodMeasurement(ObjDoubleConsumer<Pose2d> callback) {
        goodPoseCallback = callback;
    }

    public static void setYawSupplier(Supplier<Rotation2d> newYawSupplier) {
        megaTag2OK = true;
        yawSupplier = newYawSupplier;
    }

    public static void setYawRateSupplier(Supplier<AngularVelocity> newYawRateSupplier) {
        yawRateSupplier = newYawRateSupplier;
    }

    public static void setSanityCheckSupplier(BooleanSupplier newSanityCheckSupplier) {
        sanityCheckSupplier = newSanityCheckSupplier;
    }
}
