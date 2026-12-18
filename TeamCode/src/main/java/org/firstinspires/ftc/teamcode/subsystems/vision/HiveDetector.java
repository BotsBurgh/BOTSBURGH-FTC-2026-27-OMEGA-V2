package org.firstinspires.ftc.teamcode.subsystems.vision;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.ElapsedTime;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

public class HiveDetector {

    public enum Side { BLUE, RED }

    public static String deviceName = "limelight";

    // TODO: fill in real AprilTag IDs
    private static final int[] BLUE_CLOSE = {1, 2};
    private static final int[] BLUE_FAR   = {3, 4};
    private static final int[] RED_CLOSE  = {5, 6};
    private static final int[] RED_FAR    = {7, 8};

    private final Limelight3A ll;
    private final int[] closeIds;
    private final int[] farIds;

    private boolean everSeenClose = false;
    private boolean everSeenFar = false;

    public HiveDetector(HardwareMap hw, Side side) {
        boolean blue = side == Side.BLUE;
        closeIds = blue ? BLUE_CLOSE : RED_CLOSE;
        farIds   = blue ? BLUE_FAR   : RED_FAR;

        ll = hw.get(Limelight3A.class, deviceName);
        ll.setPollRateHz(60);
        ll.pipelineSwitch(blue ? 0 : 1);   // pipeline 0 = blue, 1 = red
        ll.start();
    }

    /** True if a close-hive tag for our side is visible right now. */
    private final ElapsedTime windowTimer = new ElapsedTime();
    private boolean windowOpen = false;
    private boolean found = false;

    /** Look for a close tag for up to `seconds`. Ends early if seen. */
    public Command lookClose(double seconds) { return look(closeIds, seconds); }

    /** Look for a far tag for up to `seconds`. Ends early if seen. */
    public Command lookFar(double seconds) { return look(farIds, seconds); }

    /** Result of the most recent lookClose/lookFar. */
    public boolean found() { return found; }

    private Command look(int[] ids, double seconds) {
        return sequential(
                instant(() -> { found = false; windowOpen = true; windowTimer.reset(); }),
                waitUntil(() -> {
                    if (sees(ids)) found = true;
                    if (found || windowTimer.seconds() >= seconds) windowOpen = false;
                    return !windowOpen;
                })
        );
    }

    /** Latched: has a close tag been seen at any point since construction. */
    public boolean everSeenClose() { return everSeenClose; }
    public boolean everSeenFar()   { return everSeenFar; }

    public void stop() { ll.stop(); }

    private boolean sees(int[] ids) {
        LLResult result = ll.getLatestResult();
        if (result == null || !result.isValid()) return false;

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null) return false;

        for (LLResultTypes.FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            for (int want : ids) {
                if (id == want) return true;
            }
        }
        return false;
    }
}