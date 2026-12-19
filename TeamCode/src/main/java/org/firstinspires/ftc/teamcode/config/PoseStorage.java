package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.math.Pose;

public class PoseStorage {
    private static Pose pose = null;

    public static void save(Pose p) { pose = p; }

    public static boolean has() { return pose != null; }

    public static Pose consume() {
        Pose p = pose;
        pose = null;
        return p;
    }

    public static void clear() { pose = null; }
}