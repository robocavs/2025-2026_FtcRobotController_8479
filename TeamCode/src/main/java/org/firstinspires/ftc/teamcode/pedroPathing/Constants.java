package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.decodeQual2.DecodeQual2Robot;

public class Constants {

    public static Follower createFollower(HardwareMap hardwareMap) {
        return DecodeQual2Robot.createFollower(hardwareMap);
    }

}
