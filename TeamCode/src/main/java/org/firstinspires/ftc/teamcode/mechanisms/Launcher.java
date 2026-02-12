package org.firstinspires.ftc.teamcode.mechanisms;

public class Launcher {
    private final double g = 9.80665; // meters per second squared
    private final double h_bot = 0.2; // meters
    private final double h_goal = 0.03875; // meters
    private final double launch_angle = Math.toRadians(34);
    private final double ticks_per_rev = 28; //check gear ratio and fix this
    private final double flywheel_radius = 0.045; // meters

    public double getTargetLaunchVelocity(double x_shoot, double tuningCoefficient) {
        double numerator = g * Math.pow(x_shoot, 2);
        double denominator_1 = 2 * Math.pow(Math.cos(launch_angle), 2);
        double denominator_2 = (x_shoot * Math.tan(launch_angle)) - h_goal + h_bot - 0.127;
        double meters_per_second =  Math.sqrt(numerator / (denominator_1 * denominator_2));
        return tuningCoefficient * (meters_per_second * ticks_per_rev) / (2 * Math.PI * flywheel_radius);
    }
}
