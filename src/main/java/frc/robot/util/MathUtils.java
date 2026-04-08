package frc.robot.util;

import java.util.LinkedList;
import java.util.Queue;

public class MathUtils {
    public static class MovingAverage {
        private int winsize;
        private static Queue<Double> window = new LinkedList<Double>();
        private double sum = 0.0;

        public MovingAverage(int size) {
            this.winsize = size;
        }

        public double next(double n) {
            if (window.size() >= winsize) 
                sum -= window.remove();
            
            window.add(n);
            sum += n;

            return sum / window.size();
        }
    }

    public static <T extends Number> T clamp(T v, T h, T l) {
        return (v.doubleValue() > h.doubleValue() || v.doubleValue() < l.doubleValue())
        ? (v.doubleValue() > h.doubleValue()) ? h : l : v;
    }
}
