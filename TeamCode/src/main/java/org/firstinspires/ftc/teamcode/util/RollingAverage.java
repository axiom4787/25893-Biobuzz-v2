package org.firstinspires.ftc.teamcode.util;

import java.util.ArrayDeque;
import java.util.Queue;

public class RollingAverage {
    public static final int DEFAULT_SIZE = 100;

    private final Queue<Double> queue;
    private final int size;
    private double total = 0.0;

    public RollingAverage() {
        this(DEFAULT_SIZE);
    }

    public RollingAverage(int size) {
        this.size = size;
        this.queue = new ArrayDeque<>(size);
    }

    public int getSize() {
        return size;
    }

    public void addNumber(double number) {
        if (queue.size() >= size) {
            Double removed = queue.poll();
            if (removed != null) {
                total -= removed;
            }
        }
        queue.add(number);
        total += number;
    }

    public double getAverage() {
        if (queue.isEmpty()) {
            return 0.0;
        }
        return total / queue.size();
    }

    public void reset() {
        queue.clear();
        total = 0.0;
    }
}
