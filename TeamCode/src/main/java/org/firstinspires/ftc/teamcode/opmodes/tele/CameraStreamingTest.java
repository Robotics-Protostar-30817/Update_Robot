package org.firstinspires.ftc.teamcode.opmodes.tele;

import android.graphics.Canvas;
import android.util.Size;
import android.util.Log;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;

@TeleOp(name = "Camera Stream Test", group = "Test")
public class CameraStreamingTest extends OpMode {
    // Change to true and redeploy for the low-resolution comparison.
    public static boolean LOW_RESOLUTION = false;
    private VisionPortal portal;
    private final Monitor monitor = new Monitor();
    private long openedAt;
    private long lastTelemetry;

    @Override public void init() {
        openedAt = System.nanoTime();
        Log.i("CAM_TEST", "Opening camera");
        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam1"))
                .setCameraResolution(LOW_RESOLUTION ? new Size(320, 240) : new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(true)
                .addProcessor(monitor)
                .build();
        Log.i("CAM_TEST", "Portal built");
    }

    @Override public void init_loop() { report(); }
    @Override public void loop() { report(); }

    private void report() {
        long now = System.nanoTime();
        if (portal == null || now - lastTelemetry < 250_000_000L) return;
        lastTelemetry = now;
        Sample s = monitor.latest;
        double age = (now - (s.count == 0 ? openedAt : s.receivedAt)) / 1e9;
        telemetry.addData("Resolution", LOW_RESOLUTION ? "320 x 240" : "640 x 480");
        telemetry.addData("Camera state", portal.getCameraState());
        telemetry.addData("Portal FPS", "%.1f", portal.getFps());
        telemetry.addData("Frames received", s.count);
        telemetry.addData("Last frame age (s)", s.count == 0 ? "No frame yet" : String.format(java.util.Locale.US, "%.3f", age));
        telemetry.addData("Frame status", age > 1.0 ? "NO RECENT FRAME" : s.count == 0 ? "Waiting" : "Receiving");
        telemetry.addData("Brightness (0-255)", "%.1f", s.brightness);
        telemetry.addData("Red / green", "%.3f", s.redGreen);
        telemetry.addData("Sharpness (relative)", "%.1f", s.sharpness);
        telemetry.addLine("Keep camera and target stationary for comparison.");
        telemetry.update();
    }

    @Override public void stop() {
        Log.i("CAM_TEST", "STOP: before portal.close");
        if (portal != null) {
            portal.close();
            portal = null;
        }
        Log.i("CAM_TEST", "STOP: portal closed");
    }

    private static final class Sample {
        final long count, receivedAt;
        final double brightness, redGreen, sharpness;
        Sample(long count, long receivedAt, double brightness, double redGreen, double sharpness) {
            this.count = count; this.receivedAt = receivedAt;
            this.brightness = brightness; this.redGreen = redGreen; this.sharpness = sharpness;
        }
    }

    private static final class Monitor implements VisionProcessor {
        volatile Sample latest = new Sample(0, 0, Double.NaN, Double.NaN, Double.NaN);
        private long lastAnalysis;
        @Override public void init(int width, int height, CameraCalibration calibration) {}
        @Override public Object processFrame(Mat frame, long captureTimeNanos) {
            long now = System.nanoTime();
            Sample old = latest;
            double brightness = old.brightness, ratio = old.redGreen, sharpness = old.sharpness;
            // Analyze at most twice per second, using a fixed small image.
            if (!frame.empty() && now - lastAnalysis >= 500_000_000L) {
                lastAnalysis = now;
                Mat small = new Mat(), gray = new Mat(), lap = new Mat();
                MatOfDouble mean = new MatOfDouble(), std = new MatOfDouble();
                try {
                    Imgproc.resize(frame, small, new org.opencv.core.Size(320, 240), 0, 0, Imgproc.INTER_AREA);
                    if (small.channels() == 4 || small.channels() == 3) {
                        // VisionPortal supplies RGB/RGBA frames.
                        Scalar rgb = Core.mean(small);
                        ratio = rgb.val[1] > 1 ? rgb.val[0] / rgb.val[1] : Double.NaN;
                        Imgproc.cvtColor(small, gray, small.channels() == 4 ? Imgproc.COLOR_RGBA2GRAY : Imgproc.COLOR_RGB2GRAY);
                    } else if (small.channels() == 1) {
                        small.copyTo(gray);
                        ratio = Double.NaN;
                    }
                    if (!gray.empty()) {
                        brightness = Core.mean(gray).val[0];
                        Imgproc.Laplacian(gray, lap, org.opencv.core.CvType.CV_64F);
                        Core.meanStdDev(lap, mean, std);
                        double sigma = std.toArray()[0];
                        sharpness = sigma * sigma;
                    }
                } finally {
                    small.release(); gray.release(); lap.release(); mean.release(); std.release();
                }
            }
            latest = new Sample(old.count + 1, now, brightness, ratio, sharpness);
            return null;
        }
        @Override public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                                          float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {}
    }
}
