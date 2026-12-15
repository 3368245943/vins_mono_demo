package com.vell.vins;

import android.graphics.ImageFormat;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraMetadata;
import android.media.Image;
import android.os.SystemClock;
import android.util.Log;

import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.imgproc.Imgproc;

import java.nio.ByteBuffer;
import java.util.Arrays;

public class ImageUtils {
    private static final ThreadLocal<byte[]> packedFrames = new ThreadLocal<>();

    public static Mat getMatFromImage(final Image image) {
        int width = image.getWidth();
        int height = image.getHeight();
        Image.Plane[] planes = image.getPlanes();
        if (image.getFormat() != ImageFormat.YUV_420_888 || planes.length != 3
                || (width & 1) != 0 || (height & 1) != 0) {
            throw new IllegalArgumentException("Expected an even-sized YUV_420_888 image");
        }

        int lumaBytes = width * height;
        int frameBytes = lumaBytes + lumaBytes / 2;
        byte[] frame = packedFrames.get();
        if (frame == null || frame.length != frameBytes) {
            frame = new byte[frameBytes];
            packedFrames.set(frame);
        }

        copyPlane(planes[0], width, height, frame, 0, 1);
        // YUV_420_888 planes are Y, U, V. NV21 stores V followed by U.
        copyPlane(planes[2], width / 2, height / 2, frame, lumaBytes, 2);
        copyPlane(planes[1], width / 2, height / 2, frame, lumaBytes + 1, 2);

        Mat yuv = new Mat(height + height / 2, width, CvType.CV_8UC1);
        Mat bgr = new Mat();
        try {
            yuv.put(0, 0, frame);
            Imgproc.cvtColor(yuv, bgr, Imgproc.COLOR_YUV2BGR_NV21);
            return bgr;
        } catch (RuntimeException e) {
            bgr.release();
            throw e;
        } finally {
            yuv.release();
        }
    }

    private static void copyPlane(Image.Plane plane, int width, int height, byte[] output,
                                  int destination, int outputStride) {
        copyPlane(plane.getBuffer(), plane.getRowStride(), plane.getPixelStride(),
                width, height, output, destination, outputStride);
    }

    static void copyPlane(ByteBuffer source, int rowStride, int pixelStride, int width, int height,
                          byte[] output, int destination, int outputStride) {
        ByteBuffer buffer = source.duplicate();
        int start = buffer.position();
        for (int row = 0; row < height; row++) {
            int rowStart = start + row * rowStride;
            if (pixelStride == 1 && outputStride == 1) {
                buffer.position(rowStart);
                buffer.get(output, destination, width);
                destination += width;
            } else {
                for (int column = 0; column < width; column++) {
                    output[destination] = buffer.get(rowStart + column * pixelStride);
                    destination += outputStride;
                }
            }
        }
    }

    public static long getCameraTimestampsShiftWrtSensors(CameraCharacteristics cameraCharacteristics) {
        long cameraTimestampsShiftWrtSensors = 0;
        final int cameraTimestampSource =
                cameraCharacteristics.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE);
        Log.i("SensorDataSaver", "cameraTimestampSource： " + cameraTimestampSource);
        switch (cameraTimestampSource) {
            case CameraMetadata.SENSOR_INFO_TIMESTAMP_SOURCE_UNKNOWN:
                // Assume that the camera timer is based on System.nanoTime(). This is the case on Nexus 5
                // and Nexus 5X.

                // Allocate storage for multiple attempts at computing the difference between
                // SystemClock.elapsedRealtimeNanos() (which is not paused when sleeping) and
                // System.nanoTime() (which is paused in deep sleep).
                // We want to compute the difference repeatedly several times to warm up the caches and
                // achieve better accuracy.
                final long[] elapsedNanoTimeDiffCache = new long[5];
                for (int i = 0; i < elapsedNanoTimeDiffCache.length; ++i) {
                    elapsedNanoTimeDiffCache[i] = SystemClock.elapsedRealtimeNanos() - System.nanoTime();
                }
                // Log all the cached timer differences to prevent the compiler from optimizing away the
                // function calls.
                Log.i("SensorDataSaver", "elapsedRealtimeNanos - nanoTime difference values: " +
                        Arrays.toString(elapsedNanoTimeDiffCache));

                // Use the las estimate, which should be more accurate than the first.
                cameraTimestampsShiftWrtSensors =
                        elapsedNanoTimeDiffCache[elapsedNanoTimeDiffCache.length - 1];
                break;

            case CameraMetadata.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME:
                cameraTimestampsShiftWrtSensors = 0;
                break;

            default:
                throw new AssertionError("Unknown camera timestamps source: " + cameraTimestampSource);
        }
        return cameraTimestampsShiftWrtSensors;
    }
}
