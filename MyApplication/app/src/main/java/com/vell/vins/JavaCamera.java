package com.vell.vins;

import android.Manifest;
import android.content.Context;
import android.content.pm.PackageManager;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CameraMetadata;
import android.hardware.camera2.CaptureRequest;
import android.media.ImageReader;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.util.Log;
import android.util.Range;
import androidx.core.content.ContextCompat;
import android.view.Surface;

import java.util.ArrayList;
import java.util.List;

import static android.hardware.camera2.CameraMetadata.CONTROL_AE_MODE_ON;
import static android.hardware.camera2.CameraMetadata.CONTROL_AE_MODE_ON_AUTO_FLASH;
import static android.hardware.camera2.CameraMetadata.CONTROL_AE_MODE_OFF;
import static android.hardware.camera2.CameraMetadata.CONTROL_AF_MODE_CONTINUOUS_VIDEO;
import static android.hardware.camera2.CameraMetadata.CONTROL_AF_MODE_OFF;
import static android.hardware.camera2.CameraMetadata.CONTROL_CAPTURE_INTENT_MOTION_TRACKING;
import static android.hardware.camera2.CameraMetadata.CONTROL_CAPTURE_INTENT_VIDEO_RECORD;

public class JavaCamera {

    // Focus is pinned so the camera model the estimator assumes stays valid.
    // LENS_FOCUS_DISTANCE is a dioptre (1 / metres); 0 means infinity, while
    // 8.2 would be this device's 0.123 m hyperfocal distance. Both keep the
    // 1 m..10 m scenes we care about sharp, so infinity is used as the safer
    // target.
    private static final float FOCUS_DISTANCE_INFINITY = 0.0f;
    private static final String TAG = JavaCamera.class.getSimpleName();
    private HandlerThread threadHandler;
    private Handler cameraHandler;
    private String cameraID = "0";
    private CameraDevice camera;
    private CameraCaptureSession captureSession;
    private CaptureRequest.Builder captureBuilder;
    private List<ImageReader> imageReaders = new ArrayList<>();
    private CameraManager cameraManager;
    private CameraDevice.StateCallback openCallback;
    private volatile boolean cameraOpen;

    /**
     * 需要在open前调用，否则添加的reader无效，需要重启
     *
     * @param imageReader
     */
    public void addImageReader(ImageReader imageReader) {
        imageReaders.add(imageReader);
    }

    public synchronized boolean open(Context context, CameraDevice.StateCallback callback) {
        if (cameraOpen) {
            return true;
        }
        close();
        openCallback = callback;
        try {
            cameraManager = (CameraManager) context.getSystemService(Context.CAMERA_SERVICE);

            // check permissions
            if (ContextCompat.checkSelfPermission(context, Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
                return false;
            }
            initLooper();
            cameraOpen = true;
            // start up Camera (not the recording)
            cameraManager.openCamera(cameraID, cameraDeviceStateCallback, cameraHandler);
        } catch (CameraAccessException | IllegalArgumentException | SecurityException e) {
            Log.e(TAG, "Unable to open camera", e);
            close();
            return false;
        }
        return true;
    }

    public synchronized void close() {
        cameraOpen = false;
        if (captureSession != null) {
            captureSession.close();
            captureSession = null;
        }
        if (camera != null) {
            camera.close();
            camera = null;
        }
        if (threadHandler != null) {
            threadHandler.quitSafely();
            threadHandler = null;
            cameraHandler = null;
        }
    }

    /**
     * Starting separate thread to handle camera input
     */
    private void initLooper() {
        threadHandler = new HandlerThread("Camera2Thread");
        threadHandler.start();
        cameraHandler = new Handler(threadHandler.getLooper());
    }

    private CameraCaptureSession.StateCallback sessionStateCallback = new CameraCaptureSession.StateCallback() {
        @Override
        public void onConfigured(CameraCaptureSession session) {
            synchronized (JavaCamera.this) {
                if (!cameraOpen || camera == null || session.getDevice() != camera || captureBuilder == null) {
                    session.close();
                    return;
                }
                try {
                    captureSession = session;
                    session.setRepeatingRequest(captureBuilder.build(), null, cameraHandler);
                } catch (CameraAccessException | IllegalStateException e) {
                    e.printStackTrace();
                }
            }
        }

        @Override
        public void onConfigureFailed(CameraCaptureSession session) {

        }
    };

    private CameraDevice.StateCallback cameraDeviceStateCallback = new CameraDevice.StateCallback() {
        @Override
        public void onOpened(CameraDevice cameraDevice) {
            synchronized (JavaCamera.this) {
                if (!cameraOpen || cameraHandler == null
                        || Looper.myLooper() != cameraHandler.getLooper()) {
                    cameraDevice.close();
                    return;
                }
                camera = cameraDevice;
                try {
                    startCameraView(cameraDevice);
                } catch (CameraAccessException | IllegalArgumentException | IllegalStateException e) {
                    Log.e(TAG, "Unable to configure camera", e);
                    close();
                    return;
                }
                if (openCallback != null) {
                    openCallback.onOpened(cameraDevice);
                }
            }
        }

        @Override
        public void onDisconnected(CameraDevice camera) {
            synchronized (JavaCamera.this) {
                if (cameraHandler == null || Looper.myLooper() != cameraHandler.getLooper()) {
                    camera.close();
                    return;
                }
                if (JavaCamera.this.camera == camera || JavaCamera.this.camera == null) {
                    close();
                }
                camera.close();
                if (openCallback != null) {
                    openCallback.onDisconnected(camera);
                }
            }
        }

        @Override
        public void onError(CameraDevice camera, int error) {
            synchronized (JavaCamera.this) {
                if (cameraHandler == null || Looper.myLooper() != cameraHandler.getLooper()) {
                    camera.close();
                    return;
                }
                if (JavaCamera.this.camera == camera || JavaCamera.this.camera == null) {
                    close();
                }
                camera.close();
                if (openCallback != null) {
                    openCallback.onError(camera, error);
                }
            }
        }
    };

    /**
     * starts CameraView
     */
    private void startCameraView(CameraDevice camera) throws CameraAccessException {
        captureBuilder = camera.createCaptureRequest(CameraDevice.TEMPLATE_RECORD);

        captureBuilder.set(CaptureRequest.CONTROL_MODE, CameraMetadata.CONTROL_MODE_AUTO);
        captureBuilder.set(CaptureRequest.CONTROL_CAPTURE_INTENT,
                CONTROL_CAPTURE_INTENT_MOTION_TRACKING);
        captureBuilder.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE,
                CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF);
        captureBuilder.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE,
                CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_OFF);
        CameraCharacteristics characteristics =
                cameraManager.getCameraCharacteristics(camera.getId());
        int[] afModes = characteristics.get(CameraCharacteristics.CONTROL_AF_AVAILABLE_MODES);
        Range<Integer>[] fpsRanges = characteristics.get(
                CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES);
        if (fpsRanges != null) {
            for (Range<Integer> range : fpsRanges) {
                if (range.getLower() == 30 && range.getUpper() == 30) {
                    captureBuilder.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, range);
                    break;
                }
            }
        }
        // Pin focus and exposure so the intrinsics and the image noise floor
        // stay constant while the estimator runs.
        //
        // VINS projects features through a fixed intrinsic matrix (FX/FY/PX/PY
        // are compile-time constants). Continuous AF moves the lens and changes
        // the effective intrinsics, and auto exposure keeps changing which
        // corners survive goodFeaturesToTrack, so the solver ends up chasing an
        // observation that no longer matches its camera model.
        //
        // This device reports a single focal length (5.56 mm) with a hyperfocal
        // distance of only 0.123 m, so anything beyond ~12 cm is already sharp.
        // Capturing focus at infinity therefore costs nothing for the 1 m..10 m
        // scenes we care about. Guarded on capability so the request is not
        // rejected on hardware that lacks full manual control.
        if (supports(afModes, CONTROL_AF_MODE_OFF)) {
            captureBuilder.set(CaptureRequest.CONTROL_AF_MODE, CONTROL_AF_MODE_OFF);
            captureBuilder.set(CaptureRequest.LENS_FOCUS_DISTANCE, FOCUS_DISTANCE_INFINITY);
        } else {
            Log.w(TAG, "camera has no manual focus; leaving autofocus enabled");
            captureBuilder.set(CaptureRequest.CONTROL_AF_MODE, CONTROL_AF_MODE_CONTINUOUS_VIDEO);
        }
        // Exposure is deliberately left on auto. Pinning it was tried at
        // ISO 400 / 20 ms and the indoor image came out badly overexposed, which
        // blew out the corners, broke LK tracking and drove last_track_num to
        // zero until failureDetection reset the estimator in a loop. AE does not
        // touch the intrinsics, so it does not have to be frozen to keep the
        // camera model valid; if it is ever pinned again, read the value AE
        // actually settles on rather than guessing one.
        captureBuilder.set(CaptureRequest.CONTROL_AE_MODE, CONTROL_AE_MODE_ON);

        // White balance still tracks the scene. Fixing it too was tempting, but
        // the tracker works on greyscale and only needs *stable* contrast, which
        // a correctly converging AWB provides.
        captureBuilder.set(CaptureRequest.CONTROL_AWB_MODE, CameraMetadata.CONTROL_AWB_MODE_AUTO);

        //output Surface
        List<Surface> outputSurfaces = new ArrayList<>();

        // 将imageReaders全部放入渲染
        for (ImageReader imageReader : imageReaders) {
            captureBuilder.addTarget(imageReader.getSurface());
            outputSurfaces.add(imageReader.getSurface());
        }

        camera.createCaptureSession(outputSurfaces, sessionStateCallback, cameraHandler);
    }

    public CameraCharacteristics getCameraCharacteristics() throws CameraAccessException {
        final String cameraId = camera.getId();
        return cameraManager.getCameraCharacteristics(cameraId);
    }

    private static boolean supports(int[] modes, int wanted) {
        if (modes == null) {
            return false;
        }
        for (int mode : modes) {
            if (mode == wanted) {
                return true;
            }
        }
        return false;
    }
}
