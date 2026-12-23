package com.vell.vins;

import android.Manifest;
import android.app.Activity;
import android.content.ContentValues;
import android.content.Context;
import android.content.pm.PackageManager;
import android.graphics.Bitmap;
import android.graphics.ImageFormat;
import android.hardware.Sensor;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraDevice;
import android.location.GnssStatus;
import android.location.GpsSatellite;
import android.location.GpsStatus;
import android.location.LocationManager;
import android.media.Image;
import android.media.ImageReader;
import android.os.Build;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.SystemClock;
import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import androidx.core.app.ActivityCompat;
import androidx.core.content.ContextCompat;
import android.net.Uri;
import android.provider.MediaStore;
import android.util.Log;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.view.View;
import android.view.WindowInsets;
import android.widget.RelativeLayout;
import android.widget.ImageView;
import android.widget.TextView;
import android.widget.Toast;


import com.example.myapplication.R;

import org.opencv.android.Utils;
import org.opencv.core.Mat;
import org.opencv.imgproc.Imgproc;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileNotFoundException;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.util.Date;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public class JavaCameraActivity extends Activity {
    private static final String TAG = JavaCameraActivity.class.getSimpleName();
    private static final int PERMISSIONS_REQUEST_CODE = 12345;
    private final int imageWidth = 640;
    // The target camera exposes this 4:3 stream. Native code rotates it to 480x640.
    private final int imageHeight = 480;
    private ImageReader imageReader;
    private HandlerThread imageProcessingThread;
    private Handler imageProcessingHandler;
    private HandlerThread sensorProcessingThread;
    private Handler sensorProcessingHandler;
    private JavaCamera javaCamera;
    private Vins vins;
    private volatile boolean calibrationOn;
    private boolean resumed;
    private boolean locationSubscribed;
    private GnssStatus.Callback gnssCallback;
    private GpsStatus.Listener gpsStatusListener;
    private volatile boolean saveFrame = false;
    private File saveDir;
    private boolean useLocalImage = true;
    private long lastPreviewTimeNanos;
    private float mapAzimuth = 45f;
    private float mapElevation = 30f;
    private float mapDistance = 8f;
    private boolean showingMap;
    // The native feature tracker normally takes 3-6 ms on the target device.
    // Keep the preview close to the 30 FPS camera stream instead of imposing
    // the previous 12 FPS UI cap.
    private static final long PREVIEW_INTERVAL_NANOS = 33_000_000L;
    private final ImageReader.OnImageAvailableListener onImageAvailableListener = new ImageReader.OnImageAvailableListener() {
        /*
         *  The following method will be called every time an image is ready
         *  be sure to use method acquireNextImage() and then close(), otherwise, the display may STOP
         */
        @Override
        public void onImageAvailable(ImageReader reader) {
            // get the newest frame
            Image image = reader.acquireLatestImage();

            if (image == null) {
                return;
            }
//            Log.i(TAG,"get new image, height: " + image.getHeight() + " width: " + image.getWidth());
            final Mat originMat;
            try {
                originMat = ImageUtils.getMatFromImage(image);
            } catch (RuntimeException e) {
                Log.e(TAG, "Unable to decode Camera2 frame", e);
                image.close();
                return;
            }

            final long now = SystemClock.elapsedRealtimeNanos();
            final boolean updatePreview = now - lastPreviewTimeNanos >= PREVIEW_INTERVAL_NANOS;
            final Mat cameraMat = updatePreview ? originMat.clone() : null;

            final boolean mapRendered = vins != null &&
                    vins.recvImage(image.getTimestamp(), originMat, updatePreview, cameraMat);

            final boolean captureFrame = saveFrame;
            if (!updatePreview && !captureFrame) {
                originMat.release();
                image.close();
                return;
            }

            if (updatePreview) {
                lastPreviewTimeNanos = now;
            }
            final Bitmap originBitmap = Bitmap.createBitmap(image.getWidth(), image.getHeight(), Bitmap.Config.RGB_565);
            Imgproc.cvtColor(originMat, originMat, Imgproc.COLOR_BGR2RGB);
            Utils.matToBitmap(originMat, originBitmap);
            final Bitmap cameraBitmap;
            if (cameraMat != null) {
                cameraBitmap = Bitmap.createBitmap(image.getWidth(), image.getHeight(), Bitmap.Config.RGB_565);
                Imgproc.cvtColor(cameraMat, cameraMat, Imgproc.COLOR_BGR2RGB);
                Utils.matToBitmap(cameraMat, cameraBitmap);
                cameraMat.release();
            } else {
                cameraBitmap = null;
            }
            if (captureFrame) {
                try {
                    saveFrame = false;
                    if (!saveDir.exists()) {
                        saveDir.mkdirs();
                    }
                    File frameFile = new File(saveDir, String.format("%s.jpg", new Date().toString()));

                    originBitmap.compress(Bitmap.CompressFormat.JPEG, 100, new FileOutputStream(frameFile));
                } catch (FileNotFoundException e) {
                    e.printStackTrace();
                }
            }

            if (updatePreview) {
                final boolean tracking = VinsUtils.initSucess();
                final float[] calibration = calibrationOn ? VinsUtils.getOnlineCalibration() : null;
                final int initProgress = VinsUtils.getInitProgress();
                final int initFailures = VinsUtils.getInitFailureCount();
                final float[] pos = tracking ? VinsUtils.getLatestPosition() : null;
                final float[] ang = tracking ? VinsUtils.getLatestEulerAngles() : null;
                runOnUiThread(new Runnable() {
                    @Override
                    public void run() {
                        if (calibrationOn && calibration != null && calibration.length == 9)
                            showCalibration(calibration);
                        showingMap = mapRendered;
                        if (mapRendered) {
                            ((ImageView) findViewById(R.id.java_camera_view)).setImageBitmap(originBitmap);
                        }
                        ImageView cameraInset = findViewById(R.id.camera_inset);
                        if (cameraBitmap != null) {
                            cameraInset.setImageBitmap(cameraBitmap);
                        }
                        ((TextView) findViewById(R.id.tv_status)).setText(
                                !VinsUtils.isNativeReady() ? "VINS LIBRARY ERROR"
                                : tracking ? "TRACKING" : initFailures > 0
                                        ? String.format(Locale.US, "RETRYING (%d)", initFailures)
                                        : initProgress < 30 ? "COLLECTING IMU" : "INITIALIZING");
                        ((TextView) findViewById(R.id.tv_info)).setText(tracking
                                ? String.format(Locale.US,
                                "POS %+.2f %+.2f %+.2f   ANG %+.1f %+.1f %+.1f",
                                pos[0], pos[1], pos[2], ang[0], ang[1], ang[2])
                                : "POS -- -- --   ANG -- -- --");
                    }
                });
            }
            originMat.release();
            image.close();
        }
    };

    @Override
    protected void onCreate(@Nullable Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.act_java_camera);
        applySystemBarInsets();
        installMapGestures();
        File appStorage = getExternalFilesDir(null);
        if (appStorage == null) {
            appStorage = getFilesDir();
        }
        saveDir = new File(appStorage, "vins/capture");

        // to set the format of captured images and the maximum number of images that can be accessed in mImageReader
        imageProcessingThread = new HandlerThread("VinsImageProcessing");
        imageProcessingThread.start();
        imageProcessingHandler = new Handler(imageProcessingThread.getLooper());
        sensorProcessingThread = new HandlerThread("VinsSensorProcessing");
        sensorProcessingThread.start();
        sensorProcessingHandler = new Handler(sensorProcessingThread.getLooper());
        imageReader = ImageReader.newInstance(imageWidth, imageHeight, ImageFormat.YUV_420_888, 2);

        imageReader.setOnImageAvailableListener(onImageAvailableListener, imageProcessingHandler);

        javaCamera = new JavaCamera();
        javaCamera.addImageReader(imageReader);

        findViewById(R.id.save_image).setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                saveFrame = true;
            }
        });
        findViewById(R.id.record).setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                if (vins.slamRecorder.isRecording()) {
                    vins.slamRecorder.stopRecord();
                    Toast.makeText(JavaCameraActivity.this,
                            "正在保存到 下载/VINS", Toast.LENGTH_LONG).show();
                } else {
                    vins.slamRecorder.startRecord();
                    Toast.makeText(JavaCameraActivity.this,
                            "录制开始，完成后保存到 下载/VINS",
                            Toast.LENGTH_LONG).show();
                }
                ((TextView) v).setText(vins.slamRecorder.isRecording() ? "停止" : "录像");
            }
        });
        findViewById(R.id.export_scan).setOnClickListener(this::exportScan);
        findViewById(R.id.online_calibration).setOnClickListener(v -> {
            TextView status = findViewById(R.id.online_calibration_status);
            if (!VinsUtils.setOnlineCalibration(!calibrationOn)) {
                status.setVisibility(View.VISIBLE);
                status.setText("相机尚未就绪");
                return;
            }
            calibrationOn = !calibrationOn;
            ((TextView)v).setText(calibrationOn ? "结束外参估计" : "外参在线估计");
            status.setVisibility(calibrationOn ? View.VISIBLE : View.GONE);
            if (calibrationOn) status.setText("转动手机，屏幕或背景保持不动");
        });
        vins = new Vins();

        subscribeToImuUpdates(vins, SensorManager.SENSOR_DELAY_FASTEST);
        requestMissingPermissions();
    }

    private void installMapGestures() {
        ScaleGestureDetector scale = new ScaleGestureDetector(this,
                new ScaleGestureDetector.SimpleOnScaleGestureListener() {
                    @Override
                    public boolean onScale(ScaleGestureDetector detector) {
                        mapDistance = Math.max(1f, Math.min(60f,
                                mapDistance / detector.getScaleFactor()));
                        updateMapCamera();
                        return true;
                    }
                });
        scale.setQuickScaleEnabled(false);
        findViewById(R.id.java_camera_view).setOnTouchListener(new View.OnTouchListener() {
            private float lastX;
            private float lastY;
            private boolean dragging;

            @Override
            public boolean onTouch(View view, MotionEvent event) {
                if (!showingMap) {
                    dragging = false;
                    return false;
                }
                scale.onTouchEvent(event);
                switch (event.getActionMasked()) {
                    case MotionEvent.ACTION_DOWN:
                        lastX = event.getX();
                        lastY = event.getY();
                        dragging = true;
                        break;
                    case MotionEvent.ACTION_POINTER_DOWN:
                    case MotionEvent.ACTION_UP:
                    case MotionEvent.ACTION_CANCEL:
                        dragging = false;
                        break;
                    case MotionEvent.ACTION_MOVE:
                        if (event.getPointerCount() == 1) {
                            float x = event.getX();
                            float y = event.getY();
                            if (dragging) {
                                mapAzimuth = (mapAzimuth + 180f * (x - lastX) / view.getWidth()) % 360f;
                                mapElevation = Math.max(-80f, Math.min(85f,
                                        mapElevation + 140f * (y - lastY) / view.getHeight()));
                                updateMapCamera();
                            }
                            lastX = x;
                            lastY = y;
                            dragging = true;
                        }
                        break;
                    default:
                        break;
                }
                return true;
            }
        });
    }

    private void updateMapCamera() {
        VinsUtils.setMapCamera(mapAzimuth, mapElevation, mapDistance);
    }

    private void exportScan(View button) {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) {
            Toast.makeText(this, "点云导出需要 Android 10 或更高版本", Toast.LENGTH_SHORT).show();
            return;
        }
        String[] csv = com.example.myapplication.BuildConfig.SCAN_PAIRS ? new String[1] : null;
        float[] points = VinsUtils.getScanVertices(csv);
        if (points.length == 0) {
            Toast.makeText(this, "还没有可导出的点云", Toast.LENGTH_SHORT).show();
            return;
        }
        button.setEnabled(false);
        new Thread(() -> {
            long stamp = System.currentTimeMillis();
            boolean saved = saveScanToDownloads(points, stamp, null);
            if (saved && csv != null && (csv[0] == null || !saveScanToDownloads(null, stamp, csv[0]))) {
                Log.w(TAG, "Pair audit export failed, original PLY retained");
            }
            String message = saved
                    ? "点云已保存到 下载/VINS" : "点云导出失败";
            runOnUiThread(() -> {
                button.setEnabled(true);
                Toast.makeText(this, message, Toast.LENGTH_SHORT).show();
            });
        }, "VinsScanExport").start();
    }

    @androidx.annotation.RequiresApi(Build.VERSION_CODES.Q)
    private boolean saveScanToDownloads(float[] points, long stamp, String csv) {
        ContentValues values = new ContentValues();
        values.put(MediaStore.MediaColumns.DISPLAY_NAME, csv == null ? "VINS_scan_" + stamp + ".ply" : "VINS_pairs_" + stamp + ".csv");
        values.put(MediaStore.MediaColumns.MIME_TYPE, csv == null ? "application/octet-stream" : "text/csv");
        values.put(MediaStore.MediaColumns.RELATIVE_PATH, Environment.DIRECTORY_DOWNLOADS + "/VINS");
        values.put(MediaStore.MediaColumns.IS_PENDING, 1);
        Uri uri = null;
        try {
            uri = getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, values);
            if (uri == null) {
                return false;
            }
            try (OutputStream output = getContentResolver().openOutputStream(uri)) {
                if (output == null) {
                    throw new IOException("Unable to open PLY output");
                }
                try (BufferedWriter writer = new BufferedWriter(
                        new OutputStreamWriter(output, StandardCharsets.US_ASCII))) {
                    if (csv != null) writer.write(csv);
                    else ScanPly.write(writer, points, com.example.myapplication.BuildConfig.SCAN_SOURCES);
                }
            }
            ContentValues published = new ContentValues();
            published.put(MediaStore.MediaColumns.IS_PENDING, 0);
            if (getContentResolver().update(uri, published, null, null) == 0) {
                throw new IOException("Unable to publish PLY");
            }
            return true;
        } catch (IOException | RuntimeException e) {
            Log.e(TAG, "Unable to export scan", e);
            if (uri != null) {
                try {
                    getContentResolver().delete(uri, null, null);
                } catch (RuntimeException cleanupError) {
                    Log.w(TAG, "Unable to remove incomplete PLY", cleanupError);
                }
            }
            return false;
        }
    }

    private void showCalibration(float[] data) {
        TextView status = findViewById(R.id.online_calibration_status);
        int count = (int)data[1];
        String detail;
        switch ((int)data[0]) {
            case 0: detail = "外参估计未启动"; break;
            case 2: detail = "画面跟踪不稳或与 IMU 不符"; break;
            case 3: detail = "正在收集有效转动"; break;
            case 4: detail = "转动方向太单一，换一个方向"; break;
            case 5: detail = "候选不一致，保留现用旋转"; break;
            case 6: detail = String.format(Locale.US,
                    "发现旋转候选 %.1f°\n验证误差 %.2f° → %.2f°\n尚未应用", data[2], data[3], data[4]); break;
            case 7: detail = "候选无明显改善，保留现值"; break;
            default: detail = "转动手机，屏幕或背景保持不动";
        }
        status.setText(detail + "\n有效片段 " + count + "（至少 15）\n平移外参未估计");
    }

    private void applySystemBarInsets() {
        final View root = findViewById(android.R.id.content);
        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override
            public WindowInsets onApplyWindowInsets(View view, WindowInsets insets) {
                updateHudMargins(R.id.left_hud, insets);
                updateHudMargins(R.id.right_hud, insets);
                updateBottomHudMargin(insets.getSystemWindowInsetBottom());
                return insets;
            }
        });
        root.requestApplyInsets();
    }

    private void updateHudMargins(int id, WindowInsets insets) {
        View hud = findViewById(id);
        RelativeLayout.LayoutParams params = (RelativeLayout.LayoutParams) hud.getLayoutParams();
        params.topMargin = insets.getSystemWindowInsetTop();
        params.bottomMargin = insets.getSystemWindowInsetBottom();
        hud.setLayoutParams(params);
    }

    private void updateBottomHudMargin(int inset) {
        View hud = findViewById(R.id.bottom_hud);
        RelativeLayout.LayoutParams params = (RelativeLayout.LayoutParams) hud.getLayoutParams();
        params.bottomMargin = inset;
        hud.setLayoutParams(params);
    }

    @Override
    protected void onResume() {
        super.onResume();
        resumed = true;
        startCamera();
        subscribeToLocationUpdates();
    }

    private void startCamera() {
        javaCamera.open(this, new CameraDevice.StateCallback() {
            @Override
            public void onOpened(CameraDevice camera) {
                try {
                    vins.init(JavaCameraActivity.this, javaCamera.getCameraCharacteristics());
                    runOnUiThread(() -> {
                        if (resumed) updateMapCamera();
                    });
                } catch (CameraAccessException e) {
                    e.printStackTrace();
                }
            }

            @Override
            public void onDisconnected(CameraDevice camera) {

            }

            @Override
            public void onError(CameraDevice camera, int error) {

            }
        });
    }

    @Override
    protected void onPause() {
        if (calibrationOn) {
            VinsUtils.setOnlineCalibration(false);
            calibrationOn = false;
            ((TextView)findViewById(R.id.online_calibration)).setText("外参在线估计");
            findViewById(R.id.online_calibration_status).setVisibility(View.GONE);
        }
        resumed = false;
        showingMap = false;
        mapAzimuth = 45f;
        mapElevation = 30f;
        mapDistance = 8f;
        unsubscribeFromLocationUpdates();
        javaCamera.close();
        if (vins != null && vins.slamRecorder.isRecording()) {
            vins.slamRecorder.stopRecord();
            ((TextView) findViewById(R.id.record)).setText("录像");
        }
        VinsUtils.shutdown();
        super.onPause();
    }

    @Override
    protected void onDestroy() {
        if (imageReader != null) {
            imageReader.close();
        }
        if (imageProcessingThread != null) {
            imageProcessingThread.quitSafely();
        }
        SensorManager sensorManager = (SensorManager) getSystemService(Context.SENSOR_SERVICE);
        sensorManager.unregisterListener(vins);
        if (sensorProcessingThread != null) {
            sensorProcessingThread.quitSafely();
        }
        super.onDestroy();
    }

    private boolean hasPermission(String permission) {
        return ContextCompat.checkSelfPermission(this, permission)
                == PackageManager.PERMISSION_GRANTED;
    }

    private void requestMissingPermissions() {
        List<String> permissions = new ArrayList<>();
        if (!hasPermission(Manifest.permission.CAMERA)) {
            permissions.add(Manifest.permission.CAMERA);
        }
        if (!hasPermission(Manifest.permission.ACCESS_FINE_LOCATION)) {
            permissions.add(Manifest.permission.ACCESS_FINE_LOCATION);
            permissions.add(Manifest.permission.ACCESS_COARSE_LOCATION);
        }
        if (!permissions.isEmpty()) {
            ActivityCompat.requestPermissions(this, permissions.toArray(new String[0]),
                    PERMISSIONS_REQUEST_CODE);
        }
    }

    @Override
    public void onRequestPermissionsResult(int requestCode,
                                           @NonNull String[] permissions,
                                           @NonNull int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode == PERMISSIONS_REQUEST_CODE && resumed) {
            startCamera();
            subscribeToLocationUpdates();
        }
    }

    private void subscribeToImuUpdates(SensorEventListener listener, int delay) {
        final SensorManager sm = (SensorManager) getSystemService(Context.SENSOR_SERVICE);
        Sensor gyroscope = sm.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
        Sensor accelerometer = sm.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
        if (gyroscope != null) {
            sm.registerListener(listener, gyroscope, delay, sensorProcessingHandler);
        }
        if (accelerometer != null) {
            sm.registerListener(listener, accelerometer, delay, sensorProcessingHandler);
        }
    }

    private void subscribeToLocationUpdates() {
        if (locationSubscribed) {
            return;
        }
        boolean fine = hasPermission(Manifest.permission.ACCESS_FINE_LOCATION);
        boolean coarse = hasPermission(Manifest.permission.ACCESS_COARSE_LOCATION);
        if (!fine && !coarse) {
            return;
        }

        LocationManager manager = (LocationManager) getSystemService(LOCATION_SERVICE);
        try {
            String provider = fine && manager.getAllProviders().contains(LocationManager.GPS_PROVIDER)
                    ? LocationManager.GPS_PROVIDER : LocationManager.NETWORK_PROVIDER;
            if (manager.getAllProviders().contains(provider)) {
                manager.requestLocationUpdates(provider, 20, 0.01f, vins);
                locationSubscribed = true;
            }
            if (fine) {
                registerGnssStatusListener(manager);
            }
        } catch (SecurityException e) {
            Log.w(TAG, "Location permission unavailable", e);
        }
    }

    private void unsubscribeFromLocationUpdates() {
        LocationManager manager = (LocationManager) getSystemService(LOCATION_SERVICE);
        if (locationSubscribed) {
            manager.removeUpdates(vins);
            locationSubscribed = false;
        }
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.N && gnssCallback != null) {
            manager.unregisterGnssStatusCallback(gnssCallback);
            gnssCallback = null;
        }
        if (gpsStatusListener != null) {
            manager.removeGpsStatusListener(gpsStatusListener);
            gpsStatusListener = null;
        }
    }

    @android.annotation.SuppressLint("MissingPermission")
    private void registerGnssStatusListener(LocationManager manager) {
        // The caller checks fine location and handles permission changes during registration.
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.N) {
            if (gnssCallback == null) {
                GnssStatus.Callback callback = new GnssStatus.Callback() {
                    @Override
                    public void onSatelliteStatusChanged(GnssStatus status) {
                        updateGpsSatelliteCount(status.getSatelliteCount());
                    }
                };
                if (manager.registerGnssStatusCallback(callback)) {
                    gnssCallback = callback;
                }
            }
            return;
        }

        if (gpsStatusListener == null) {
            GpsStatus.Listener listener = event -> {
                if (event != GpsStatus.GPS_EVENT_SATELLITE_STATUS
                        || !hasPermission(Manifest.permission.ACCESS_FINE_LOCATION)) {
                    return;
                }
                try {
                    GpsStatus status = manager.getGpsStatus(null);
                    int count = 0;
                    if (status != null) {
                        for (GpsSatellite satellite : status.getSatellites()) {
                            count++;
                        }
                    }
                    updateGpsSatelliteCount(count);
                } catch (SecurityException e) {
                    Log.w(TAG, "GPS status permission unavailable", e);
                }
            };
            if (manager.addGpsStatusListener(listener)) {
                gpsStatusListener = listener;
            }
        }
    }

    private void updateGpsSatelliteCount(final int count) {
        runOnUiThread(new Runnable() {
            @Override
            public void run() {
                ((TextView) findViewById(R.id.tv_gps_info)).setText("gps num: " + count);
            }
        });
    }

    static {
        System.loadLibrary("opencv_java3");
    }
}
