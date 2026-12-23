#include "Rectify.hpp"
//
// Created by vell on 19-2-23.
//
#include "android_wrapper.h"

#include <mutex>

namespace {
std::mutex lifecycleMutex;
}

extern "C"
JNIEXPORT void JNICALL
Java_com_vell_vins_VinsUtils_nativeRecvImu(JNIEnv *env, jclass type, jdouble timeSec, jdouble ax,
                                     jdouble ay, jdouble az, jdouble gx, jdouble gy, jdouble gz) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    if (inited) {
        ImuPtr imu_msg(new IMU_MSG());
        imu_msg->header = timeSec;
        imu_msg->acc << ax, ay, az;
        imu_msg->gyr << gx, gy, gz;
        viewControllerGlobal->recv_imu(imu_msg);
    }
}

extern "C"
JNIEXPORT jboolean JNICALL
Java_com_vell_vins_VinsUtils_nativeRecvImage(JNIEnv *env, jclass type, jdouble timeS, jlong rgbaPtr,
                                              jboolean renderPreview, jlong featurePreviewPtr) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    if (inited) {
        cv::Mat &cameraFrame = *(cv::Mat *) rgbaPtr;
        Mat rotatedCameraFrame;
        Mat rotatedFeaturePreview;
        if (cameraFrame.size() != cv::Size(640,480)) return JNI_FALSE;
        cv::rotate(k90::rectify(cameraFrame), rotatedCameraFrame, cv::ROTATE_90_CLOCKWISE);
        viewControllerGlobal->processImage(rotatedCameraFrame, timeS, false, renderPreview,
                                           featurePreviewPtr != 0 ? &rotatedFeaturePreview : nullptr);
        if (featurePreviewPtr != 0 && !rotatedFeaturePreview.empty()) {
            cv::Mat &featurePreview = *(cv::Mat *) featurePreviewPtr;
            Mat previewLandscape;
            cv::rotate(rotatedFeaturePreview, previewLandscape, cv::ROTATE_90_COUNTERCLOCKWISE);
            if (previewLandscape.size() != featurePreview.size()) {
                cv::resize(previewLandscape, previewLandscape, featurePreview.size());
            }
            previewLandscape.copyTo(featurePreview);
        }
        Mat preview;
        cv::rotate(rotatedCameraFrame, preview, cv::ROTATE_90_COUNTERCLOCKWISE);
        if (preview.type() == cameraFrame.type()) {
            // The 3D trajectory renderer outputs 640x360 while Camera2 supplies
            // 640x480. Return the rendered map instead of silently discarding it.
            if (preview.size() != cameraFrame.size()) {
                cv::resize(preview, preview, cameraFrame.size(), 0, 0, cv::INTER_LINEAR);
            }
            preview.copyTo(cameraFrame);
        } else {
            LOGE("Preview type mismatch: rendered=%d camera=%d", preview.type(),
                 cameraFrame.type());
        }
        return viewControllerGlobal->lastFrameIsMap() ? JNI_TRUE : JNI_FALSE;
    }
    return JNI_FALSE;
}

extern "C"
JNIEXPORT void JNICALL
Java_com_vell_vins_VinsUtils_nativeRecvGPS(JNIEnv *env, jclass type, jdouble timeSec, jdouble latitude,
                                     jdouble longitude, jdouble altitude, jdouble posAccuracy) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    if (inited) {
        if (viewControllerGlobal->globalOptimization != nullptr) {
            viewControllerGlobal->globalOptimization->inputGPS(timeSec, latitude, longitude,
                                                               altitude, posAccuracy);
        }
    }

}

extern "C"
JNIEXPORT void JNICALL
Java_com_vell_vins_VinsUtils_nativeInit(JNIEnv *env, jclass type, jstring configPath_, jboolean pairs) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    const char *configPath = env->GetStringUTFChars(configPath_, 0);
    if (!inited) {
        viewControllerGlobal = std::unique_ptr<ViewController>(new ViewController);
        LOGI("Successfully created Viewcontroller Object");

        if (configPath != nullptr && configPath[0] != '\0') {
            viewControllerGlobal->setConfigDir(configPath);
        }

        viewControllerGlobal->testMethod();

        // startup method of ViewController
        viewControllerGlobal->enablePairs(pairs==JNI_TRUE);
        viewControllerGlobal->viewDidLoad();
        inited = true;
    }
    env->ReleaseStringUTFChars(configPath_, configPath);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_vell_vins_VinsUtils_nativeShutdown(JNIEnv *env, jclass type) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    if (!inited) {
        return;
    }
    inited = false;
    viewControllerGlobal.reset();
}

extern "C"
JNIEXPORT void JNICALL
Java_com_vell_vins_VinsUtils_nativeStartCameraPoseRecording(JNIEnv *, jclass) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    if (inited) viewControllerGlobal->startCameraPoseRecording();
}

extern "C"
JNIEXPORT jdoubleArray JNICALL
Java_com_vell_vins_VinsUtils_nativeFinishCameraPoseRecording(JNIEnv *env, jclass) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    const auto poses = inited ? viewControllerGlobal->finishCameraPoseRecording()
                              : std::vector<double>{};
    const auto count = static_cast<jsize>(poses.size());
    jdoubleArray result = env->NewDoubleArray(count);
    if (result && count) env->SetDoubleArrayRegion(result, 0, count, poses.data());
    return result;
}

extern "C"
JNIEXPORT jfloatArray JNICALL
Java_com_vell_vins_VinsUtils_nativeGetLatestPosition(JNIEnv *env, jclass type) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    Vector3f pos = Vector3f::Zero();
    if (inited) {
        pos = viewControllerGlobal->getLatestScanPosition();
    }
    jfloat posJ[3] = {
            pos(0), pos(1), pos(2)
    };
    jfloatArray ret = env->NewFloatArray(3);
    env->SetFloatArrayRegion(ret, 0, 3, posJ);
    return ret;
}

extern "C"
JNIEXPORT jfloatArray JNICALL
Java_com_vell_vins_VinsUtils_nativeGetLatestRotation(JNIEnv *env, jclass type) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);

    Matrix3f rot = Matrix3f::Identity();
    if (inited) {
        const Matrix3f correction = Utility::ypr2R(Vector3d(0.0, 90.0, 0.0)).cast<float>();
        rot = viewControllerGlobal->getLatestScanRotation() * correction;
    }
    jfloat posJ[9] = {
            rot(0, 0), rot(0, 1), rot(0, 2),
            rot(1, 0), rot(1, 1), rot(1, 2),
            rot(2, 0), rot(2, 1), rot(2, 2)
    };
    jfloatArray ret = env->NewFloatArray(9);
    env->SetFloatArrayRegion(ret, 0, 9, posJ);
    return ret;
}

extern "C"
JNIEXPORT jfloatArray JNICALL
Java_com_vell_vins_VinsUtils_nativeGetLatestEulerAngles(JNIEnv *env, jclass type) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);

    Matrix3f rot = Matrix3f::Identity();
    if (inited) {
        const Matrix3f correction = Utility::ypr2R(Vector3d(0.0, 90.0, 0.0)).cast<float>();
        rot = viewControllerGlobal->getLatestScanRotation() * correction;
    }
    Vector3d angles = Utility::R2ypr(rot.cast<double>());
    jfloat retJ[3] = {
            static_cast<jfloat>(angles(0)),
            static_cast<jfloat>(angles(1)),
            static_cast<jfloat>(angles(2))
    };
    jfloatArray ret = env->NewFloatArray(3);
    env->SetFloatArrayRegion(ret, 0, 3, retJ);
    return ret;
}

extern "C"
JNIEXPORT jboolean JNICALL
Java_com_vell_vins_VinsUtils_nativeInitSucess(JNIEnv *env, jclass type) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    if (inited) {
        return (jboolean) viewControllerGlobal->initSucess();
    }
    return (jboolean) false;
}

extern "C"
JNIEXPORT jint JNICALL
Java_com_vell_vins_VinsUtils_nativeGetInitProgress(JNIEnv *env, jclass type) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    return inited ? static_cast<jint>(viewControllerGlobal->getInitProcess()) : 0;
}

extern "C"
JNIEXPORT jint JNICALL
Java_com_vell_vins_VinsUtils_nativeGetInitFailureCount(JNIEnv *env, jclass type) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    return inited ? static_cast<jint>(viewControllerGlobal->getInitFailureCount()) : 0;
}

extern "C"
JNIEXPORT void JNICALL
Java_com_vell_vins_VinsUtils_nativeEnableAR(JNIEnv *env, jclass type, jboolean isAR) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    if (inited) {
        viewControllerGlobal->enableAR(isAR);
    }
}

extern "C"
JNIEXPORT jfloatArray JNICALL
Java_com_vell_vins_VinsUtils_nativeGetLatestGroundCenter(JNIEnv *env, jclass type) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    Vector3f pos = Vector3f::Zero();
    if (inited) {
        pos = viewControllerGlobal->getLatestGroundCenter();
    }
    jfloat posJ[3] = {
            pos(0), pos(1), pos(2)
    };
    jfloatArray ret = env->NewFloatArray(3);
    env->SetFloatArrayRegion(ret, 0, 3, posJ);
    return ret;
}

extern "C"
JNIEXPORT jfloatArray JNICALL
Java_com_vell_vins_VinsUtils_nativeGetLatestGPS(JNIEnv *env, jclass type) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    double latitude = 0.0;
    double longitude = 0.0;
    double altitude = 0.0;
    if (inited && viewControllerGlobal->globalOptimization != nullptr) {
        Vector3d pos = viewControllerGlobal->getLatestPosition().cast<double>();
        viewControllerGlobal->globalOptimization->XYZ2GPS(pos.data(), latitude, longitude, altitude);
    }
    jfloat posJ[3] = {
            (float) latitude, (float) longitude, (float) altitude
    };
    jfloatArray ret = env->NewFloatArray(3);
    env->SetFloatArrayRegion(ret, 0, 3, posJ);
    return ret;

}

extern "C"
JNIEXPORT jfloatArray JNICALL
Java_com_vell_vins_VinsUtils_nativeGetScanVertices(JNIEnv *env, jclass type, jboolean sources, jobjectArray csv) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    PairAudit snapshot;
    const auto points = inited ? viewControllerGlobal->getScanVertices(sources == JNI_TRUE,
            csv ? &snapshot : nullptr) : std::vector<float>();
    if (csv && snapshot.enabled) {
        jstring data=env->NewStringUTF(snapshot.csv().c_str());
        if (!data) return nullptr;
        env->SetObjectArrayElement(csv,0,data);
        env->DeleteLocalRef(data);
    }
    const auto length = static_cast<jsize>(points.size());
    jfloatArray result = env->NewFloatArray(length);
    if (result != nullptr && length > 0) {
        env->SetFloatArrayRegion(result, 0, length, points.data());
    }
    return result;
}

extern "C"
JNIEXPORT void JNICALL
Java_com_vell_vins_VinsUtils_nativeSetMapCamera(JNIEnv *, jclass, jfloat azimuth,
                                               jfloat elevation, jfloat distance) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    if (inited) {
        viewControllerGlobal->virtualCamAzimuth = azimuth;
        viewControllerGlobal->virtualCamElevation = elevation;
        viewControllerGlobal->virtualCamDistance = distance;
    }
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_vell_vins_VinsUtils_nativeSetOnlineCalibration(JNIEnv*, jclass, jboolean enable) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    if (!inited) return JNI_FALSE;
    viewControllerGlobal->setOnlineCalibration(enable == JNI_TRUE);
    return JNI_TRUE;
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_com_vell_vins_VinsUtils_nativeGetOnlineCalibration(JNIEnv* env, jclass) {
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    const std::array<float,9> v = inited ? viewControllerGlobal->onlineCalibrationState() : std::array<float,9>{};
    auto ret = env->NewFloatArray(static_cast<jsize>(v.size()));
    if(ret)env->SetFloatArrayRegion(ret,0,static_cast<jsize>(v.size()),v.data());
    return ret;
}
