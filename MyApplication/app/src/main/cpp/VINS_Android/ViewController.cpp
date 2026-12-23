#include "ViewController.hpp"

#include <cmath>
#include <opencv2/video/tracking.hpp>
#include <opencv2/core/eigen.hpp>

namespace {
constexpr float kScanVoxelSize = 0.04f;
constexpr size_t kMaxScanPoints = 24000;
constexpr size_t kMaxSupplementaryPoints = 20000;
constexpr int kScanTrackCount = 600;
constexpr double kScanTrackInterval = 0.16;
constexpr double kMinimumScanParallax = 0.99966;

std::array<int, 3> scanVoxel(const Vector3f &point) {
    return {{static_cast<int>(std::floor(point.x() / kScanVoxelSize)),
             static_cast<int>(std::floor(point.y() / kScanVoxelSize)),
             static_cast<int>(std::floor(point.z() / kScanVoxelSize))}};
}

bool solveCameraPose(const vector<cv::Point3f> &points, const vector<cv::Point2f> &pixels,
                     Matrix3d &camera_from_world, Vector3d &camera_translation,
                     size_t &inlier_count) {
    constexpr size_t min_inliers = 15;
    if (points.size() < min_inliers || points.size() != pixels.size()) {
        return false;
    }
    cv::Mat rotation_vector, translation_vector, inliers, rotation_matrix;
    try {
        if (!cv::solvePnPRansac(points, pixels, cv::Mat::eye(3, 3, CV_64F), cv::noArray(),
                               rotation_vector, translation_vector, false, 100,
                               3.0 / FOCUS_LENGTH_X, 0.995, inliers, cv::SOLVEPNP_EPNP) ||
            inliers.total() < min_inliers || 2 * inliers.total() < points.size()) {
            return false;
        }
        vector<cv::Point2f> inlier_pixels;
        for (size_t i = 0; i < inliers.total(); ++i) {
            inlier_pixels.push_back(pixels[inliers.at<int>(static_cast<int>(i))]);
        }
        vector<cv::Point2f> hull;
        cv::convexHull(inlier_pixels, hull);
        if (hull.size() < 3 || cv::contourArea(hull) < 0.015) {
            return false;
        }
        cv::Rodrigues(rotation_vector, rotation_matrix);
    } catch (const cv::Exception &e) {
        LOGE("Scan pose estimation failed: %s", e.what());
        return false;
    }
    cv::cv2eigen(rotation_matrix, camera_from_world);
    cv::cv2eigen(translation_vector, camera_translation);
    inlier_count = inliers.total();
    return camera_from_world.allFinite() && camera_translation.allFinite();
}
}

ViewController *ViewController::instance = nullptr;
ASensorEventQueue *ViewController::accelerometerEventQueue = nullptr;
ASensorEventQueue *ViewController::gyroscopeEventQueue = nullptr;

NSTimeInterval ViewController::systemUptime() {
    struct timespec time;
    clock_gettime(CLOCK_BOOTTIME, &time);
    return time.tv_sec + time.tv_nsec / 1000000.0f;
}

ViewController::ViewController() {
    LOGI("ViewController Constructor");
    this->instance = this;
}

ViewController::~ViewController() {
    LOGI("ViewController Destructor");
    shutdown();
    delete globalOptimization;
}

void ViewController::shutdown() {
    {
        std::lock_guard<std::mutex> lock(m_buf);
        mainLoop_isCancelled = true;
    }
    saveData_isCancelled = true;
    loop_thread_isCancelled = true;
    globalLoopThread_isCancelled = true;
    con.notify_all();

    if (mainLoop.joinable()) mainLoop.join();
    if (saveData.joinable()) saveData.join();
    if (loop_thread.joinable()) loop_thread.join();
    if (globalLoopThread.joinable()) globalLoopThread.join();
}

void ViewController::viewDidLoad() {
//- (void)viewDidLoad {
//[super viewDidLoad];

    /*******************************************Camera setup*******************************************/
    //TODO: Android Video Camera // videoCamera = [[CvVideoCamera alloc] initWithParentView:imageView];
    /*
    self.videoCamera.delegate = self; // -> processImage Method
    self.videoCamera.defaultAVCaptureDevicePosition = AVCaptureDevicePositionBack;

    self.videoCamera.defaultAVCaptureVideoOrientation = AVCaptureVideoOrientationPortrait;
    self.videoCamera.defaultAVCaptureSessionPreset = AVCaptureSessionPreset640x480;
#ifdef DATA_EXPORT
    self.videoCamera.defaultFPS = 1;
#else
    self.videoCamera.defaultFPS = 30;
#endif
    */
    isCapturing = false;

//        CameraUtils.setExposureOffset(-1.0f); // [CameraUtils setExposureOffset: -1.0f];
    //TODO: [videoCamera start];

    /***************************************UI configuration*****************************************/
//        UIPanGestureRecognizer *resultPanGestureRecognizer = [[UIPanGestureRecognizer alloc] initWithTarget:self action:@selector(handlePan:)];
//        resultPanGestureRecognizer.minimumNumberOfTouches = 1;
//        resultPanGestureRecognizer.maximumNumberOfTouches = 2;
//        [self.imageView addGestureRecognizer:resultPanGestureRecognizer];
//    
//        UIPinchGestureRecognizer *resultPinchGestureRecognizer = [[UIPinchGestureRecognizer alloc] initWithTarget:self action:@selector(handlePinch:)];
//        [self.imageView addGestureRecognizer:resultPinchGestureRecognizer];
//    
//        UITapGestureRecognizer *resultTapGestureRecognizer = [[UITapGestureRecognizer alloc] initWithTarget:self action:@selector(handleTap:)];
//        [self.imageView addGestureRecognizer:resultTapGestureRecognizer];
//    
//        UILongPressGestureRecognizer *resultLongPressGestureRecognizer = [[UILongPressGestureRecognizer alloc] initWithTarget:self action:@selector(handleLongPress:)];
//        [self.imageView addGestureRecognizer:resultLongPressGestureRecognizer];

    if (!feature_tracker)
        feature_tracker = new FeatureTracker();
    if (!clahe) {
        clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
    }

    //give projection variance
    vins.setIMUModel();

    //UI
//        _loopButton.layer.zPosition = 1;
//        _reinitButton.layer.zPosition = 1;
//        alertView = [[UIAlertView alloc]initWithTitle:@"WARN" message:@"please wait for vocabulary loading!"
//        delegate:self cancelButtonTitle:@"confirm" otherButtonTitles:@"cancel", nil];
//    
//        indicator = [[UIActivityIndicatorView alloc] initWithActivityIndicatorStyle:UIActivityIndicatorViewStyleWhiteLarge];
//        indicator.center = CGPointMake(self.imageView.frame.size.width * 0.5, self.imageView.frame.size.height * 0.22);
//        indicator.color = [UIColor darkGrayColor];
//        [indicator startAnimating];
//        [self.view addSubview:indicator];

    /****************************************Init all the thread****************************************/
//        _condition=[[NSCondition alloc] init];
    mainLoop = std::thread(&ViewController::run, this);
    // TODO: move further down
    // mainLoop=[[NSThread alloc]initWithTarget:self selector:@selector(run) object:nil];
    // [mainLoop setName:@"mainLoop"];

    saveData = std::thread(&ViewController::saveDataLoop, this);
    // TODO: move further down
//        saveData=[[NSThread alloc]initWithTarget:self selector:@selector(saveData) object:nil];
//        [saveData setName:@"saveData"];

    if (LOOP_CLOSURE) {
        //loop closure thread
        loop_thread = std::thread(&ViewController::loopDetectionLoop, this); /*
            loop_thread = [[NSThread alloc]initWithTarget:self selector:@selector(loop_thread) object:nil];
            [loop_thread setName:@"loop_thread"];
            [loop_thread start];*/

        globalLoopThread = std::thread(&ViewController::globalPoseGraphLoop, this); /*
            globalLoopThread=[[NSThread alloc]initWithTarget:self selector:@selector(globalLoopThread) object:nil];
            [globalLoopThread setName:@"globalLoopThread"];
            [globalLoopThread start];*/
    }

    if (GLOBAL_OPTIMISE) {
        LOGI("GLOBAL_OPTIMISE true");
        globalOptimization = new GlobalOptimization();
    }

    /************************************Device and iOS version check************************************/
    bool deviceCheck = setGlobalParam(deviceName());
    if (!deviceCheck) {
        LOGE("Device not supported");
    }
    vins.setExtrinsic();
    vins.setIMUModel();
    featuretracker.vins_pnp.setExtrinsic();
    featuretracker.vins_pnp.setIMUModel();
    bool versionCheck = iosVersion();

    /*********************************************Start VINS*******************************************/
    if (versionCheck && deviceCheck) {
        // 使用java端传入的imu
//        imuStartUpdate(); // [self imuStartUpdate];
        isCapturing = true;
        // TODO: Move mainLoopInit here
        // [mainLoop start]; 
        // TODO: init ASensorManager motionManager = [[CMMotionManager alloc] init];
        frameSize = cv::Size(videoWidth,
                             videoHeight); // frameSize = cv::Size(videoCamera.imageWidth, videoCamera.imageHeight);
        LOGI("Init successful");
    } else {
        LOGE("Init failed due to unsupported Device or OS Version");
    }
}

void ViewController::processImage(cv::Mat &image, double timeStamp, bool isScreenRotated,
                                  bool renderPointCloud, cv::Mat *featurePreview) {

    TS(ViewController_processImage);
    last_frame_is_map = false;

    if (isCapturing) {
        shared_ptr<IMG_MSG> img_msg(new IMG_MSG());
        img_msg->header = systemUptime();//[[NSProcessInfo processInfo] systemUptime];
        if (lateast_imu_time <= 0) {
            LOGI("IMU Timestamp negative: %lf, abort processImage()", lateast_imu_time);
            if (isScreenRotated)
                cv::rotate(image, image, cv::ROTATE_180);
            return;
        }
        img_msg->header = timeStamp;
        // The recorder keeps the original 640x480 landscape image. Do not
        // publish a pose using these intrinsics for a resized input.
        img_msg->native_recording_geometry_ok = image.cols == 480 && image.rows == 640 &&
                                                 image.size() == frameSize;
        if (image.size() != frameSize) {
            const cv::Size swappedSize(frameSize.height, frameSize.width);
            if (image.size() == swappedSize) {
                cv::rotate(image, image, cv::ROTATE_90_CLOCKWISE);
            } else {
                LOGE("Unexpected camera frame size %dx%d; resizing to %dx%d",
                     image.cols, image.rows, frameSize.width, frameSize.height);
                cv::resize(image, image, frameSize);
            }
        }

        //for save data
        cv::Mat input_frame;
        input_frame = image;
        if (!imgDataBuf.empty()) {
            LOGI("!imgDataBuf.empty(), abort processImage()");
            return;
        }

        cv::Mat gray;
        cv::cvtColor(input_frame, gray, CV_BGR2GRAY);
        cv::Mat img_with_feature;
        cv::Mat img_equa;
        clahe->apply(gray, img_equa);
        TS(time_feature);


        m_depth_feedback.lock();
        featuretracker.solved_features = solved_features;
        featuretracker.solved_vins = solved_vins;
        m_depth_feedback.unlock();

        m_imu_feedback.lock();
        featuretracker.imu_msgs = getImuMeasurements(img_msg->header);
        m_imu_feedback.unlock();

        vector<Point2f> good_pts;
        vector<double> track_len;
        bool vins_normal = (vins.solver_flag == VINS::NON_LINEAR);
        featuretracker.use_pnp = USE_PNP;
        featuretracker.readImage(img_equa, img_with_feature, frame_cnt, good_pts, track_len,
                                 img_msg->header, pnp_P, pnp_R, vins_normal);
        TE(time_feature);
        //image msg buf
        // according to the paper this thing should be the 10Hz Corner Detection(Feature Detection) 
        // opposed to the 30Hz Feature Detection(Feature Tracking)
        // -> it is only providing the info and notifying the main thread
        if (featuretracker.img_cnt == 0) // True every FREQ (3) frames
        {
            img_msg->point_clouds = featuretracker.image_msg;
            for (const auto &observation : img_msg->point_clouds) {
                const int x = cvRound(observation.second.x() * FOCUS_LENGTH_X + PX);
                const int y = cvRound(observation.second.y() * FOCUS_LENGTH_Y + PY);
                if (x >= 0 && x < image.cols && y >= 0 && y < image.rows) {
                    img_msg->feature_colors.emplace(observation.first, image.at<cv::Vec3b>(y, x));
                }
            }
            //img_msg callback
            m_buf.lock();
            if (vins_normal && img_msg_buf.size() < 2) {
                img_msg->scan_image = image.clone();
            }
            img_msg_buf.push(img_msg);
            m_buf.unlock();
            con.notify_one();
            if (imageCacheEnabled) {
                image_data_cache.header = img_msg->header;
                image_data_cache.image = image.clone();
                image_pool.push(image_data_cache);
            }

            if (LOOP_CLOSURE) {
                m_image_buf_loop.lock();
                cv::Mat loop_image = gray.clone();
                image_buf_loop.push(make_pair(loop_image, img_msg->header));
                if (image_buf_loop.size() > WINDOW_SIZE)
                    image_buf_loop.pop();
                m_image_buf_loop.unlock();
            }
        }
        featuretracker.img_cnt = (featuretracker.img_cnt + 1) % FREQ;


        // painting the dots for the feature visualization
        for (int i = 0; i < good_pts.size(); i++) {
            cv::circle(image, good_pts[i], 0,
                       cv::Scalar(255 * (1 - track_len[i]), 0, 255 * track_len[i]), 7); //BGR
        }
        if (featurePreview != nullptr) {
            image.copyTo(*featurePreview);
            drawPointCloudOverlay(*featurePreview);
        }
        TS(visualize);
        TS(imageCaching);
        if (imageCacheEnabled) {
            //use aligned vins and image
            if (!vins_pool.empty() && !image_pool.empty()) {
                while (vins_pool.size() > 1) {
                    vins_pool.pop();
                }
                while (!image_pool.empty() &&
                       image_pool.front().header < vins_pool.front().header) {
                    image_pool.pop();
                }
                if (!vins_pool.empty() && !image_pool.empty()) {
                    lateast_image = image_pool.front().image;
                    lateast_P = vins_pool.front().P;
                    lateast_R = vins_pool.front().R;
                    image = lateast_image.clone();
                }
            } else if (!image_pool.empty()) {
                if (image_pool.size() > 10)
                    image_pool.pop();
            }
        }
        TE(imageCaching);
        if (USE_PNP) {
            lateast_P = pnp_P.cast<float>();
            lateast_R = pnp_R.cast<float>();
        }

        // 向全局优化器提供视觉里程信息
        if (globalOptimization != nullptr) {
            globalOptimization->inputOdom(timeStamp, lateast_P.cast<double>(), Eigen::Quaterniond(lateast_R.cast<double>()));
            // 更新latest_P & lateast_R
            Eigen::Vector3d odomP;
            Eigen::Quaterniond odomQ;
            globalOptimization->getGlobalOdom(odomP,odomQ);
            lateast_P = odomP.cast<float>();
            lateast_R = odomQ.toRotationMatrix().cast<float>();
        }

        // Non-preview frames still feed VINS, but do not spend time rebuilding UI output.
        const bool showMap = renderPointCloud;
        if (!showMap) {
            if (isScreenRotated)
                cv::rotate(image, image, cv::ROTATE_180);
        } else {
            vector<ScanPoint> scan_snapshot;
            vector<ScanPathPoint> path_snapshot;
            std::array<Vector3f, WINDOW_SIZE> window_Ps;
            std::array<Matrix3f, WINDOW_SIZE> window_Rs;
            bool map_ready;
            map<int, ScanTransform> transforms;
            bool scan_paused;
            bool needs_relocalization;
            {
                std::lock_guard<std::mutex> render_lock(m_render_feedback);
                scan_snapshot = scan_points;
                transforms = scan_transforms;
                scan_paused = scan_tracking_paused;
                needs_relocalization = transforms.count(scan_epoch) == 0;
                path_snapshot = render_path;
                window_Ps = render_window_Ps;
                window_Rs = render_window_Rs;
                map_ready = render_map_ready;
            }

            // Keep position, trajectory and point cloud on the same optimized
            // VINS snapshot. The front-end pose is an IMU propagation when PnP
            // is disabled; rendering it here makes a stationary phone continue
            // moving until the next optimization snaps the map back.

            if (!map_ready || path_snapshot.empty()) {
                if (!map_preview_cache.empty()) {
                    map_preview_cache.copyTo(image);
                    last_frame_is_map = true;
                }
                TE(visualize);
                TE(ViewController_processImage);
                return;
            }

            TS(vins_draw);
            Vector3f center = Vector3f::Zero();
            vector<Vector3f> point_cloud;
            vector<cv::Vec3b> point_colors;
            point_cloud.reserve(scan_snapshot.size());
            point_colors.reserve(scan_snapshot.size());
            for (const ScanPoint &point : scan_snapshot) {
                const auto &transform = transforms.at(point.epoch);
                point_cloud.push_back(transform.rotation * point.position + transform.translation);
                point_colors.push_back(point.color);
                center += point_cloud.back();
            }
            if (point_cloud.empty()) {
                center = window_Ps.back();
            } else {
                center /= static_cast<float>(point_cloud.size());
            }
            vector<Vector3f> trajectory;
            vector<int> trajectory_segments;
            trajectory.reserve(path_snapshot.size());
            trajectory_segments.reserve(path_snapshot.size());
            for (const ScanPathPoint &point : path_snapshot) {
                const auto &transform = transforms.at(point.epoch);
                trajectory.push_back(transform.rotation * point.local_position + transform.translation);
                trajectory_segments.push_back(point.segment);
            }
            vins.drawresult.pose = trajectory;
            vins.drawresult.segment_indexs = trajectory_segments;
            vins.drawresult.origin_w = center;
            vins.drawresult.radius = virtualCamDistance;
            vins.drawresult.theta = virtualCamElevation;
            vins.drawresult.phy = virtualCamAzimuth;
            vins.drawresult.Reprojection(vins.image_show, point_cloud,
                                         window_Rs.data(), window_Ps.data(), box_in_trajectory, &point_colors);
            const char *status = needs_relocalization ? "  |  REVISIT SCANNED AREA"
                    : scan_paused ? "  |  SCAN PAUSED" : "";
            cv::putText(vins.image_show, "Scan points: " + std::to_string(point_cloud.size()) + status,
                        cv::Point(12, vins.image_show.rows - 14), cv::FONT_HERSHEY_SIMPLEX,
                        0.48, cv::Scalar(35, 60, 35), 1, cv::LINE_AA);
            cv::Mat tmp2 = vins.image_show;
            TE(vins_draw);

//            TS(big_Window_rotate); // 4.79ms
            cv::rotate(tmp2, image, cv::ROTATE_90_CLOCKWISE);
//            TE(big_Window_rotate);

            // Camera2 is converted to CV_8UC3/BGR in ImageUtils. Keep the map
            // in the same format so JNI can return it to the Java Mat.
            map_preview_cache = image.clone();
            last_frame_is_map = true;
        }
        // prints information about how long the visualization took in ms
        TE(visualize);
    } else {
        // Not capturing, means not started yet
        LOGI("not capturing");

        if (isScreenRotated)
            cv::rotate(image, image, cv::ROTATE_180);
    }
    TE(ViewController_processImage);
}

vector<float> ViewController::getScanVertices(bool sources, PairAudit *snapshot) {
    std::lock_guard<std::mutex> lock(m_render_feedback);
    vector<float> vertices;
    vertices.reserve((sources ? 8 : 6) * scan_points.size());
    for (const ScanPoint &point : scan_points) {
        const auto &transform = scan_transforms.at(point.epoch);
        const Vector3f world = transform.rotation * point.position + transform.translation;
        vertices.insert(vertices.end(), {world.x(), world.y(), world.z(),
                                         float(point.color[2]), float(point.color[1]), float(point.color[0])});
        if (sources) {
            vertices.push_back(point.supplementary ? 1.f : 0.f);
            vertices.push_back(static_cast<float>(point.epoch));
        }
    }
    if (snapshot && audit.enabled) {
        *snapshot=audit;
        for(auto &entry:snapshot->rows) {
            auto &r=entry.second;
            if(r.index<0) continue;
            const auto &tr=scan_transforms.at(entry.first.first);
            r.exportShift=(tr.rotation.cast<double>()*r.first.x+
                           tr.translation.cast<double>()-r.initialMap).norm();
        }
    }
    return vertices;
}

Vector3f ViewController::getLatestScanPosition() {
    std::lock_guard<std::mutex> lock(m_render_feedback);
    Vector3f position = Vector3f::Zero();
    if (render_map_ready) {
        position = render_window_Ps.back();
    }
    return position;
}

Matrix3f ViewController::getLatestScanRotation() {
    std::lock_guard<std::mutex> lock(m_render_feedback);
    Matrix3f rotation = Matrix3f::Identity();
    if (render_map_ready) {
        rotation = render_window_Rs.back();
    }
    return rotation;
}

void ViewController::drawPointCloudOverlay(cv::Mat &image) {
    std::lock_guard<std::mutex> lock(m_render_feedback);
    const size_t count = std::min(feature_tracker->ids.size(), feature_tracker->cur_pts.size());
    for (size_t i = 0; i < count; ++i) {
        const auto found = mapped_feature_indices.find(feature_tracker->ids[i]);
        if (found != mapped_feature_indices.end()) {
            const auto &color = scan_points[found->second].color;
            const cv::Point2f &pixel = feature_tracker->cur_pts[i];
            cv::circle(image, pixel, 5, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
            cv::circle(image, pixel, 3, cv::Scalar(color[0], color[1], color[2]), cv::FILLED);
        }
    }
}

std::vector<std::pair<std::vector<ImuConstPtr>, ImgConstPtr>> ViewController::getMeasurements() {
//std::vector<std::pair<std::vector<ImuConstPtr>, ImgConstPtr>>
//getMeasurements()
//{
    std::vector<std::pair<std::vector<ImuConstPtr>, ImgConstPtr>> measurements;
    while (true) {
        if (imu_msg_buf.empty() || img_msg_buf.empty())
            return measurements;

        if (!(imu_msg_buf.back()->header > img_msg_buf.front()->header)) {
            __android_log_print(ANDROID_LOG_INFO, "VINS",
                                "wait for imu, only should happen at the beginning");
            return measurements;
        }

        if (!(imu_msg_buf.front()->header < img_msg_buf.front()->header)) {
            __android_log_print(ANDROID_LOG_INFO, "VINS",
                                "throw img, only should happen at the beginning");
            img_msg_buf.pop();
            continue;
        }
        ImgConstPtr img_msg = img_msg_buf.front(); // auto img_msg = img_msg_buf.front();

        img_msg_buf.pop();

        std::vector<ImuConstPtr> IMUs;
        while (imu_msg_buf.front()->header <= img_msg->header) {
            IMUs.emplace_back(imu_msg_buf.front());
            imu_msg_buf.pop();
        }
        // End preintegration exactly at the camera timestamp, not at the
        // previous hardware sample. Keep the right endpoint in the queue so
        // the next interval continues from this interpolated boundary.
        if (!IMUs.empty() && IMUs.back()->header < img_msg->header) {
            const auto &left = IMUs.back();
            const auto &right = imu_msg_buf.front();
            const double alpha = (img_msg->header - left->header)
                    / (right->header - left->header);
            shared_ptr<IMU_MSG> boundary(new IMU_MSG());
            boundary->header = img_msg->header;
            boundary->acc = (1.0 - alpha) * left->acc + alpha * right->acc;
            boundary->gyr = (1.0 - alpha) * left->gyr + alpha * right->gyr;
            IMUs.emplace_back(boundary);
        }
        //__android_log_print(ANDROID_LOG_INFO, APPNAME, "IMU_buf = %d",IMUs.size());
        measurements.emplace_back(IMUs, img_msg);
    }
    return measurements;
}

vector<IMU_MSG_LOCAL> ViewController::getImuMeasurements(double header) {
//vector<IMU_MSG_LOCAL> getImuMeasurements(double header)
//{
    vector<IMU_MSG_LOCAL> imu_measurements;
    static double last_header = -1; // STATIC only happens once
    if (last_header < 0 || local_imu_msg_buf.empty()) {
        last_header = header;
        return imu_measurements;
    }

    while (!local_imu_msg_buf.empty() && local_imu_msg_buf.front().header <= last_header)
        local_imu_msg_buf.pop();
    while (!local_imu_msg_buf.empty() && local_imu_msg_buf.front().header <= header) {
        imu_measurements.emplace_back(local_imu_msg_buf.front());
        local_imu_msg_buf.pop();
    }
    last_header = header;
    return imu_measurements;
}

void ViewController::send_imu(const ImuConstPtr &imu_msg) {
//void send_imu(const ImuConstPtr &imu_msg)
//{
    NSTimeInterval t = imu_msg->header;
    if (current_time < 0)
        current_time = t;
    double dt = (t - current_time);
    current_time = t;

    // should that be some bias we set?
    double ba[]{0.0, 0.0, 0.0};
    double bg[]{0.0, 0.0, 0.0};

    // TODO: ??? Some magic thing happening or are we ALWAYS subtracting 0? 
    double dx = imu_msg->acc.x() - ba[0];
    double dy = imu_msg->acc.y() - ba[1];
    double dz = imu_msg->acc.z() - ba[2];

    double rx = imu_msg->gyr.x() - bg[0];
    double ry = imu_msg->gyr.y() - bg[1];
    double rz = imu_msg->gyr.z() - bg[2];
//    __android_log_print(ANDROID_LOG_INFO, APPNAME, "Sending IMU %f, dt: %f, acc: %f %f %f, gyr: %f %f %f", t, dt, dx, dy, dz, rx, ry, rz);

    vins.processIMU(dt, Vector3d(dx, dy, dz), Vector3d(rx, ry, rz));
}

void ViewController::run() {
//-(void)run{
    _condition.lock(); //[_condition lock];
    while (!mainLoop_isCancelled) // while (![[NSThread currentThread] isCancelled])
    {
        process(); // [self process];
        std::this_thread::sleep_for(
                std::chrono::milliseconds(10)); // [NSThread sleepForTimeInterval:0.01];
    }
    _condition.unlock(); //[_condition unlock];

}

Vector3d ViewController::scanRay(const cv::Point2f &pixel, const ScanCamera &camera) {
    const Vector3d ray((pixel.x - PX) / FOCUS_LENGTH_X, (pixel.y - PY) / FOCUS_LENGTH_Y, 1.0);
    return camera.rotation * ray.normalized();
}

bool ViewController::agreesWithScanPixel(const Vector3d &point, const cv::Point2f &pixel, const ScanCamera &camera) {
    const Vector3d projected = camera.rotation.transpose() * (point - camera.position);
    if (projected.z() < 0.25 || projected.z() > 10.0) {
        return false;
    }
    const double dx = FOCUS_LENGTH_X * projected.x() / projected.z() + PX - pixel.x;
    const double dy = FOCUS_LENGTH_Y * projected.y() / projected.z() + PY - pixel.y;
    return dx * dx + dy * dy <= 4.0;
}

void ViewController::seedScanTracks(const cv::Mat &gray, const cv::Mat &color, double timestamp,
                                   const ScanCamera &camera) {
    vector<cv::Point2f> corners;
    cv::goodFeaturesToTrack(gray, corners, kScanTrackCount, 0.01, 7.0);
    scan_tracks.clear();
    scan_tracks.reserve(corners.size());
    for (const auto &pixel : corners) {
        scan_tracks.push_back({pixel, pixel, color.at<cv::Vec3b>(cvRound(pixel.y), cvRound(pixel.x))});
    }
    scan_previous_gray = gray;
    scan_anchor_time = timestamp;
    scan_previous_time = timestamp;
    scan_anchor_camera = camera;
    scan_previous_camera = camera;
}

vector<ViewController::ScanPoint> ViewController::trackSupplementaryPoints(const IMG_MSG &observation) {
    vector<ScanPoint> candidates;
    if (observation.scan_image.empty() ||
        observation.header - scan_previous_time < kScanTrackInterval) {
        return candidates;
    }

    cv::Mat gray;
    cv::cvtColor(observation.scan_image, gray, cv::COLOR_BGR2GRAY);
    const auto find_pose = [&](double timestamp, ScanCamera &camera) {
        for (int i = 0; i < WINDOW_SIZE; ++i) {
            if (vins.Headers[i] == timestamp) {
                camera.rotation = vins.Rs[i] * vins.ric;
                camera.position = vins.Ps[i] + vins.Rs[i] * vins.tic;
                return true;
            }
        }
        return false;
    };
    ScanCamera current;
    if (!find_pose(observation.header, current)) {
        return candidates;
    }
    if (scan_tracks.empty() || observation.header - scan_anchor_time > 0.85) {
        seedScanTracks(gray, observation.scan_image, observation.header, current);
        return candidates;
    }
    // Prefer reoptimized window poses. A marginalized view keeps the last
    // reliable pose captured for that exact frame until this batch expires.
    find_pose(scan_anchor_time, scan_anchor_camera);
    find_pose(scan_previous_time, scan_previous_camera);
    const ScanCamera &anchor = scan_anchor_camera;
    const ScanCamera &previous = scan_previous_camera;

    const Vector3d baseline = current.position - anchor.position;
    const double baseline_length = baseline.norm();
    if (baseline_length > 0.60) {
        seedScanTracks(gray, observation.scan_image, observation.header, current);
        return candidates;
    }

    vector<cv::Point2f> from, to, backward;
    from.reserve(scan_tracks.size());
    for (const ScanTrack &track : scan_tracks) {
        from.push_back(track.previous);
    }
    vector<uchar> forward_status, backward_status;
    vector<float> error;
    const cv::Size window(15, 15);
    cv::calcOpticalFlowPyrLK(scan_previous_gray, gray, from, to, forward_status, error, window, 2);
    vector<size_t> indices;
    vector<cv::Point2f> valid_to;
    for (size_t i = 0; i < to.size(); ++i) {
        const auto &pixel = to[i];
        if (forward_status[i] && pixel.x >= 2 && pixel.y >= 2 &&
            pixel.x < gray.cols - 2 && pixel.y < gray.rows - 2) {
            indices.push_back(i);
            valid_to.push_back(pixel);
        }
    }
    if (valid_to.empty()) {
        seedScanTracks(gray, observation.scan_image, observation.header, current);
        return candidates;
    }
    cv::calcOpticalFlowPyrLK(gray, scan_previous_gray, valid_to, backward,
                             backward_status, error, window, 2);

    const bool triangulate = scan_anchor_time != scan_previous_time && baseline_length >= 0.055;
    vector<ScanTrack> remaining;
    remaining.reserve(indices.size());
    for (size_t i = 0; i < indices.size(); ++i) {
        const size_t previous_index = indices[i];
        const cv::Point2f delta = backward[i] - from[previous_index];
        if (!backward_status[i] || delta.dot(delta) > 0.64f) {
            continue;
        }
        ScanTrack track = scan_tracks[previous_index];
        if (triangulate) {
            const Vector3d first_ray = scanRay(track.first, anchor);
            const Vector3d last_ray = scanRay(valid_to[i], current);
            const double alignment = first_ray.dot(last_ray);
            if (alignment > 0.0 && alignment < kMinimumScanParallax) {
                const double denominator = 1.0 - alignment * alignment;
                const double first_dot = first_ray.dot(baseline);
                const double last_dot = last_ray.dot(baseline);
                const Vector3d point = 0.5 * (anchor.position +
                        first_ray * ((first_dot - alignment * last_dot) / denominator) +
                        current.position + last_ray * ((alignment * first_dot - last_dot) / denominator));
                if (point.allFinite() && point.cwiseAbs().maxCoeff() < 10000.0 &&
                    agreesWithScanPixel(point, track.first, anchor) &&
                    agreesWithScanPixel(point, track.previous, previous) &&
                    agreesWithScanPixel(point, valid_to[i], current)) {
                    candidates.push_back({point.cast<float>(), track.color, scan_epoch, true});
                    continue;
                }
            }
        }
        track.previous = valid_to[i];
        remaining.push_back(track);
    }

    const double age = observation.header - scan_anchor_time;
    if (remaining.size() < kScanTrackCount / 3 || age > 0.75) {
        seedScanTracks(gray, observation.scan_image, observation.header, current);
    } else {
        scan_tracks.swap(remaining);
        scan_previous_gray = gray;
        scan_previous_time = observation.header;
        scan_previous_camera = current;
    }
    return candidates;
}

void ViewController::insertScanPoint(const ScanPoint &point, const ScanTransform &transform, int feature_id) {
    if (feature_id >= 0 && mapped_feature_indices.count(feature_id) != 0) {
        return;
    }
    const auto voxel = scanVoxel(point.position);
    const auto occupied = scan_voxels.find(voxel);
    if (occupied != scan_voxels.end()) {
        const size_t index = occupied->second;
        if (feature_id >= 0 && scan_points[index].supplementary) {
            scan_points[index] = point;
            mapped_feature_indices.emplace(feature_id, index);
        }
        return;
    }
    const size_t capacity = point.supplementary ? kMaxSupplementaryPoints : kMaxScanPoints;
    if (scan_points.size() >= capacity || archived_scan_voxels.count(
            scanVoxel(transform.rotation * point.position + transform.translation)) != 0) {
        return;
    }
    const size_t index = scan_points.size();
    scan_points.push_back(point);
    scan_voxels.emplace(voxel, index);
    if (feature_id >= 0) {
        mapped_feature_indices.emplace(feature_id, index);
    }
}

ViewController::ScanPoseCheck ViewController::checkScanPose(const IMG_MSG &observation,
                                                          const ScanTransform &local_to_map) {
    vector<cv::Point3f> points;
    vector<cv::Point2f> pixels;
    {
        std::lock_guard<std::mutex> lock(m_render_feedback);
        for (const auto &feature : observation.point_clouds) {
            const auto mapped = mapped_feature_indices.find(feature.first);
            if (mapped == mapped_feature_indices.end()) {
                continue;
            }
            const ScanPoint &point = scan_points[mapped->second];
            const auto &transform = scan_transforms.at(point.epoch);
            const Vector3f world = transform.rotation * point.position + transform.translation;
            points.emplace_back(world.x(), world.y(), world.z());
            pixels.emplace_back(feature.second.x(), feature.second.y());
        }
    }

    Matrix3d camera_from_map;
    Vector3d camera_translation;
    size_t inliers = 0;
    if (!solveCameraPose(points, pixels, camera_from_map, camera_translation, inliers)) {
        return ScanPoseCheck::Unavailable;
    }
    const Matrix3d visual_rotation = camera_from_map.transpose() * vins.ric.transpose();
    const Vector3d visual_position = -camera_from_map.transpose() * camera_translation
                                     - visual_rotation * vins.tic;
    const Vector3d estimated_position = local_to_map.rotation.cast<double>() * vins.Ps[WINDOW_SIZE - 1]
                                      + local_to_map.translation.cast<double>();
    const Matrix3d estimated_rotation = local_to_map.rotation.cast<double>() * vins.Rs[WINDOW_SIZE - 1];
    const double distance = (estimated_position - visual_position).norm();
    const double angle = Quaterniond(estimated_rotation).angularDistance(Quaterniond(visual_rotation));
    if (distance > 0.5) {
        if (scan_pose_disagreement_frames == 0) {
            LOGI("Scan paused: map pose mismatch %.2f m, %.1f degrees (%zu inliers)",
                 distance, angle * 180.0 / M_PI, inliers);
        }
        return ScanPoseCheck::Disagrees;
    }
    return ScanPoseCheck::Consistent;
}

void ViewController::startCameraPoseRecording() {
    std::lock_guard<std::mutex> lock(recording_pose_mutex);
    recorded_poses.clear();
    last_recorded_pose_time = 0.0;
    last_recorded_pose_epoch = -1;
    recording_poses = true;
}

vector<double> ViewController::finishCameraPoseRecording() {
    std::lock_guard<std::mutex> lock(recording_pose_mutex);
    recording_poses = false;
    vector<double> result;
    result.swap(recorded_poses);
    return result;
}

void ViewController::recordCameraPose(const IMG_MSG &observation) {
    constexpr int index = WINDOW_SIZE - 1;
    if (!observation.native_recording_geometry_ok ||
        vins.solver_flag != VINS::NON_LINEAR || !vins.scan_tracking_reliable ||
        !vins.solver_solution_usable || !std::isfinite(observation.header) ||
        vins.Headers[index] != observation.header) {
        return;
    }
    std::lock_guard<std::mutex> lock(recording_pose_mutex);
    constexpr size_t max_pose_values = 18 * 15000;
    if (!recording_poses || recorded_poses.size() >= max_pose_values ||
        observation.header <= last_recorded_pose_time) {
        return;
    }
    const bool same_epoch = scan_epoch == last_recorded_pose_epoch;
    if (same_epoch && observation.header - last_recorded_pose_time < 0.25) {
        return;
    }
    const Matrix3d &R_w_i = vins.Rs[index];
    const Vector3d t_w_c = vins.Ps[index] + R_w_i * vins.tic;
    // The JNI frontend rotates the recorded landscape frame 90 deg CW.
    // This rotation brings an original JPEG ray into tracker-camera axes.
    Matrix3d R_tracker_from_jpeg;
    R_tracker_from_jpeg << 0, -1, 0, 1, 0, 0, 0, 0, 1;
    const Matrix3d R_w_c = R_w_i * vins.ric * R_tracker_from_jpeg;
    if (!t_w_c.allFinite() || !R_w_c.allFinite() ||
        std::abs(R_w_c.determinant() - 1.0) > 1e-3) {
        return;
    }
    Eigen::Quaterniond q_w_c(R_w_c);
    q_w_c.normalize();
#if !defined(VINS_REC_STATIONARY_DIAGNOSTIC) || !VINS_REC_STATIONARY_DIAGNOSTIC
    if (same_epoch && (t_w_c - last_recorded_camera_position).norm() < 0.03 &&
        q_w_c.angularDistance(last_recorded_camera_rotation) < 0.0872664626) {
        return;
    }
#endif
    // Local VIO coordinates (metres), NOT time-varying global loop corrections.
    // Unrotate the tracker intrinsics back into the 640x480 JPEG coordinates.
    const double portrait_fx = FOCUS_LENGTH_X;
    const double portrait_fy = FOCUS_LENGTH_Y;
    const double portrait_cx = PX;
    const double portrait_cy = PY;
    recorded_poses.insert(recorded_poses.end(), {
            observation.header, static_cast<double>(scan_epoch),
            t_w_c.x(), t_w_c.y(), t_w_c.z(),
            q_w_c.x(), q_w_c.y(), q_w_c.z(), q_w_c.w(),
            portrait_fy, portrait_fx, portrait_cy, 479.0 - portrait_cx,
            640.0, 480.0,
            static_cast<double>(vins.f_manager.last_track_num),
            static_cast<double>(vins.visual_factor_num),
            vins.final_cost});
    last_recorded_pose_time = observation.header;
    last_recorded_pose_epoch = scan_epoch;
    last_recorded_camera_position = t_w_c;
    last_recorded_camera_rotation = q_w_c;
}

void ViewController::process() {
//-(void)process
//{
    std::vector<std::pair<std::vector<ImuConstPtr>, ImgConstPtr>> measurements;
    std::unique_lock<std::mutex> lk(m_buf);
    con.wait(lk, [&] {
        if (mainLoop_isCancelled)
            return true;
        measurements = getMeasurements();
        return measurements.size() != 0;
//                return (measurements = getMeasurements()).size() != 0;
    });
    lk.unlock();
    if (mainLoop_isCancelled)
        return;

    waiting_lists = measurements.size();
    for (auto &measurement : measurements) {
        TS(IMU_Data);
        for (auto &imu_msg : measurement.first) {
            send_imu(imu_msg);
        }
        TE(IMU_Data);

        auto img_msg = measurement.second;
        map<int, Vector3d> image = img_msg->point_clouds;
        //__android_log_print(ANDROID_LOG_INFO, APPNAME, "Image timestamp = %lf",img_msg->header);
        double header = img_msg->header;
        TS(process_image);
        const bool was_tracking = vins.solver_flag == VINS::NON_LINEAR;
        onlineCalibration.feed(header, image, measurement.first, vins.ric,
            was_tracking ? Eigen::Vector3d(vins.Bgs[WINDOW_SIZE-1]) : Eigen::Vector3d::Zero());
        if (audit.enabled) {
            std::lock_guard<std::mutex> guard(m_render_feedback);
            const bool valid=was_tracking && vins.scan_tracking_reliable && current_time==header;
            if (valid) {
                audit.next(scan_epoch,true,vins.Rs[WINDOW_SIZE]*vins.ric,
                    vins.Ps[WINDOW_SIZE]+vins.Rs[WINDOW_SIZE]*vins.tic,
                    image,FOCUS_LENGTH_X,FOCUS_LENGTH_Y);
            } else {
                ++audit.frame;
                audit.pending.clear();
            }
        }
        vins.processImage(image, header, waiting_lists);
        TE(process_image);

        if (vins.solver_flag == VINS::NON_LINEAR && vins.scan_tracking_reliable) {
            ScanTransform previous_alignment;
            bool has_map_alignment = false;
            {
                std::lock_guard<std::mutex> lock(m_render_feedback);
                const auto found = scan_transforms.find(scan_epoch);
                if (found != scan_transforms.end()) {
                    previous_alignment = found->second;
                    has_map_alignment = true;
                }
            }
            const auto pose_check = has_map_alignment ? checkScanPose(*img_msg, previous_alignment)
                                                      : ScanPoseCheck::Unavailable;
            if (pose_check == ScanPoseCheck::Consistent) {
                scan_pose_disagreement_frames = 0;
            } else if (pose_check == ScanPoseCheck::Disagrees) {
                if (scan_pose_disagreement_frames++ == 0) {
                    scan_pose_disagreement_since = header;
                }
            }
            if (scan_pose_disagreement_frames > 0) {
                vins.scan_tracking_reliable = false;
                if (scan_pose_disagreement_frames >= 5 ||
                    header - scan_pose_disagreement_since >= 2.0) {
                    LOGI("VINS reinitializing after persistent disagreement with mapped landmarks");
                    vins.failure_occur = true;
                    vins.clearState();
                }
            }
        }

        if (vins.solver_flag == VINS::INITIAL) {
            if (header - last_init_diagnostic_time >= 1.0) {
                last_init_diagnostic_time = header;
                LOGI("VINS init stage=%d progress=%d tracked=%d translation_parallax=%d px cost=%.2f residuals=%d",
                     static_cast<int>(vins.init_status), vins.initProgress, vins.f_manager.last_track_num,
                     vins.parallax_num_view, vins.final_cost, vins.solver_residual_count);
            }
            scan_pose_disagreement_frames = 0;
            scan_tracks.clear();
            {
                std::lock_guard<std::mutex> render_lock(m_render_feedback);
                scan_tracking_paused = render_map_ready;
                if (was_tracking) {
                    onlineCalibration.resetIfEnabled();
                    for (const ScanPoint &point : scan_points) {
                        if (point.epoch == scan_epoch) {
                            const auto &transform = scan_transforms.at(point.epoch);
                            archived_scan_voxels.insert(
                                    scanVoxel(transform.rotation * point.position + transform.translation));
                        }
                    }
                    scan_voxels.clear();
                    ++scan_epoch;
                    ++segmentation_index;
                    if (scan_points.empty()) {
                        // There is no environment map to align to. Let the next
                        // successful initialization establish the first map.
                        scan_transforms.clear();
                        render_path.clear();
                        render_map_ready = false;
                    } else {
                        LOGI("Retained scan with %zu points, tracking epoch %d",
                             scan_points.size(), scan_epoch);
                    }
                }
            }
            std::lock_guard<std::mutex> depth_lock(m_depth_feedback);
            solved_features.clear();
        }

        recordCameraPose(*img_msg);

        // Android does not use the original iOS showInputView callback. Promote
        // the completed VINS state here so rendering and pose output begin.
        if (vins.solver_flag == VINS::NON_LINEAR && !start_show) {
            start_show = true;
            LOGI("VINS tracking visualization enabled");
        }

        // unable to get same timing system as the sensor timestamps: systemUptime(); // [[NSProcessInfo processInfo] systemUptime];
        double time_now = lateast_imu_time;
        double time_vins = vins.Headers[WINDOW_SIZE];
        __android_log_print(ANDROID_LOG_INFO, APPNAME, "vins delay %lf", time_now - time_vins);

        //update feature position for front-end
        if (vins.solver_flag == vins.NON_LINEAR) {
            LOGI("VINS_STATE P %.6f %.6f %.6f V %.6f %.6f %.6f "
                 "BA %.6f %.6f %.6f BG %.6f %.6f %.6f G %.6f %.6f %.6f "
                 "VCOST %.9f VF %d COST %.9f",
                 vins.Ps[WINDOW_SIZE].x(), vins.Ps[WINDOW_SIZE].y(),
                 vins.Ps[WINDOW_SIZE].z(), vins.Vs[WINDOW_SIZE].x(),
                 vins.Vs[WINDOW_SIZE].y(), vins.Vs[WINDOW_SIZE].z(),
                 vins.Bas[WINDOW_SIZE].x(), vins.Bas[WINDOW_SIZE].y(),
                 vins.Bas[WINDOW_SIZE].z(), vins.Bgs[WINDOW_SIZE].x(),
                 vins.Bgs[WINDOW_SIZE].y(), vins.Bgs[WINDOW_SIZE].z(),
                 vins.g.x(), vins.g.y(), vins.g.z(),
                 vins.visual_factor_num > 0
                         ? vins.visual_cost / vins.visual_factor_num : -1.0,
                 vins.visual_factor_num, vins.final_cost);
            vector<std::pair<int, ScanPoint>> scan_candidates;
            struct Fit { PairAudit::Sample sample; Vector3d center,axis; };
            vector<Fit> fits;
            m_depth_feedback.lock();
            solved_vins.header = vins.Headers[WINDOW_SIZE - 1];
            solved_vins.Ba = vins.Bas[WINDOW_SIZE - 1];
            solved_vins.Bg = vins.Bgs[WINDOW_SIZE - 1];
            solved_vins.P = vins.correct_Ps[WINDOW_SIZE - 1].cast<double>();
            solved_vins.R = vins.correct_Rs[WINDOW_SIZE - 1].cast<double>();
            solved_vins.V = vins.Vs[WINDOW_SIZE - 1];
            Vector3d R_ypr = Utility::R2ypr(solved_vins.R);
            solved_features.clear();
            for (auto &it_per_id : vins.f_manager.feature) {
                it_per_id.used_num = it_per_id.feature_per_frame.size();
                if (!(it_per_id.used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))
                    continue;
                if (it_per_id.solve_flag != 1)
                    continue;
                int imu_i = it_per_id.start_frame;
                Vector3d pts_i = it_per_id.feature_per_frame[0].point * it_per_id.estimated_depth;
//                        Vector3d pts_i = it_per_id.estimated_depth * it_per_id.feature_per_frame[0].point;
                IMG_MSG_LOCAL tmp_feature;
                tmp_feature.id = it_per_id.feature_id;
                const Vector3d local_point =
                        vins.Rs[imu_i] * (vins.ric * pts_i + vins.tic) + vins.Ps[imu_i];
                tmp_feature.position = vins.r_drift * local_point + vins.t_drift;
                const auto color = img_msg->feature_colors.find(it_per_id.feature_id);
                const int last_frame = imu_i + it_per_id.used_num - 1;
                if (vins.scan_tracking_reliable && it_per_id.used_num >= 4 &&
                    last_frame <= WINDOW_SIZE && color != img_msg->feature_colors.end() &&
                    it_per_id.estimated_depth >= 0.2 && it_per_id.estimated_depth <= 20.0 &&
                    local_point.allFinite() && local_point.cwiseAbs().maxCoeff() < 10000.0) {
                    const Vector3d first_ray = vins.Rs[imu_i] * vins.ric * pts_i.normalized();
                    int consistent_views = 0;
                    bool sufficient_parallax = false;
                    double sumSquared=0, minCos=1;
                    for (int frame = imu_i + 1; frame <= last_frame; ++frame) {
                        const Matrix3d camera_rotation = vins.Rs[frame] * vins.ric;
                        const Vector3d camera_center = vins.Ps[frame] + vins.Rs[frame] * vins.tic;
                        const Vector3d predicted = camera_rotation.transpose() * (local_point - camera_center);
                        if (predicted.z() <= 0.2) {
                            continue;
                        }
                        const Vector3d &ray = it_per_id.feature_per_frame[frame - imu_i].point;
                        const double dx = (predicted.x() / predicted.z() - ray.x()) * FOCUS_LENGTH_X;
                        const double dy = (predicted.y() / predicted.z() - ray.y()) * FOCUS_LENGTH_Y;
                        if (dx * dx + dy * dy <= 9.0) {
                            ++consistent_views;
                            if (audit.enabled) {
                                sumSquared+=dx*dx+dy*dy;
                                minCos=std::min(minCos,first_ray.dot(camera_rotation*ray.normalized()));
                            }
                            sufficient_parallax |= first_ray.dot(camera_rotation * ray.normalized()) < 0.99939;
                        }
                    }
                    if (sufficient_parallax && consistent_views >= 3 &&
                        4 * consistent_views >= 3 * (it_per_id.used_num - 1)) {
                        scan_candidates.emplace_back(it_per_id.feature_id,
                                ScanPoint{local_point.cast<float>(), color->second, scan_epoch});
                        if (audit.enabled) {
                            Fit f;
                            auto &s=f.sample;
                            s.frame=audit.frame;
                            s.x=scan_candidates.back().second.position.cast<double>();
                            s.views=it_per_id.used_num;
                            s.valid=consistent_views;
                            s.z=it_per_id.estimated_depth;
                            s.angle=std::acos(std::max(-1.,minCos))*180./M_PI;
                            s.fit=std::sqrt(sumSquared/consistent_views);
                            f.center=vins.Ps[imu_i]+vins.Rs[imu_i]*vins.tic;
                            f.axis=(vins.Rs[imu_i]*vins.ric).col(2);
                            fits.push_back(f);
                        }
                    }
                }
                tmp_feature.track_num = (int) it_per_id.feature_per_frame.size();
                solved_features.push_back(tmp_feature);
            }
            m_depth_feedback.unlock();

            bool track_scan_points;
            {
                std::lock_guard<std::mutex> lock(m_render_feedback);
                track_scan_points = vins.scan_tracking_reliable &&
                        (scan_transforms.empty() || scan_transforms.count(scan_epoch) != 0) &&
                        scan_points.size() < kMaxSupplementaryPoints;
            }
            vector<ScanPoint> supplementary;
            if (track_scan_points) {
                supplementary = trackSupplementaryPoints(*img_msg);
            } else {
                scan_tracks.clear();
            }
            {
                std::lock_guard<std::mutex> render_lock(m_render_feedback);
                if (!render_map_ready && scan_transforms.empty() && vins.scan_tracking_reliable) {
                    scan_transforms.emplace(scan_epoch, ScanTransform{});
                }
                auto alignment = scan_transforms.find(scan_epoch);
                scan_tracking_paused = !vins.scan_tracking_reliable || alignment == scan_transforms.end();
                if (!scan_tracking_paused) {
                    ScanTransform &transform = alignment->second;
                    if (scan_transforms.size() == 1) {
                        transform.rotation = vins.correct_Rs[0] * vins.Rs[0].transpose().cast<float>();
                        transform.translation = vins.correct_Ps[0] - transform.rotation * vins.Ps[0].cast<float>();
                    }
                    for (const auto &candidate : scan_candidates) {
                        insertScanPoint(candidate.second, transform, candidate.first);
                        if (audit.enabled) {
                            const auto &f=fits[&candidate-scan_candidates.data()];
                            auto it=mapped_feature_indices.find(candidate.first);
                            int index=-1;
                            if (it!=mapped_feature_indices.end() && scan_points[it->second].epoch==scan_epoch)
                                index=static_cast<int>(it->second);
                            audit.candidate(scan_epoch,candidate.first,index,f.sample,f.center,f.axis,
                                transform.rotation.cast<double>(),transform.translation.cast<double>());
                        }
                    }
                    for (const auto &point : supplementary) {
                        insertScanPoint(point, transform);
                    }
                    if (!supplementary.empty()) {
                        LOGI("Scan supplementary candidates %zu, map points %zu",
                             supplementary.size(), scan_points.size());
                    }
                    for (int i = 0; i < WINDOW_SIZE; ++i) {
                        render_window_Ps[i] = transform.rotation * vins.Ps[i].cast<float>() + transform.translation;
                        render_window_Rs[i] = transform.rotation * vins.Rs[i].cast<float>();
                    }
                    const Vector3f current_local = vins.Ps[WINDOW_SIZE - 1].cast<float>();
                    if (render_path.empty() || render_path.back().segment != segmentation_index ||
                        (current_local - render_path.back().local_position).norm() > 0.01f) {
                        render_path.push_back({current_local, scan_epoch, segmentation_index});
                        if (render_path.size() > 2000) {
                            render_path.erase(render_path.begin(), render_path.begin() + 200);
                        }
                    }
                    render_map_ready = true;
                }
            }
        }

        if (imageCacheEnabled) {
            //add state into vins buff for alignwith image
            if (vins.solver_flag == VINS::NON_LINEAR && start_show) {
                VINS_DATA_CACHE vins_data_cache;
                vins_data_cache.header = vins.Headers[WINDOW_SIZE - 1];
                vins_data_cache.P = vins.correct_Ps[WINDOW_SIZE - 1];
                vins_data_cache.R = vins.correct_Rs[WINDOW_SIZE - 1];
                vins_pool.push(vins_data_cache);
            } else if (vins.failure_occur == true) {
                while (!vins_pool.empty())
                    vins_pool.pop();
            }
        }
        /**
         *** start build keyframe database for loop closure
         **/
        if (LOOP_CLOSURE) {
            if (vins.marginalization_flag == vins.MARGIN_OLD &&
                vins.solver_flag == vins.NON_LINEAR && vins.scan_tracking_reliable) {
                if (keyframe_freq % LOOP_FREQ == 0) {
                    keyframe_freq = 0;
                    /**
                     ** save the newest keyframe to the keyframe database
                     ** only need to save the pose to the keyframe database
                     **/
                    Vector3d T_w_i = vins.Ps[WINDOW_SIZE - 2];
                    Matrix3d R_w_i = vins.Rs[WINDOW_SIZE - 2];
                    m_image_buf_loop.lock();
                    while (!image_buf_loop.empty() &&
                           image_buf_loop.front().second < vins.Headers[WINDOW_SIZE - 2]) {
                        image_buf_loop.pop();
                    }
                    //assert(vins.Headers[WINDOW_SIZE - 2] == image_buf_loop.front().second);
                    if (!image_buf_loop.empty() &&
                        vins.Headers[WINDOW_SIZE - 2] == image_buf_loop.front().second) {
                        const std::string pattern_file = configDir + "/brief_pattern.yml";
                        KeyFrame *keyframe = new KeyFrame(vins.Headers[WINDOW_SIZE - 2],
                                                          global_frame_cnt, T_w_i, R_w_i,
                                                          image_buf_loop.front().first,
                                                          pattern_file,
                                                          keyframe_database.cur_seg_index);
                        keyframe->scan_epoch = scan_epoch;
                        keyframe->setExtrinsic(vins.tic, vins.ric);
                        /*
                         ** we still need save the measurement to the keyframe(not database) for add connection with looped old pose
                         ** and save the pointcloud to the keyframe for reprojection search correspondance
                         */
                        keyframe->buildKeyFrameFeatures(vins);
                        keyframe_database.add(keyframe);

                        global_frame_cnt++;
                    }
                    m_image_buf_loop.unlock();

                }
                // update loop info
                for (int i = 0; i < WINDOW_SIZE; i++) {
                    if (!vins.front_pose.measurements.empty() &&
                        vins.Headers[i] == vins.front_pose.header) {
                        KeyFrame *cur_kf = keyframe_database.getKeyframe(vins.front_pose.cur_index);
                        if (cur_kf == nullptr || cur_kf->scan_epoch != scan_epoch) {
                            break;
                        }
                        if (abs(vins.front_pose.relative_yaw) > 30.0 ||
                            vins.front_pose.relative_t.norm() > 10.0) {
                            printf("Wrong loop\n");
                            cur_kf->removeLoop();
                            break;
                        }
                        cur_kf->updateLoopConnection(vins.front_pose.relative_t,
                                                     vins.front_pose.relative_q,
                                                     vins.front_pose.relative_yaw);
                        break;
                    }
                }
                /*
                 ** update the keyframe pose when this frame slides out the window and optimize loop graph
                 */
                int search_cnt = 0;
                for (int i = 0; i < keyframe_database.size(); i++) {
                    search_cnt++;
                    KeyFrame *kf = keyframe_database.getLastKeyframe(i);
                    if (kf->header == vins.Headers[0]) {
                        kf->updateOriginPose(vins.Ps[0], vins.Rs[0]);
                        //update edge
                        // if loop happens in this frame, update pose graph;
                        if (kf->has_loop) {
                            kf_global_index = kf->global_index;
                            start_global_optimization = true;
                        }
                        break;
                    } else {
                        if (search_cnt > 2 * WINDOW_SIZE)
                            break;
                    }
                }
                keyframe_freq++;
            }
        }
        waiting_lists--;

        //finish solve one frame
        showInputView();
        // [self performSelectorOnMainThread:@selector(showInputView) withObject:nil waitUntilDone:YES];
    }
}

void ViewController::loopDetectionLoop() {
//-(void)loop_thread{
    if (LOOP_CLOSURE && loop_closure == NULL) {
        __android_log_print(ANDROID_LOG_INFO, APPNAME, "loop start load voc");
        TS(load_voc);
        const std::string voc_file = configDir + "/brief_k10l6.bin";
        loop_closure = new LoopClosure(voc_file.c_str(), COL, ROW);
        TE(load_voc);
        __android_log_print(ANDROID_LOG_INFO, APPNAME, "loop load voc finish");

        voc_init_ok = true;
    }
    while (!loop_thread_isCancelled) { // while(![[NSThread currentThread] isCancelled] )
//        LOGI("THREAD: loop_thread(loopDetectionLoop)");
        if (!LOOP_CLOSURE) {
            std::this_thread::sleep_for(
                    std::chrono::milliseconds(500)); // [NSThread sleepForTimeInterval:0.5];
            continue;
        }

        bool loop_succ = false;
        if (loop_check_cnt < global_frame_cnt) {
            KeyFrame *cur_kf = keyframe_database.getKeyframe(loop_check_cnt++);
            if (cur_kf == nullptr) {
                continue;
            }
            cur_kf->check_loop = 1;

            cv::Mat current_image;
            current_image = cur_kf->image;

            std::vector<cv::Point2f> measurements_old;
            std::vector<cv::Point2f> measurements_old_norm;
            std::vector<cv::Point2f> measurements_cur;
            std::vector<int> features_id;
            std::vector<cv::Point2f> measurements_cur_origin = cur_kf->measurements;

            vector<cv::Point2f> cur_pts;
            vector<cv::Point2f> old_pts;

            TS(Feature_Retrieval);
            cur_kf->extractBrief(current_image);
            TE(Feature_Retrieval);

            printf("loop extract %lu feature\n", cur_kf->keypoints.size());
            TS(Loop_Detection);
            loop_succ = loop_closure->startLoopClosure(cur_kf->keypoints, cur_kf->descriptors,
                                                       cur_pts, old_pts, old_index);
            TE(Loop_Detection);
            if (loop_succ) {
                KeyFrame *old_kf = keyframe_database.getKeyframe(old_index);
                if (old_kf == nullptr) {
                    cur_kf->image.release();
                    continue;
                }
                printf("loop succ with %drd image\n", old_index);
                assert(old_index != -1);

                Vector3d T_w_i_old;
                Matrix3d R_w_i_old;

                old_kf->getPose(T_w_i_old, R_w_i_old);
                cur_kf->findConnectionWithOldFrame(old_kf, cur_pts, old_pts,
                                                   measurements_old, measurements_old_norm);
                measurements_cur = cur_kf->measurements;
                features_id = cur_kf->features_id;

                if (cur_kf->scan_epoch != old_kf->scan_epoch) {
                    recoverScanAlignment(*cur_kf, *old_kf, measurements_old_norm);
                } else if (cur_kf->scan_epoch == 0 && measurements_old_norm.size() > MIN_LOOP_NUM) {
                    Quaterniond Q_loop_old(R_w_i_old);
                    RetriveData retrive_data{};
                    retrive_data.old_index = old_index;
                    retrive_data.cur_index = cur_kf->global_index;
                    retrive_data.header = cur_kf->header;
                    retrive_data.P_old = T_w_i_old;
                    retrive_data.Q_old = Q_loop_old;
                    retrive_data.use = true;
                    retrive_data.measurements = measurements_old_norm;
                    retrive_data.features_ids = features_id;
                    {
                        std::lock_guard<std::mutex> lock(vins.loop_data_mutex);
                        vins.retrive_pose_data = std::move(retrive_data);
                    }

                    //cout << "old pose " << T_w_i_old.transpose() << endl;
                    //cout << "refinded pose " << T_w_i_refine.transpose() << endl;
                    // add loop edge in current frame
                    cur_kf->detectLoop(old_index);
                    keyframe_database.addLoop(old_index);
                    old_kf->is_looped = 1;
                    loop_old_index = old_index;
                }
            }
            bool waiting_for_alignment;
            {
                std::lock_guard<std::mutex> lock(m_render_feedback);
                waiting_for_alignment = cur_kf->scan_epoch == scan_epoch &&
                        !scan_transforms.empty() && scan_transforms.count(scan_epoch) == 0;
            }
            if (waiting_for_alignment && loop_check_cnt % 3 == 0) {
                int attempts = 0;
                for (int index = cur_kf->global_index - 1; index >= 0 && attempts < 8; --index) {
                    KeyFrame *reference = keyframe_database.getKeyframe(index);
                    if (reference == nullptr || reference->scan_epoch == cur_kf->scan_epoch ||
                        reference->descriptors.empty()) {
                        continue;
                    }
                    ++attempts;
                    cur_kf->measurements = cur_kf->measurements_origin;
                    cur_kf->point_clouds = cur_kf->point_clouds_origin;
                    cur_kf->features_id = cur_kf->features_id_origin;
                    measurements_old.clear();
                    measurements_old_norm.clear();
                    cur_kf->findConnectionWithOldFrame(reference, cur_pts, old_pts,
                                                       measurements_old, measurements_old_norm);
                    if (recoverScanAlignment(*cur_kf, *reference, measurements_old_norm)) {
                        break;
                    }
                }
            }
            cur_kf->image.release();
        }

        if (loop_succ)
            std::this_thread::sleep_for(
                    std::chrono::seconds(2)); // [NSThread sleepForTimeInterval:2.0];
        std::this_thread::sleep_for(
                std::chrono::milliseconds(50)); // [NSThread sleepForTimeInterval:0.05];
    }
    //[self process_loop_detection];
}

bool ViewController::recoverScanAlignment(KeyFrame &current, KeyFrame &reference,
                                          const vector<cv::Point2f> &reference_pixels) {
    ScanTransform reference_transform;
    {
        std::lock_guard<std::mutex> lock(m_render_feedback);
        const auto found = scan_transforms.find(reference.scan_epoch);
        if (current.scan_epoch != scan_epoch || scan_transforms.count(scan_epoch) != 0 ||
            found == scan_transforms.end()) {
            return false;
        }
        reference_transform = found->second;
    }

    vector<cv::Point3f> points;
    vector<cv::Point2f> pixels;
    const size_t count = std::min(current.point_clouds.size(), reference_pixels.size());
    for (size_t i = 0; i < count; ++i) {
        const Vector3d &point = current.point_clouds[i];
        const cv::Point2f &pixel = reference_pixels[i];
        if (point.allFinite() && std::isfinite(pixel.x) && std::isfinite(pixel.y)) {
            points.emplace_back(point.x(), point.y(), point.z());
            pixels.push_back(pixel);
        }
    }
    Matrix3d camera_from_local;
    Vector3d camera_translation;
    size_t inlier_count = 0;
    if (!solveCameraPose(points, pixels, camera_from_local, camera_translation, inlier_count)) {
        return false;
    }
    const Matrix3d local_imu_rotation = camera_from_local.transpose() * reference.qic.transpose();
    const Vector3d local_imu_position = -camera_from_local.transpose() * camera_translation
                                      - local_imu_rotation * reference.tic;
    Vector3d reference_position;
    Matrix3d reference_rotation;
    reference.getOriginPose(reference_position, reference_rotation);
    reference_position = (reference_transform.rotation.cast<double>() * reference_position
                         + reference_transform.translation.cast<double>()).eval();
    reference_rotation = (reference_transform.rotation.cast<double>() * reference_rotation).eval();

    const Vector3d rotation_delta = Utility::R2ypr(reference_rotation * local_imu_rotation.transpose());
    if (!rotation_delta.allFinite() || !local_imu_position.allFinite() ||
        std::abs(rotation_delta.y()) > 12.0 || std::abs(rotation_delta.z()) > 12.0) {
        return false;
    }
    ScanTransform alignment;
    alignment.rotation = Utility::ypr2R(Vector3d(rotation_delta.x(), 0, 0)).cast<float>();
    alignment.translation = reference_position.cast<float>() - alignment.rotation * local_imu_position.cast<float>();
    if (!alignment.translation.allFinite()) {
        return false;
    }
    std::lock_guard<std::mutex> lock(m_render_feedback);
    if (current.scan_epoch == scan_epoch && scan_transforms.emplace(scan_epoch, alignment).second) {
        LOGI("Scan relocalized against keyframe %d with %zu inliers", reference.global_index, inlier_count);
        return true;
    }
    return false;
}

void ViewController::globalPoseGraphLoop() {
//-(void)globalLoopThread{
    while (!globalLoopThread_isCancelled) // while (![[NSThread currentThread] isCancelled])
    {
//        LOGI("THREAD: globalLoopThread(globalPoseGraphLoop)");
        if (start_global_optimization) {
            start_global_optimization = false;
            TS(globalPoseGraph);
            keyframe_database.optimize4DoFLoopPoseGraph(kf_global_index,
                                                        loop_correct_t,
                                                        loop_correct_r);
            {
                std::lock_guard<std::mutex> lock(vins.loop_data_mutex);
                vins.pending_drift_translation = loop_correct_t;
                vins.pending_drift_rotation = loop_correct_r;
                vins.has_pending_drift = true;
            }
            TE(globalPoseGraph);
            std::this_thread::sleep_for(
                    std::chrono::milliseconds(1170)); // [NSThread sleepForTimeInterval:1.17];
        }
        std::this_thread::sleep_for(
                std::chrono::milliseconds(30)); // [NSThread sleepForTimeInterval:0.03];
    }
}

void ViewController::imuStopUpdate() {

    ASensorManager *sensorManager = ASensorManager_getInstance();
    assert(sensorManager != NULL);
    const ASensor *accelerometer = ASensorManager_getDefaultSensor(sensorManager,
                                                                   ASENSOR_TYPE_ACCELEROMETER);
    const ASensor *gyroscope = ASensorManager_getDefaultSensor(sensorManager,
                                                               ASENSOR_TYPE_GYROSCOPE);

    ASensorEventQueue_disableSensor(accelerometerEventQueue, accelerometer);
    ASensorEventQueue_disableSensor(gyroscopeEventQueue, gyroscope);
}

void ViewController::imuStartUpdate() {

    ASensorManager *sensorManager = ASensorManager_getInstance();
    assert(sensorManager != NULL);

    ALooper *looper = ALooper_forThread();
    if (looper == NULL)
        looper = ALooper_prepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS);
    assert(looper != NULL);

    accelerometerEventQueue = ASensorManager_createEventQueue(sensorManager, looper,
                                                              LOOPER_ID_USER, NULL,
                                                              NULL);
    assert(accelerometerEventQueue != NULL);
    const ASensor *accelerometer = ASensorManager_getDefaultSensor(sensorManager,
                                                                   ASENSOR_TYPE_ACCELEROMETER);
    assert(accelerometer != NULL);
    auto status = ASensorEventQueue_enableSensor(accelerometerEventQueue,
                                                 accelerometer);
    assert(status >= 0);
    status = ASensorEventQueue_setEventRate(accelerometerEventQueue,
                                            accelerometer,
                                            SENSOR_REFRESH_PERIOD_US);
    assert(status >= 0);

    gyroscopeEventQueue = ASensorManager_createEventQueue(sensorManager, looper,
                                                          LOOPER_ID_USER, process_imu_sensor_events,
                                                          NULL);
    assert(gyroscopeEventQueue != NULL);
    const ASensor *gyroscope = ASensorManager_getDefaultSensor(sensorManager,
                                                               ASENSOR_TYPE_GYROSCOPE);
    assert(gyroscope != NULL);
    status = ASensorEventQueue_enableSensor(gyroscopeEventQueue,
                                            gyroscope);
    assert(status >= 0);
    status = ASensorEventQueue_setEventRate(gyroscopeEventQueue,
                                            gyroscope,
                                            SENSOR_REFRESH_PERIOD_US);
    assert(status >= 0);

    LOGI("IMU EventQueues initialized and started");
}

int ViewController::process_imu_sensor_events(int fd, int events, void *data) {
    static ASensorEvent acclEvent;
    static double acclEventTimestamp = -1.0;
    ASensorEvent gyroEvent;

    while (ASensorEventQueue_getEvents(gyroscopeEventQueue, &gyroEvent, 1) > 0) {
        assert(gyroEvent.type == ASENSOR_TYPE_GYROSCOPE);


        double timeStampGyro = timeStampToSec(gyroEvent.timestamp);
//        LOGI("IMU gyro event timeStamp: %lf", timeStampGyro);
        //The timestamp is the amount of time in seconds since the device booted.
        assert(timeStampGyro > 0);

        IMU_MSG gyro_msg;
        gyro_msg.header = timeStampGyro;
        // ASENSOR_TYPE_GYROSCOPE is the calibrated sensor. Its values live in
        // the generic vector union member; uncalibrated_gyro is only valid for
        // ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED. The estimator fixes gyro bias
        // to zero, so feeding the calibrated values is required for a
        // consistent IMU model.
        gyro_msg.gyr << gyroEvent.vector.x,
                gyroEvent.vector.y,
                gyroEvent.vector.z;

        if (instance->gyro_buf.size() == 0) {
            LOGI("gyro interpolation buffer empty. should only happen once.");
            instance->gyro_buf.push_back(gyro_msg);
            instance->gyro_buf.push_back(gyro_msg);
            continue;
        } else if (gyro_msg.header <= instance->gyro_buf[1].header) {
            // Apparently events can be fired twice
            // Drop this event as it isn't more recent than the last one
            continue;
        } else {
            instance->gyro_buf[0] = instance->gyro_buf[1];
            instance->gyro_buf[1] = gyro_msg;
        }

        if (instance->imu_prepare < 10) {
            instance->imu_prepare++;
            continue;
        }

        while (acclEventTimestamp < instance->gyro_buf[0].header) {
//            LOGI("acclEventTimestamp < gyroEvent.timestamp: %lf < %lf", acclEventTimestamp , instance->gyro_buf[0].header);
            ssize_t numEvents;
            while ((numEvents = ASensorEventQueue_getEvents(accelerometerEventQueue, &acclEvent,
                                                            1)) == 0) {
//                LOGI("having to wait for accl event");
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            assert(numEvents == 1);
            assert(acclEvent.type == ASENSOR_TYPE_ACCELEROMETER);

            acclEventTimestamp = timeStampToSec(acclEvent.timestamp);

//            LOGI("IMU accl event timeStamp: %lf", timeStampAccl);
            shared_ptr<IMU_MSG> acc_msg(new IMU_MSG());
            acc_msg->header = acclEventTimestamp;
            // TODO: Apply a matrix multiplication to enable use of different coordinate systems
            // in Android the unit is m/s^2 in iOS it is g (9.8m/s^2)
            acc_msg->acc << acclEvent.acceleration.x,
                    acclEvent.acceleration.y,
                    acclEvent.acceleration.z;
            instance->cur_acc = acc_msg;
        }
//        LOGI("waited for accl event: %lf >= %lf", acclEventTimestamp, instance->gyro_buf[0].header);
        if (instance->gyro_buf[1].header < acclEventTimestamp) {
            LOGE("having to wait for fitting gyro event"); // This should not happen if the frequency is the same
            continue;
        }


        //interpolation
        ImuPtr imu_msg(new IMU_MSG());
//        LOGI("instance->cur_acc->header: \t\t%lf \ninstance->gyro_buf[0].header: \t%lf \ninstance->gyro_buf[1].header: \t%lf", instance->cur_acc->header, instance->gyro_buf[0].header, instance->gyro_buf[1].header);
        if (instance->cur_acc->header >= instance->gyro_buf[0].header &&
            instance->cur_acc->header < instance->gyro_buf[1].header) {
            imu_msg->header = instance->cur_acc->header;
//            imu_msg->header = (double)cv::getTickCount() / cv::getTickFrequency();
            imu_msg->acc = instance->cur_acc->acc;
            imu_msg->gyr = instance->gyro_buf[0].gyr +
                           (instance->gyro_buf[1].gyr - instance->gyro_buf[0].gyr) *
                           (instance->cur_acc->header - instance->gyro_buf[0].header) /
                           (instance->gyro_buf[1].header - instance->gyro_buf[0].header);
            //printf("imu gyro update %lf %lf %lf\n", instance.gyro_buf[0].header, imu_msg->header, instance.gyro_buf[1].header);
            //printf("imu inte update %lf %lf %lf %lf\n", imu_msg->header, instance.gyro_buf[0].gyr.x(), imu_msg->gyr.x(), instance.gyro_buf[1].gyr.x());
        } else {
            LOGE("imu error %lf %lf %lf\n", instance->gyro_buf[0].header, instance->cur_acc->header,
                 instance->gyro_buf[1].header);
            continue;
        }


        //TODO: add playback and recording back in

        instance->recv_imu(imu_msg);
    }

    //should return 1 to continue receiving callbacks, or 0 to unregister                                                                                                                           
    return 1;
}

void ViewController::saveDataLoop() {
//-(void)saveData{
    while (!saveData_isCancelled) // while (![[NSThread currentThread] isCancelled])
    {
//        LOGI("THREAD: saveDataLoopThread(saveDataLoop)");
        // TODO: translate @autoreleasepool functionality
//            {
        if (!imgDataBuf.empty()) {
            LOGI("saveDataLoop: Trying to save something");
            IMG_DATA tmp_data;
            tmp_data = imgDataBuf.front();
            imgDataBuf.pop();
            recordImageTime(tmp_data); // [self recordImageTime:tmp_data];
            recordImage(tmp_data); // [self recordImage:tmp_data];
            imageDataIndex++;
            //__android_log_print(ANDROID_LOG_INFO, APPNAME, "record: %lf %lu",tmp_data.header,imageDataIndex);
        }
//            }
        std::this_thread::sleep_for(
                std::chrono::milliseconds(40)); // [NSThread sleepForTimeInterval:0.04];
    }
}

DeviceType ViewController::deviceName() {
//DeviceType deviceName()
//{
    // Added devicetype Galaxy S7
    return DeviceType::Mix2;
    /*
    struct utsname systemInfo;
    uname(&systemInfo);

    NSString *device = [NSString stringWithCString:systemInfo.machine
    encoding:NSUTF8StringEncoding];
    DeviceType device_type;
    if(([device compare:@"iPhone9,1"] == NSOrderedSame) ||
    ([device compare:@"iPhone9,3"] == NSOrderedSame))
    {
        printf("Device iPhone7\n");
        device_type = iPhone7;
    }
    else if(([device compare:@"iPhone9,2"] == NSOrderedSame) ||
    ([device compare:@"iPhone9,4"] == NSOrderedSame))
    {
        printf("Device iPhone7 plus\n");
        device_type = iPhone7P;
    }
    else if(([device compare:@"iPhone8,2"] == NSOrderedSame))
    {
        printf("Device iPhone6s plus\n");
        device_type = iPhone6sP;
    }
    else if(([device compare:@"iPhone8,1"] == NSOrderedSame))
    {
        printf("Device iPhone6s\n");
        device_type = iPhone6s;
    }
    else if(([device compare:@"iPad6,3"] == NSOrderedSame)||
    ([device compare:@"iPad6,4"] == NSOrderedSame))
    {
        printf("Device iPad pro 9.7\n");
        device_type = iPadPro97;
    }
    else if(([device compare:@"iPad6,7"] == NSOrderedSame)||
    ([device compare:@"iPad6,8"] == NSOrderedSame))
    {
        printf("Device iPad pro 12.9\n");
        device_type = iPadPro129;
    }
    else
    {
        printf("Device undefine\n");
        device_type = unDefine;
    }
    return device_type;
    */
}

bool ViewController::iosVersion() {
//bool iosVersion()
//{
    return true;
    /*
    NSComparisonResult order = [[UIDevice currentDevice].systemVersion compare: @"10.2.1" options: NSNumericSearch];
    if (order == NSOrderedSame || order == NSOrderedDescending) {
        printf("system version >= 10.2.1\n");
        return true;
    } else {
        printf("system version < 10.2.1\n");
        return false;
    }
    */
}

/**
 * Sets info-texts that will later be displayed on screen
 * Reason:
 * The android system is extremely hard to convince to change ui elements from anywhere 
 * else than a specific jni call from the ui thread itself
 */
void ViewController::showInputView() {
//- (void)showInputView
//{
//    LOGI("updating Texts");

//    jstring jstr; // NSString *stringView;
    std::ostringstream oss;

    static bool finish_init = false;

    viewUpdateMutex.lock();
    if (vins.solver_flag != vins.NON_LINEAR) {
        finish_init = false;
        switch (vins.init_status) {
            case VINS::InitStatus::FAIL_IMU: // vins.FAIL_IMU:
                oss
                        << "STA: FAIL_IMU"; // stringView = [NSString stringWithFormat:@"STA: FAIL_IMU"];
                break;
            case VINS::InitStatus::FAIL_PARALLAX:
                oss
                        << "STA: FAIL_PARA"; // stringView =[NSString stringWithFormat:@"STA: FAIL_PARA"];
                break;
            case VINS::InitStatus::FAIL_RELATIVE:
                oss
                        << "STA: FAIL_RELA"; // stringView =[NSString stringWithFormat:@"STA: FAIL_RELA"];
                break;
            case VINS::InitStatus::FAIL_SFM:
                oss << "STA: FAIL_SFM"; // stringView =[NSString stringWithFormat:@"STA: FAIL_SFM"];
                break;
            case VINS::InitStatus::FAIL_PNP:
                oss << "STA: FAIL_PNP"; // stringView =[NSString stringWithFormat:@"STA: FAIL_PNP"];
                break;
            case VINS::InitStatus::FAIL_ALIGN:
                oss
                        << "STA: FAIL_ALIGN"; // stringView =[NSString stringWithFormat:@"STA: FAIL_ALIGN"];
                break;
            case VINS::InitStatus::FAIL_CHECK:
                oss
                        << "STA: FAIL_COST"; // stringView =[NSString stringWithFormat:@"STA: FAIL_COST"];
                break;
            case VINS::InitStatus::SUCC:
                oss << "STA: SUCC!"; // stringView =[NSString stringWithFormat:@"STA: SUCC!"];
                break;
            default:
                oss << "STA: ";
                break;
        }
//        env->CallVoidMethod(tvX, setTextMethod, tempJStr); // [_X_label setText:stringView];
        tvXText = oss.str();
        oss.str("");
        oss.clear();

        oss << "FAIL: " << vins.fail_times
            << " times"; // stringView =[NSString stringWithFormat:@"FAIL: %d times", vins.fail_times];
//        env->CallVoidMethod(tvY, setTextMethod, env->NewStringUTF(oss.str().c_str())); // [_Y_label setText:stringView];
        tvYText = oss.str();
        oss.str("");
        oss.clear();

        oss << "PARALLAX: "
            << vins.parallax_num_view; // stringView =[NSString stringWithFormat:@"PARALLAX: %d", vins.parallax_num_view];
//        env->CallVoidMethod(tvZ, setTextMethod, env->NewStringUTF(oss.str().c_str())); // [_Z_label setText:stringView];
        tvZText = oss.str();
        oss.str("");
        oss.clear();

        oss << "Initializing: "
            << vins.initProgress; // stringView =[NSString stringWithFormat:@"Initializing: %d%%", vins.initProgress];
//        env->CallVoidMethod(tvFeature, setTextMethod, env->NewStringUTF(oss.str().c_str())); // [_feature_label2 setText:stringView];
        tvTotalText = oss.str();
        oss.str("");
        oss.clear();

        // [_feature_label2 setHidden:NO];
        // [_feature_label3 setHidden:NO];
        // [indicator setHidden:NO];
        // [featureImageView setHidden:NO];
        initImageVisible = true;
    } else {
        if (finish_init == false) {
            // Hide init UI
            // [_feature_label2 setHidden:YES];
            // [_feature_label3 setHidden:YES];
            // [indicator setHidden:YES];
            // [featureImageView setHidden:YES];
            initImageVisible = false;

            start_show = true;
            finish_init = true;
        }

        float x_view = (float) vins.correct_Ps[frame_cnt][0];
        float y_view = (float) vins.correct_Ps[frame_cnt][1];
        float z_view = (float) vins.correct_Ps[frame_cnt][2];
        if (x_view_last == -5000) {
            x_view_last = x_view;
            y_view_last = y_view;
            z_view_last = z_view;
        }
        total_odom += sqrt(pow((x_view - x_view_last), 2) +
                           pow((y_view - y_view_last), 2) +
                           pow((z_view - z_view_last), 2));
        x_view_last = x_view;
        y_view_last = y_view;
        z_view_last = z_view;

        oss << "X: " << x_view; // stringView =[NSString stringWithFormat:@"X:%.2f", x_view];
//        env->CallVoidMethod(tvX, setTextMethod, env->NewStringUTF(oss.str().c_str())); // [_X_label setText:stringView];
        tvXText = oss.str();
        oss.str("");
        oss.clear();

        oss << "TOTAL: "
            << total_odom; // stringView =[NSString stringWithFormat:@"TOTAL:%.2f", total_odom];
        // stringView = [NSString stringWithFormat:@"COST:%.2lf",vins.final_cost];
        // stringView = [NSString stringWithFormat:@"COST: %d, %.2lf",vins.visual_factor_num, vins.visual_cost];
//        env->CallVoidMethod(tvTotal, setTextMethod, env->NewStringUTF(oss.str().c_str())); // [_total_odom_label setText:stringView];
        tvTotalText = oss.str();
        oss.str("");
        oss.clear();

        oss << "Y: " << y_view; // stringView =[NSString stringWithFormat:@"Y:%.2f", y_view];
//        env->CallVoidMethod(tvY, setTextMethod, env->NewStringUTF(oss.str().c_str())); // [_Y_label setText:stringView];
        tvYText = oss.str();
        oss.str("");
        oss.clear();

        oss << "Z: " << z_view; // stringView =[NSString stringWithFormat:@"Z:%.2f", z_view];
//        env->CallVoidMethod(tvZ, setTextMethod, env->NewStringUTF(oss.str().c_str())); // [_Z_label setText:stringView];
        tvZText = oss.str();
        oss.str("");
        oss.clear();
    }
    oss << "BUF: "
        << waiting_lists; // stringView =[NSString stringWithFormat:@"BUF:%d", waiting_lists];
//    env->CallVoidMethod(tvBuf, setTextMethod, env->NewStringUTF(oss.str().c_str())); // [_buf_label setText:stringView];
    tvBufText = oss.str();
    oss.str("");
    oss.clear();

    // NSString *stringZ = [NSString stringWithFormat:@"Z:%.2f",z_view, vins.f_manager.getFeatureCount()];
    if (loop_old_index != -1) {
        oss << "LOOP with: "
            << loop_old_index; // stringView =[NSString stringWithFormat:@"LOOP with %d", loop_old_index];
//        env->CallVoidMethod(tvLoop, setTextMethod, env->NewStringUTF(oss.str().c_str())); // [_loop_label setText:stringView];
        tvLoopText = oss.str();
        oss.str("");
        oss.clear();
    }
    oss << "FEATURE: "
        << vins.feature_num; // stringView =[NSString stringWithFormat:@"FEATURE: %d", vins.feature_num];
//    env->CallVoidMethod(tvFeature, setTextMethod, env->NewStringUTF(oss.str().c_str())); // [_feature_label setText:stringView];
    tvFeatureText = oss.str();
    oss.str("");
    oss.clear();

    viewUpdateMutex.unlock();
}

NSTimeInterval ViewController::getLateast_imu_time() const { return lateast_imu_time; }

void ViewController::switchUI(bool isChecked) {
    if (isChecked) {
        // self.switchUIAREnabled = YES;

        printf("show AR\n");
        ui_main = true;
        box_in_AR = true;
        USE_PNP = false;
        imageCacheEnabled = cameraMode && !USE_PNP;
    } else {
        // self.switchUIAREnabled = NO;

        ui_main = false;
        if (box_in_AR)
            box_in_trajectory = true;
        USE_PNP = false;
        imageCacheEnabled = cameraMode && !USE_PNP;
        printf("show VINS\n");
    }
}

void ViewController::loopButtonPressed(bool isChecked) {
    if (isChecked) {
        LOOP_CLOSURE = true;
        LOGI("Loop Closure enabled");
    } else {
        LOOP_CLOSURE = false;
        LOGI("Loop Closure disabled");
    }
}

void ViewController::recv_imu(const ImuConstPtr &imu_msg) {
    instance->lateast_imu_time = imu_msg->header;

    //img_msg callback
    {
        IMU_MSG_LOCAL imu_msg_local;
        imu_msg_local.header = imu_msg->header;
        imu_msg_local.acc = imu_msg->acc;
        imu_msg_local.gyr = imu_msg->gyr;

        instance->m_imu_feedback.lock();
        instance->local_imu_msg_buf.push(imu_msg_local);
        instance->m_imu_feedback.unlock();
    }
    instance->m_buf.lock();
    instance->imu_msg_buf.push(imu_msg);
    //__android_log_print(ANDROID_LOG_INFO, APPNAME, "IMU_buf timestamp %lf, acc_x = %lf",imu_msg_buf.front()->header,imu_msg_buf.front()->acc.x());
    instance->m_buf.unlock();
    instance->con.notify_one();
}
