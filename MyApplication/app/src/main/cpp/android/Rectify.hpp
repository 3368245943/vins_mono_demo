#pragma once
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include "../../../../libs/VINS-Mobile-master/VINS_ios/K90Camera.hpp"
namespace k90 {
struct Rectifier {
    cv::Mat map1, map2;
    Rectifier() {
        const cv::Mat K=(cv::Mat_<double>(3,3)<<fx,0,cx,0,fy,cy,0,0,1);
        const cv::Mat D=(cv::Mat_<double>(1,4)<<k1,k2,p1,p2);
        cv::initUndistortRectifyMap(K,D,cv::Mat(),K,cv::Size(640,480),CV_16SC2,map1,map2);
    }
};
inline cv::Mat rectify(const cv::Mat& raw) {
    static const Rectifier maps;
    cv::Mat out;
    cv::remap(raw,out,maps.map1,maps.map2,cv::INTER_LINEAR,cv::BORDER_REPLICATE);
    return out;
}
}
