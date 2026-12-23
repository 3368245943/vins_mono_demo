#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

// Delta maps current local axes to the previous local axes.
// For the same physical rotation, log(delta_imu)=R_IC*log(delta_camera).
class OnlineExtrinsicShadow {
public:
    using V=Eigen::Vector3d; using M=Eigen::Matrix3d;
    enum State { Collecting=3, MultiAxis=4, Inconsistent=5, Candidate=6, NoGain=7 };
    struct Result {
        State state=Collecting; int count=0; double change=0., base=0., error=0.;
        M rotation=M::Identity();
    };
    explicit OnlineExtrinsicShadow(M prior) : prior_(prior) {}
    static double angle(const M& r) { return Eigen::AngleAxisd(r).angle(); }
    static V log(const M& r) { Eigen::AngleAxisd a(r);return a.angle()*a.axis(); }
    static M exp(const V& v) {
        const double n=v.norm();
        return n<1e-12 ? M(M::Identity()) : Eigen::AngleAxisd(n,v/n).toRotationMatrix();
    }
    struct Pair {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        V camera, imu;
    };
    using Pairs=std::deque<Pair,Eigen::aligned_allocator<Pair>>;
    bool add(const M& cam,const M& imu) {
        if(!cam.allFinite()||!imu.allFinite()||std::abs(cam.determinant()-1.)>.01||std::abs(imu.determinant()-1.)>.01)
            return false;
        const V c=log(cam),i=log(imu);
        if(i.norm()<.075||i.norm()>.70||c.norm()<.055||std::abs(i.norm()-c.norm())>std::max(.023,.23*i.norm()) ||
            (prior_*c-i).norm()>.10)return false;
        if(pairs_.size()==72)pairs_.pop_front();
        pairs_.push_back({c,i});return true;
    }
    void reset(){pairs_.clear();}
    int count()const{return static_cast<int>(pairs_.size());}
    Result solve()const {
        Result r; r.count=count();r.rotation=prior_;
        if(r.count<15)return r;
        const int n=r.count*2/3;
        M coverage=M::Zero();
        for(int j=0;j<n;++j){V d=pairs_[j].imu.normalized();coverage+=d*d.transpose();}
        Eigen::JacobiSVD<M> components(coverage);
        if(components.singularValues()(1)/components.singularValues()(0)<.20){
            r.state=MultiAxis;return r;
        }
        M rot=prior_;
        for(int k=0;k<4;++k) {
            M H=M::Zero();
            for(int j=0;j<n;++j){const auto& a=pairs_[j];double e=(rot*a.camera-a.imu).norm();
                H+=std::min(1.,.025/std::max(1e-9,e))*a.imu*a.camera.transpose();}
            Eigen::JacobiSVD<M> svd(H,Eigen::ComputeFullU|Eigen::ComputeFullV);
            M s=M::Identity(); s(2,2)=(svd.matrixU()*svd.matrixV().transpose()).determinant()>0?1.:-1.;
            rot=svd.matrixU()*s*svd.matrixV().transpose();
        }
        std::vector<double> before,after;
        M held=M::Zero();
        for(int j=n;j<r.count;++j){const auto& a=pairs_[j];V d=a.imu.normalized();held+=d*d.transpose();
            before.push_back((prior_*a.camera-a.imu).norm());after.push_back((rot*a.camera-a.imu).norm());}
        Eigen::JacobiSVD<M> validation_coverage(held);
        if(validation_coverage.singularValues()(1)/validation_coverage.singularValues()(0)<.12){
            r.state=MultiAxis;return r;
        }
        std::sort(before.begin(),before.end());std::sort(after.begin(),after.end());
        r.base=before[before.size()/2];r.error=after[after.size()/2];
        r.change=angle(rot*prior_.transpose());
        if(r.change>.174533||r.error>.025||after[(after.size()*9)/10]>.045){r.state=Inconsistent;return r;}
        if(r.base-r.error<.003||r.error>r.base*.80){r.state=NoGain;return r;}
        r.rotation=rot;r.state=Candidate;return r;
    }
private:
    const M prior_; Pairs pairs_;
};
