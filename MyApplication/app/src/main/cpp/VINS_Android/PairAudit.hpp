#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <iomanip>
#include <locale>
#include <vector>

// Diagnostic copy only. No estimator or map references retained.
struct PairAudit {
    using V = Eigen::Vector3d;
    using M = Eigen::Matrix3d;
    using Key = std::pair<int,int>;
    struct Sample {
        int frame=0, views=0, valid=0;
        V x=V::Zero();
        double z=0, angle=0, fit=0;
    };
    struct Row {
        Sample pass, first, later;
        int index=-1, test=0;
        V initialMap=V::Zero(), origin=V::Zero(), axis=V::Zero();
        double oldPx=-1, newPx=-1, mapShift=-1, exportShift=-1;
    };
    bool enabled=false;
    int frame=0;
    std::map<Key,Row> rows;
    std::vector<Key> pending;
    void candidate(int epoch,int id,int index,const Sample &s,const V &origin,
                   const V &axis,const M &R,const V &t) {
        if(!enabled) return;
        Key k{epoch,id};
        if(rows.size()>=2048 && !rows.count(k)) return;
        Row &r=rows[k];
        if(!r.pass.frame) r.pass=s;
        if(index<0) return;
        if(r.index<0) {
            r.index=index; r.first=s; r.initialMap=R*s.x+t;
            r.origin=origin; r.axis=axis;
        } else if(r.index==index && !r.later.frame && s.frame>r.first.frame) {
            r.later=s;
            r.mapShift=(R*r.first.x+t-r.initialMap).norm();
            pending.push_back(k);
        }
    }
    // Called BEFORE processImage. Only the immediately following frame is eligible.
    void next(int epoch,bool reliable,const M &rotation,const V &center,
              const std::map<int,V> &rays,double fx,double fy) {
        ++frame;
        for(const Key &k:pending) {
            Row &r=rows.at(k);
            auto it=rays.find(k.second);
            if(!reliable || k.first!=epoch || it==rays.end() || frame!=r.later.frame+1) continue;
            auto error=[&](const V &x) {
                V p=rotation.transpose()*(x-center);
                if(!p.allFinite() || p.z()<=0.0) return -1.;
                return std::hypot(fx*(p.x()/p.z()-it->second.x()),fy*(p.y()/p.z()-it->second.y()));
            };
            double a=error(r.first.x), b=error(r.later.x);
            if(std::isfinite(a)&&std::isfinite(b)&&a>=0&&b>=0) {
                r.test=frame; r.oldPx=a; r.newPx=b;
            }
        }
        pending.clear();
    }
    std::string csv() const {
        std::ostringstream out;
        out.imbue(std::locale::classic());
        out<<std::setprecision(10)<<"epoch,id,index";
        for(auto name:{"pass","first","later"})
            for(auto col:{"frame","x","y","z","views","valid","angle_deg","anchor_z","fit_px"})
                out<<','<<name<<'_'<<col;
        out<<",local_m,later_in_first_z,map_only_m,export_only_m,test_frame,first_test_px,later_test_px\n";
        for(const auto &entry:rows) {
            const Row &r=entry.second;
            out<<entry.first.first<<','<<entry.first.second<<','<<r.index;
            for(auto s:{&r.pass,&r.first,&r.later})
                out<<','<<s->frame<<','<<s->x.x()<<','<<s->x.y()<<','<<s->x.z()<<','<<s->views
                   <<','<<s->valid<<','<<s->angle<<','<<s->z<<','<<s->fit;
            out<<','<<(r.later.frame?(r.later.x-r.first.x).norm():-1.)
               <<','<<(r.later.frame?r.axis.dot(r.later.x-r.origin):-1.)
               <<','<<r.mapShift<<','<<r.exportShift<<','<<r.test<<','<<r.oldPx<<','<<r.newPx<<'\n';
        }
        return out.str();
    }
};
