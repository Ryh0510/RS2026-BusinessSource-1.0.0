#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <vector>

// Double-sided, nearest forward surface hit. All inputs use world metres.
class WorkpieceRaycaster {
public:
    using Triangle = std::array<Eigen::Vector3d, 3>;
    explicit WorkpieceRaycaster(std::vector<Triangle> triangles) : triangles_(std::move(triangles)) {
        order_.resize(triangles_.size()); std::iota(order_.begin(), order_.end(), 0);
        if(!order_.empty()) build(0, int(order_.size()));
    }
    bool firstHit(const Eigen::Vector3d& origin, const Eigen::Vector3d& direction, Eigen::Vector3d& hit) const {
        if(nodes_.empty() || !origin.allFinite() || !direction.allFinite() || direction.norm()<1e-12) return false;
        const Eigen::Vector3d d=direction.normalized();
        double best=std::numeric_limits<double>::infinity();
        visit(0,origin,d,best);
        if(!std::isfinite(best)) return false;
        hit=origin+best*d; return true;
    }
private:
    struct Node { Eigen::AlignedBox3d box; int begin=0,end=0,left=-1,right=-1; };
    std::vector<Triangle> triangles_;
    std::vector<int> order_;
    std::vector<Node> nodes_;
    int build(int begin,int end) {
        const int id=int(nodes_.size()); nodes_.emplace_back();
        Node node; node.begin=begin;node.end=end;
        for(int i=begin;i<end;++i) for(const auto& p:triangles_[order_[i]]) node.box.extend(p);
        if(end-begin>8) {
            Eigen::Index axis; node.box.sizes().maxCoeff(&axis);
            const int middle=(begin+end)/2;
            std::nth_element(order_.begin()+begin,order_.begin()+middle,order_.begin()+end,[&](int a,int b){
                return triangles_[a][0][axis]+triangles_[a][1][axis]+triangles_[a][2][axis] <
                    triangles_[b][0][axis]+triangles_[b][1][axis]+triangles_[b][2][axis];
            });
            node.left=build(begin,middle);node.right=build(middle,end);
        }
        nodes_[id]=node;return id;
    }
    void visit(int id,const Eigen::Vector3d& o,const Eigen::Vector3d& d,double& best) const {
        const auto& node=nodes_[id]; double low=0,high=best;
        for(int axis=0;axis<3;++axis) {
            if(std::abs(d[axis])<1e-15) { if(o[axis]<node.box.min()[axis] || o[axis]>node.box.max()[axis])return; }
            else {
                double a=(node.box.min()[axis]-o[axis])/d[axis],b=(node.box.max()[axis]-o[axis])/d[axis];
                if(a>b)std::swap(a,b);low=std::max(low,a);high=std::min(high,b);if(high<low)return;
            }
        }
        if(node.left>=0) {visit(node.left,o,d,best);visit(node.right,o,d,best);return;}
        for(int i=node.begin;i<node.end;++i) {
            const auto& t=triangles_[order_[i]];
            const Eigen::Vector3d e1=t[1]-t[0],e2=t[2]-t[0],p=d.cross(e2);
            const double determinant=e1.dot(p);
            if(std::abs(determinant)<1e-14)continue;
            const Eigen::Vector3d s=o-t[0];const double u=s.dot(p)/determinant;
            if(u<0 || u>1)continue;
            const Eigen::Vector3d q=s.cross(e1);const double v=d.dot(q)/determinant;
            if(v<0 || u+v>1)continue;
            const double distance=e2.dot(q)/determinant;
            if(distance>=-1e-9 && distance<best)best=std::max(0.0,distance);
        }
    }
};
