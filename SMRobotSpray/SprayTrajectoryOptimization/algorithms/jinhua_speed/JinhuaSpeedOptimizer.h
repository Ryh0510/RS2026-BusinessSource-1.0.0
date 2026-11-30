#pragma once
#include <Eigen/Geometry>
#include <array>
#include <atomic>
#include <functional>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>
namespace jinhua_speed {
using Json=nlohmann::json;
using Vec=std::array<double,3>;
using Triangle=std::array<Vec,3>;
using Parameters=std::array<double,20>;
struct Plan {
    std::vector<Eigen::Isometry3d> poses;
    std::vector<double> times;
    std::vector<bool> spray;
};
struct Surface {
    std::vector<Triangle> triangles;
    // Optional original analysis vertices (including repeated STL corners).
    // Equal weight per vertex matches coating-analysis statistics.
    std::vector<Vec> positions,normals;
};
struct Options {
    double minimumSpeed=300,maximumSpeed=700;
    double maximumNeighborRatio=1.5;
    double spatialStep=2.; // mm; validation uses half this value.
    double angularStep=.03490658503988659;
    double maximumTimeStep=.02;
    double smoothness=.002;
    int trainingSamples=12000,validationSamples=36000,iterations=220;
    double maximumThicknessSpread=0.; // um; zero disables only the spread guard.
    double localUniformityWeight=1.;
    double spreadPenalty=.1;
    double maximumCvPercent=5.;
    double spreadSmoothing=.025; // um; affects optimization, never acceptance.
    std::vector<size_t> criticalVertices;
    std::vector<double> initialTimes;
    bool negativeZ=true;
    Eigen::Vector3d feedAxis=Eigen::Vector3d::UnitY();
};
struct Field {std::vector<Vec> positions;std::vector<double> before,after,weights;};
struct Result {Plan plan;Json report;Field validationField;};
struct Context {
    const std::atomic_bool& cancelled;
    std::function<void(double,const std::string&)> progress;
    void check()const;
    void report(double value,const std::string& text)const;
};
Parameters defaultParameters();
Result optimize(const Surface&,const Plan&,const Parameters&,const Options&,const Context&);
Result compare(const Surface&,const Plan&,const Plan&,const Parameters&,const Options&,const Context&);
// Spatial metrics use distinct surface locations; coating-analysis CV keeps all original vertices.
Json localUniformityMetrics(const Surface&,const std::vector<double>&,const Options&,const Context&,std::vector<size_t>* worstVertices=nullptr);
bool numericalRegression();
}
