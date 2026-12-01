#include <SprayThicknessPrediction/SprayFootprintRemesher.h>
#include <CGAL/AABB_traits.h>
#include <CGAL/AABB_triangle_primitive.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <fstream>
#include <string_view>
#include <stdexcept>

using namespace spraythickness;
using sprayworkpiece::WorkpieceModel;
using sprayworkpiece::SurfaceSample;
using Eigen::Vector3d;

namespace
{
    void check(bool condition, const std::string& error)
    {
        if(!condition) { throw std::runtime_error(error); }
    }

    void add(WorkpieceModel& mesh, const Vector3d& p)
    {
        SurfaceSample sample;
        sample.position = p;
        mesh.addSample(sample);
    }

    WorkpieceModel plate(double width = 0.060)
    {
        WorkpieceModel mesh;
        add(mesh, {0, 0, 0}); add(mesh, {width, 0, 0});
        add(mesh, {width, width, 0}); add(mesh, {0, width, 0});
        mesh.triangleIndices = {0, 1, 2, 0, 2, 3};
        return mesh;
    }

    void checkMesh(const WorkpieceModel& mesh, const SprayFootprintRemeshReport& report, int n)
    {
        check(report.success, report.message);
        check(report.verifiedMinTrianglesInFootprint >= n && report.verifiedMeanTrianglesInFootprint >= n,
            "Coverage check failed.");
        check(report.verificationCenters > 0 && report.outputTriangleCount == mesh.triangleIndices.size() / 3,
            "Invalid report counts.");
        for(auto index : mesh.triangleIndices) { check(index < mesh.samples.size(), "Index out of range."); }
        for(const auto& v : mesh.samples) {
            check(v.areaWeight > 0 && std::abs(v.normal.norm() - 1) < 1e-10, "Invalid sample weights or normals.");
        }
        std::cout << "N=" << n << " faces=" << report.outputTriangleCount << " certified="
            << report.verifiedMinTrianglesInFootprint << " median-angle=" << report.minAngleDegreesMedian
            << " seconds=" << report.elapsedSeconds << '\n';
    }

    void testPlate()
    {
        const auto input = plate();
        for(int n : {10, 20, 50}) {
            SprayFootprintRemeshOptions options;
            options.minTrianglesPerFootprint = n;
            const auto [mesh, report] = remeshWorkpieceForFootprint(input, options);
            checkMesh(mesh, report, n);
            check(report.minAngleDegreesMedian > 45.0, "Plate median minimum angle must exceed 45 degrees.");
            const double radius = std::sqrt(report.footprintMajorHalfAxisMeters * report.footprintMinorHalfAxisMeters);
            for(double y = radius; y <= 0.060 - radius; y += 0.0017) {
                for(double x = radius; x <= 0.060 - radius; x += 0.0019) {
                    int inside = 0;
                    const Vector3d p(x, y, 0);
                    for(std::size_t i = 0; i < mesh.triangleIndices.size(); i += 3) {
                        const Vector3d c = (mesh.samples[mesh.triangleIndices[i]].position
                            + mesh.samples[mesh.triangleIndices[i + 1]].position
                            + mesh.samples[mesh.triangleIndices[i + 2]].position) / 3;
                        inside += (p - c).norm() < report.footprintMinorHalfAxisMeters;
                    }
                    check(inside >= n, "Independent off-centroid coverage check failed.");
                }
            }
        }
    }

    void testCylinder()
    {
        WorkpieceModel input;
        constexpr std::uint32_t sides = 64;
        constexpr double r = 0.030;
        constexpr double step = 6.283185307179586 / sides;
        for(int k = 0; k < 2; ++k) {
            for(std::uint32_t i = 0; i < sides; ++i) { add(input, {r * std::cos(i * step), r * std::sin(i * step), k * 0.045}); }
        }
        for(std::uint32_t i = 0; i < sides; ++i) {
            const auto j = (i + 1) % sides;
            input.triangleIndices.insert(input.triangleIndices.end(), {i, j, j + sides, i, j + sides, i + sides});
        }
        const auto [mesh, report] = remeshWorkpieceForFootprint(input);
        checkMesh(mesh, report, 20);
        double maxError = 0.0;
        for(const auto& vertex : mesh.samples) {
            maxError = std::max(maxError, std::abs(vertex.position.head<2>().norm() - r));
        }
        check(maxError < 0.00005, "Cylinder vertex error exceeds 0.05 mm.");
    }

    void testActualMesh(const char* filename)
    {
        std::ifstream stream(filename, std::ios::binary);
        stream.seekg(80);
        std::uint32_t count = 0;
        stream.read(reinterpret_cast<char*>(&count), sizeof(count));
        check(stream.good() && count > 0 && count < 500000, "Unable to open the curved STL fixture.");
        WorkpieceModel input;
        input.samples.reserve(count * 3);
        input.triangleIndices.reserve(count * 3);
        for(std::uint32_t face = 0; face < count; ++face) {
            float values[12]{};
            stream.read(reinterpret_cast<char*>(values), sizeof(values));
            stream.ignore(2);
            check(stream.good(), "Truncated STL fixture.");
            for(int i = 3; i < 12; i += 3) {
                input.triangleIndices.push_back(static_cast<std::uint32_t>(input.samples.size()));
                add(input, Vector3d(values[i], values[i + 1], values[i + 2]) * 0.001);
            }
        }
        const auto [mesh, report] = remeshWorkpieceForFootprint(input);
        checkMesh(mesh, report, 20);
        using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
        using Triangle = Kernel::Triangle_3;
        using Primitive = CGAL::AABB_triangle_primitive<Kernel, std::vector<Triangle>::const_iterator>;
        const auto point = [](const Vector3d& position) {
            return Kernel::Point_3(position.x(), position.y(), position.z());
        };
        std::vector<Triangle> source;
        source.reserve(count);
        for(std::size_t i = 0; i < input.samples.size(); i += 3) {
            const Triangle triangle(point(input.samples[i].position), point(input.samples[i + 1].position),
                point(input.samples[i + 2].position));
            if(!triangle.is_degenerate()) { source.push_back(triangle); }
        }
        CGAL::AABB_tree<CGAL::AABB_traits<Kernel, Primitive>> surface(source.cbegin(), source.cend());
        surface.accelerate_distance_queries();
        double maximumSquared = 0.0;
        for(const auto& vertex : mesh.samples) {
            maximumSquared = std::max(maximumSquared, surface.squared_distance(point(vertex.position)));
        }
        const double maximumMillimeters = std::sqrt(maximumSquared) * 1000.0;
        std::cout << "STL maximum vertex-to-source distance: " << maximumMillimeters << " mm\n";
        check(maximumMillimeters < 0.05, "STL vertex-to-source distance exceeds 0.05 mm.");
    }

    void testMillionFaces()
    {
        const auto [mesh, report] = remeshWorkpieceForFootprint(plate(2.30));
        checkMesh(mesh, report, 20);
        check(report.outputTriangleCount >= 1000000, "The performance fixture did not reach one million faces.");
    }

    void testLocal()
    {
        const auto input = plate();
        SprayFootprintRemeshOptions options;
        options.targetFaceIndices = {0};
        const auto [mesh, report] = remeshWorkpieceForFootprint(input, options);
        checkMesh(mesh, report, 20);
        const auto base = mesh.triangleIndices.size() - 3;
        for(int i = 0; i < 3; ++i) {
            check(mesh.samples[mesh.triangleIndices[base + i]].position == input.samples[input.triangleIndices[3 + i]].position,
                "Untouched face changed.");
        }
        std::size_t matchingEdges = 0;
        for(std::size_t i = 0; i < base; i += 3) {
            for(std::size_t edge = 0; edge < 3; ++edge) {
                const auto a = mesh.triangleIndices[i + edge];
                const auto b = mesh.triangleIndices[i + (edge + 1) % 3];
                if(a == mesh.triangleIndices[base + 1] && b == mesh.triangleIndices[base]) { ++matchingEdges; }
            }
        }
        check(matchingEdges == 1, "The original selection seam is no longer conforming.");
    }

    void testLimits()
    {
        SprayFootprintRemeshOptions options;
        check(options.minTrianglesPerFootprint == 20 && options.sprayHeightMeters == 0.110, "Defaults changed.");
        const auto input = plate();
        options.minTrianglesPerFootprint = 0;
        check(!remeshWorkpieceForFootprint(input, options).second.success, "Invalid N was accepted.");
        options.minTrianglesPerFootprint = 20;
        options.sprayHeightMeters = 0;
        check(!remeshWorkpieceForFootprint(input, options).second.success, "Invalid height was accepted.");
        options = {};
        options.maxOutputTriangles = kMaxSprayFootprintTriangles * 2;
        const auto over = remeshWorkpieceForFootprint(plate(100), options);
        check(!over.second.success && over.first.empty() && over.second.message.find("8000000") != std::string::npos,
            "The hard 8 million face cap was bypassed.");
        options = {};
        options.maxOutputTriangles = 450;
        options.minTrianglesPerFootprint = 10;
        const auto limited = remeshWorkpieceForFootprint(input, options);
        check(!limited.second.success && limited.first.empty()
            && limited.second.message.find("Mesh exceeds the 450 face limit") != std::string::npos,
            "The incremental face limit did not stop CGAL growth.");
        int polls = 0;
        bool started = false;
        const auto stopped = remeshWorkpieceForFootprint(plate(0.22), {}, [&] {
            return started && ++polls >= 4;
        }, [&](int percent, const std::string&) { started |= percent >= 35; });
        check(stopped.second.cancelled && !stopped.second.success && stopped.first.empty() && polls == 4,
            "In-progress cancellation failed.");
    }
}

int main(int argc, char** argv)
{
    try {
        if(argc == 2 && std::string_view(argv[1]) == "--benchmark") {
            testMillionFaces();
        } else {
            testPlate();
            testCylinder();
            testLocal();
            testLimits();
            if(argc == 2) { testActualMesh(argv[1]); }
        }
        return 0;
    } catch(const std::exception& failure) {
        std::cerr << failure.what() << '\n';
        return 1;
    }
}
