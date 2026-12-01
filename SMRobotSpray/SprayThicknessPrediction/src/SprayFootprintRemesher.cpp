#include <SprayThicknessPrediction/SprayFootprintRemesher.h>

#include <CGAL/AABB_segment_primitive.h>
#include <CGAL/AABB_traits.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/AABB_triangle_primitive.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_mesh_processing/connected_components.h>
#include <CGAL/Polygon_mesh_processing/remesh.h>
#include <CGAL/Surface_mesh.h>
#include <Eigen/Geometry>
#include <omp.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace spraythickness
{
    namespace
    {
        namespace PMP = CGAL::Polygon_mesh_processing;
        using Workpiece = sprayworkpiece::WorkpieceModel;
        using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
        using Point = Kernel::Point_3;
        using Mesh = CGAL::Surface_mesh<Point>;
        using Vec = Eigen::Vector3d;
        using Index = std::uint32_t;
        using Face = std::array<Index, 3>;
        using Triangle = Kernel::Triangle_3;
        using Segment = Kernel::Segment_3;
        using TriangleTree = CGAL::AABB_tree<CGAL::AABB_traits<Kernel,
            CGAL::AABB_triangle_primitive<Kernel, std::vector<Triangle>::const_iterator>>>;
        using BoundaryTree = CGAL::AABB_tree<CGAL::AABB_traits<Kernel,
            CGAL::AABB_segment_primitive<Kernel, std::vector<Segment>::const_iterator>>>;
        constexpr double pi = 3.14159265358979323846;
        constexpr double equilateralArea = 0.43301270189221932;
        constexpr Index noIndex = std::numeric_limits<Index>::max();

        Point point(const Vec& v) { return {v.x(), v.y(), v.z()}; }
        Vec coordinates(const Point& p) { return {p.x(), p.y(), p.z()}; }

        struct Cancelled {};

        struct Operation
        {
            std::size_t limit;
            const std::function<bool()>& cancelled;
            const std::function<void(int, const std::string&)>& progress;
            std::size_t ticks = 0;

            void check() const { if(cancelled && cancelled()) { throw Cancelled{}; } }
            void tick() { if((++ticks & 4095u) == 0) { check(); } }
            void stage(int percent, const std::string& message) const
            {
                if(progress) { progress(percent, message); }
                check();
            }
            void cap(std::size_t count) const
            {
                if(count > limit) {
                    throw std::runtime_error("Mesh exceeds the " + std::to_string(limit)
                        + " face limit. Reduce N or refine a smaller region.");
                }
            }
        };

        struct PositionHash
        {
            std::size_t operator()(const std::array<double, 3>& value) const
            {
                std::size_t hash = 0;
                for(const auto coordinate : value) {
                    hash ^= std::hash<double>{}(coordinate) + 0x9e3779b9u + (hash << 6) + (hash >> 2);
                }
                return hash;
            }
        };

        std::uint64_t edgeKey(Index a, Index b)
        {
            return (static_cast<std::uint64_t>(std::min(a, b)) << 32) | std::max(a, b);
        }

        struct WorkingMesh
        {
            std::vector<Vec> points;
            std::vector<Index> sourceIndices;
            std::vector<Face> selected;
            std::vector<Face> untouched;
            std::unordered_set<std::uint64_t> untouchedEdges;
            double selectedArea = 0.0;
        };

        WorkingMesh clean(const Workpiece& input, const SprayFootprintRemeshOptions& options,
            double radius, Operation& op)
        {
            const std::size_t count = input.triangleIndices.size() / 3;
            if(count == 0 || input.triangleIndices.size() % 3 != 0 || input.samples.size() >= noIndex) {
                throw std::runtime_error("An indexed triangle mesh is required.");
            }
            std::vector<unsigned char> selected;
            if(!options.targetFaceIndices.empty()) {
                selected.resize(count);
                for(const auto i : options.targetFaceIndices) {
                    if(i >= count) { throw std::runtime_error("Selected face index is outside the input mesh."); }
                    selected[i] = 1;
                }
            }
            WorkingMesh mesh;
            std::unordered_map<std::array<double, 3>, Index, PositionHash> welded;
            std::vector<Index> remap(input.samples.size(), noIndex);
            for(std::size_t i = 0; i < count; ++i) {
                op.tick();
                Face face{};
                for(int j = 0; j < 3; ++j) {
                    const Index source = input.triangleIndices[3 * i + j];
                    if(source >= input.samples.size()) {
                        throw std::runtime_error("A vertex index is outside the input mesh.");
                    }
                    Index& index = remap[source];
                    if(index == noIndex) {
                        const auto& p = input.samples[source].position;
                        if(!p.allFinite() || p.cwiseAbs().maxCoeff() / radius > 1.0e17) {
                            throw std::runtime_error("A workpiece vertex is out of range for the footprint grid.");
                        }
                        const auto entry = welded.try_emplace(
                            std::array<double, 3>{p.x(), p.y(), p.z()}, static_cast<Index>(mesh.points.size()));
                        index = entry.first->second;
                        if(entry.second) {
                            mesh.points.push_back(p);
                            mesh.sourceIndices.push_back(source);
                        }
                    }
                    face[j] = index;
                }
                const auto& a = mesh.points[face[0]];
                const auto& b = mesh.points[face[1]];
                const auto& c = mesh.points[face[2]];
                const double area = 0.5 * (b - a).cross(c - a).stableNorm();
                if(!std::isfinite(area)) { throw std::runtime_error("A triangle area is out of range."); }
                if(area == 0.0) { continue; }
                if(selected.empty() || selected[i]) {
                    mesh.selected.push_back(face);
                    mesh.selectedArea += area;
                } else {
                    mesh.untouched.push_back(face);
                    for(int j = 0; j < 3; ++j) {
                        mesh.untouchedEdges.insert(edgeKey(face[j], face[(j + 1) % 3]));
                    }
                }
                op.cap(mesh.selected.size() + mesh.untouched.size());
            }
            if(mesh.selected.empty()) { throw std::runtime_error("The selection has no non-degenerate triangles."); }
            return mesh;
        }

        void subdivide(WorkingMesh& mesh, double length, Operation& op)
        {
            double threshold = 2.0 * length;
            for(;;) {
                double sum = 0.0;
                for(const Face& face : mesh.selected) {
                    op.tick();
                    for(int j = 0; j < 3; ++j) {
                        sum += (mesh.points[face[j]] - mesh.points[face[(j + 1) % 3]]).norm();
                    }
                }
                if(sum <= threshold * 3.0 * mesh.selected.size()) { return; }
                threshold = 1.5 * length;
                std::unordered_map<std::uint64_t, Index> midpoints;
                std::vector<Face> refined;
                const auto budget = op.limit - mesh.untouched.size();
                // A uniform subdivision may overshoot the limit even when the
                // requested final density fits. Leave that round to CGAL.
                if(mesh.selected.size() > budget / 4) { return; }
                refined.reserve(mesh.selected.size() * 4);
                for(const Face& face : mesh.selected) {
                    op.tick();
                    Face mid{noIndex, noIndex, noIndex};
                    int split = 0;
                    for(int j = 0; j < 3; ++j) {
                        const auto a = face[j];
                        const auto b = face[(j + 1) % 3];
                        const auto key = edgeKey(a, b);
                        if(mesh.untouchedEdges.count(key) ||
                            (mesh.points[a] - mesh.points[b]).squaredNorm() <= length * length) { continue; }
                        const auto entry = midpoints.try_emplace(key, static_cast<Index>(mesh.points.size()));
                        if(entry.second) {
                            const Vec midpoint = (mesh.points[a] + mesh.points[b]) * 0.5;
                            mesh.points.push_back(midpoint);
                        }
                        mid[j] = entry.first->second;
                        ++split;
                    }
                    if(split == 3) {
                        for(int j = 0; j < 3; ++j) { refined.push_back({face[j], mid[j], mid[(j + 2) % 3]}); }
                        refined.push_back(mid);
                    } else if(split == 2) {
                        int j = 0;
                        while(mid[(j + 2) % 3] != noIndex) { ++j; }
                        refined.push_back({face[j], mid[j], face[(j + 2) % 3]});
                        refined.push_back({mid[j], face[(j + 1) % 3], mid[(j + 1) % 3]});
                        refined.push_back({mid[j], mid[(j + 1) % 3], face[(j + 2) % 3]});
                    } else if(split == 1) {
                        int j = 0;
                        while(mid[j] == noIndex) { ++j; }
                        refined.push_back({face[j], mid[j], face[(j + 2) % 3]});
                        refined.push_back({mid[j], face[(j + 1) % 3], face[(j + 2) % 3]});
                    } else {
                        refined.push_back(face);
                    }
                }
                if(refined.size() == mesh.selected.size()) { return; }
                mesh.selected.swap(refined);
            }
        }

        // CGAL 5.5 writes a midpoint between the Euler edge split and face
        // additions. Guard that growth and poll cancellation during CGAL work.
        struct CheckedPoints
        {
            using key_type = Mesh::Vertex_index;
            using value_type = Point;
            using reference = const Point&;
            using category = boost::read_write_property_map_tag;
            Mesh* mesh;
            Operation* operation;
            std::size_t untouched;
        };

        const Point& get(const CheckedPoints& map, Mesh::Vertex_index v)
        {
            map.operation->tick();
            return map.mesh->point(v);
        }

        void put(const CheckedPoints& map, Mesh::Vertex_index v, const Point& p)
        {
            auto& mesh = *map.mesh;
            const auto h = mesh.halfedge(v);
            const auto next = mesh.opposite(mesh.next(h));
            if(next != h && mesh.opposite(mesh.next(next)) == h) {
                const std::size_t additions = static_cast<unsigned>(!mesh.is_border(h))
                    + static_cast<unsigned>(!mesh.is_border(next));
                map.operation->cap(mesh.number_of_faces() + map.untouched + additions);
            }
            map.operation->tick();
            mesh.point(v) = p;
        }

        std::array<Vec, 3> corners(const Mesh& mesh, Mesh::Face_index face)
        {
            const auto h = mesh.halfedge(face);
            return {coordinates(mesh.point(mesh.source(h))), coordinates(mesh.point(mesh.target(h))),
                coordinates(mesh.point(mesh.target(mesh.next(h))))};
        }

        struct CgalMesh
        {
            Mesh mesh;
            Mesh::Property_map<Mesh::Vertex_index, Index> origins;
            Mesh::Property_map<Mesh::Vertex_index, bool> fixed;
            Mesh::Property_map<Mesh::Edge_index, bool> constrained;
            Mesh::Property_map<Mesh::Edge_index, bool> seam;
            bool hasSeam = false;

            CgalMesh(const WorkingMesh& input, double sharpAngle, Operation& op)
                : origins(mesh.add_property_map<Mesh::Vertex_index, Index>("v:input", noIndex).first),
                  fixed(mesh.add_property_map<Mesh::Vertex_index, bool>("v:fixed", false).first),
                  constrained(mesh.add_property_map<Mesh::Edge_index, bool>("e:feature", false).first),
                  seam(mesh.add_property_map<Mesh::Edge_index, bool>("e:seam", false).first)
            {
                mesh.reserve(input.points.size(), input.selected.size() * 3 / 2, input.selected.size());
                std::vector<Mesh::Vertex_index> vertices(input.points.size());
                auto vertex = [&](Index i) {
                    if(!vertices[i].is_valid()) {
                        vertices[i] = mesh.add_vertex(point(input.points[i]));
                        if(i < input.sourceIndices.size()) { origins[vertices[i]] = i; }
                    }
                    return vertices[i];
                };
                for(const auto& face : input.selected) {
                    op.tick();
                    const auto a = vertex(face[0]);
                    const auto b = vertex(face[1]);
                    const auto c = vertex(face[2]);
                    if(mesh.add_face(a, b, c) == Mesh::null_face()) {
                        throw std::runtime_error("The selected mesh has inconsistent winding or non-manifold edges.");
                    }
                }
                const double cosine = std::cos(sharpAngle * pi / 180.0);
                const auto normal = [&](Mesh::Face_index face) -> Vec {
                    const auto p = corners(mesh, face);
                    return (p[1] - p[0]).cross(p[2] - p[0]).normalized();
                };
                for(const auto e : mesh.edges()) {
                    op.tick();
                    const auto h = mesh.halfedge(e);
                    if(mesh.is_border(e)) {
                        constrained[e] = true;
                        const auto a = mesh.source(h);
                        const auto b = mesh.target(h);
                        if(input.untouchedEdges.count(edgeKey(origins[a], origins[b]))) {
                            hasSeam = seam[e] = fixed[a] = fixed[b] = true;
                        }
                    } else {
                        constrained[e] = normal(mesh.face(h)).dot(normal(mesh.face(mesh.opposite(h)))) < cosine;
                    }
                }
            }
        };

        void protectTransition(CgalMesh& model)
        {
            if(!model.hasSeam) {
                return;
            }
            auto& mesh = model.mesh;
            // A full-size selection seam needs a transition triangle. Its
            // spokes must remain fixed or successive splits converge onto
            // the seam, creating coincident and increasingly thin faces.
            std::vector<Mesh::Face_index> transition;
            for(const auto edge : mesh.edges()) {
                if(model.seam[edge]) {
                    const auto halfedge = mesh.halfedge(edge);
                    transition.push_back(mesh.face(mesh.is_border(halfedge) ? mesh.opposite(halfedge) : halfedge));
                }
            }
            for(const auto face : transition) {
                auto halfedge = mesh.halfedge(face);
                for(int corner = 0; corner < 3; ++corner) {
                    const auto edge = mesh.edge(halfedge);
                    model.seam[edge] = true;
                    model.constrained[edge] = true;
                    model.fixed[mesh.target(halfedge)] = true;
                    halfedge = mesh.next(halfedge);
                }
            }
        }

        void remesh(CgalMesh& model, const TriangleTree& source, double length, unsigned iterations,
            bool coarsen, std::size_t untouched, Operation& op)
        {
            auto& mesh = model.mesh;
            const auto params = CGAL::parameters::vertex_point_map(CheckedPoints{&mesh, &op, untouched})
                .edge_is_constrained_map(model.constrained);
            for(unsigned i = 0; i < iterations; ++i) {
                op.check();
                std::vector<Mesh::Edge_index> splits;
                for(const auto e : mesh.edges()) {
                    op.tick();
                    if(model.seam[e] || (!model.constrained[e] && !model.hasSeam)) { continue; }
                    const auto h = mesh.halfedge(e);
                    const double threshold = model.constrained[e] ? length : 4.0 * length / 3.0;
                    if(CGAL::squared_distance(mesh.point(mesh.source(h)), mesh.point(mesh.target(h)))
                        > threshold * threshold) { splits.push_back(e); }
                }
                if(!splits.empty()) { PMP::split_long_edges(splits, length, mesh, params); }
                // A fixed selection seam can exceed CGAL's protected-edge
                // precondition. Local splits above explicitly skip that seam.
                PMP::isotropic_remeshing(mesh.faces(), length, mesh, params
                    .vertex_is_constrained_map(model.fixed)
                    .protect_constraints(!model.hasSeam).collapse_constraints(false)
                    .do_split(!model.hasSeam).do_collapse(coarsen)
                    .number_of_relaxation_steps(1)
                    .projection_functor([&](Mesh::Vertex_index v) {
                        op.tick();
                        return source.closest_point(mesh.point(v));
                    }));
                op.cap(mesh.number_of_faces() + untouched);
                mesh.collect_garbage();
            }
        }

        struct Cell
        {
            std::int64_t x, y, z;
            bool operator==(const Cell& b) const { return x == b.x && y == b.y && z == b.z; }
        };

        struct CellHash
        {
            std::size_t operator()(const Cell& c) const
            {
                return static_cast<std::size_t>((static_cast<std::uint64_t>(c.x) * 73856093u)
                    ^ (static_cast<std::uint64_t>(c.y) * 19349663u)
                    ^ (static_cast<std::uint64_t>(c.z) * 83492791u));
            }
        };

        class Coverage
        {
            struct Centroid { Vec position; Index component; Index next; };
        public:
            Coverage(Mesh& mesh, double minor, double equivalent, Operation& op)
                : radius(equivalent), minorAxis(minor)
            {
                centroids.reserve(mesh.number_of_faces());
                auto components = mesh.add_property_map<Mesh::Face_index, Index>("f:component", 0).first;
                PMP::connected_components(mesh, components);
                for(const auto f : mesh.faces()) {
                    op.tick();
                    const auto p = corners(mesh, f);
                    const Vec center = (p[0] + p[1] + p[2]) / 3.0;
                    auto entry = heads.try_emplace(cell(center), noIndex);
                    centroids.push_back({center, components[f], entry.first->second});
                    entry.first->second = static_cast<Index>(centroids.size() - 1);
                }
                mesh.remove_property_map(components);
                for(const auto e : mesh.edges()) {
                    op.tick();
                    if(mesh.is_border(e)) {
                        const auto h = mesh.halfedge(e);
                        segments.emplace_back(mesh.point(mesh.source(h)), mesh.point(mesh.target(h)));
                    }
                }
                if(!segments.empty()) {
                    boundary.insert(segments.cbegin(), segments.cend());
                    boundary.build();
                    boundary.accelerate_distance_queries();
                }
            }

            void verify(const Mesh& mesh, int required, SprayFootprintRemeshReport& report, Operation& op) const
            {
                int minimum = std::numeric_limits<int>::max();
                std::int64_t sum = 0;
                std::int64_t centers = 0;
                const int count = static_cast<int>(centroids.size());
                constexpr int block = 16384;
                const int workers = std::min(omp_get_max_threads(), std::max(1, (count + 511) / 512));
                for(int first = 0; first < count; first += block) {
                    op.check();
                    const int end = std::min(count, first + block);
                    #pragma omp parallel num_threads(workers) reduction(+:sum,centers)
                    {
                        int workerMin = std::numeric_limits<int>::max();
                        #pragma omp for schedule(dynamic,128) nowait
                        for(int i = first; i < end; ++i) {
                            const auto& centroid = centroids[i];
                            const double distance = boundaryDistance(centroid.position);
                            const int observed = distance >= radius
                                ? countWithin(centroid.position, centroid.component, minorAxis) : -1;
                            if(observed >= 0) { sum += observed; ++centers; }
                            workerMin = std::min(workerMin, certify(corners(mesh, Mesh::Face_index(i)),
                                centroid.component, required, 0, distance, observed));
                        }
                        #pragma omp critical(SprayFootprintMinimum)
                        minimum = std::min(minimum, workerMin);
                    }
                }
                report.verificationCenters = static_cast<std::size_t>(centers);
                report.verifiedMinTrianglesInFootprint = minimum == std::numeric_limits<int>::max() ? 0 : minimum;
                report.verifiedMeanTrianglesInFootprint = centers ? static_cast<double>(sum) / centers : 0.0;
            }

        private:
            Cell cell(const Vec& p) const
            {
                return {static_cast<std::int64_t>(std::floor(p.x() / radius)),
                    static_cast<std::int64_t>(std::floor(p.y() / radius)),
                    static_cast<std::int64_t>(std::floor(p.z() / radius))};
            }

            double boundaryDistance(const Vec& p) const
            {
                return segments.empty() ? std::numeric_limits<double>::infinity()
                    : std::sqrt(boundary.squared_distance(point(p)));
            }

            int countWithin(const Vec& center, Index component, double searchRadius) const
            {
                if(searchRadius <= 0.0) { return 0; }
                const auto lo = cell(center - Vec::Constant(searchRadius));
                const auto hi = cell(center + Vec::Constant(searchRadius));
                const double squared = searchRadius * searchRadius;
                int count = 0;
                for(auto x = lo.x; x <= hi.x; ++x) {
                    for(auto y = lo.y; y <= hi.y; ++y) {
                        for(auto z = lo.z; z <= hi.z; ++z) {
                            const auto entry = heads.find({x, y, z});
                            if(entry == heads.end()) { continue; }
                            for(auto i = entry->second; i != noIndex; i = centroids[i].next) {
                                const auto& c = centroids[i];
                                if(c.component == component && (c.position - center).squaredNorm() < squared) { ++count; }
                            }
                        }
                    }
                }
                return count;
            }

            int certify(const std::array<Vec, 3>& p, Index component, int required, int depth,
                double distance = -1.0, int observed = -1) const
            {
                const Vec center = (p[0] + p[1] + p[2]) / 3.0;
                const double extent = std::max({(p[0] - center).norm(), (p[1] - center).norm(), (p[2] - center).norm()});
                if(distance < 0.0) { distance = boundaryDistance(center); }
                // Distance to the boundary is 1-Lipschitz. Distance to any
                // centroid increases by at most extent. A 3D ball of radius
                // minorAxis projects inside the ellipse for any tangent roll.
                if(distance + extent < radius) { return std::numeric_limits<int>::max(); }
                const int lower = countWithin(center, component, minorAxis - extent);
                if(lower >= required || depth == 4) { return lower; }
                if(distance >= radius && (observed >= 0 ? observed : countWithin(center, component, minorAxis))
                    < required) { return lower; }
                const Vec a = (p[0] + p[1]) * 0.5;
                const Vec b = (p[1] + p[2]) * 0.5;
                const Vec c = (p[2] + p[0]) * 0.5;
                return std::min({certify({p[0], a, c}, component, required, depth + 1),
                    certify({a, p[1], b}, component, required, depth + 1),
                    certify({c, b, p[2]}, component, required, depth + 1),
                    certify({a, b, c}, component, required, depth + 1)});
            }

            double radius;
            double minorAxis;
            std::unordered_map<Cell, Index, CellHash> heads;
            std::vector<Centroid> centroids;
            std::vector<Segment> segments;
            BoundaryTree boundary;
        };

        void measureAngles(const Mesh& mesh, SprayFootprintRemeshReport& report, Operation& op)
        {
            std::array<std::size_t, 601> histogram{};
            for(const auto face : mesh.faces()) {
                op.tick();
                const auto p = corners(mesh, face);
                double minimum = 60.0;
                for(int j = 0; j < 3; ++j) {
                    const Vec a = p[(j + 1) % 3] - p[j];
                    const Vec b = p[(j + 2) % 3] - p[j];
                    minimum = std::min(minimum, std::atan2(a.cross(b).norm(), a.dot(b)) * 180.0 / pi);
                }
                ++histogram[static_cast<std::size_t>(minimum * 10)];
            }
            auto percentile = [&](std::size_t rank) {
                std::size_t sum = 0;
                for(std::size_t i = 0; i < histogram.size(); ++i) {
                    sum += histogram[i];
                    if(sum > rank) { return i * 0.1; }
                }
                return 0.0;
            };
            report.minAngleDegreesP10 = percentile(mesh.number_of_faces() / 10);
            report.minAngleDegreesMedian = percentile(mesh.number_of_faces() / 2);
        }

        Workpiece writeBack(const Workpiece& input, const WorkingMesh& original, const CgalMesh& remeshed,
            const TriangleTree& source, const std::vector<Triangle>& triangles,
            const std::vector<Face>& sourceFaces, Operation& op)
        {
            Workpiece output;
            output.name = input.name;
            output.sourceMeshPath = input.sourceMeshPath;
            output.regions = input.regions;
            const auto& mesh = remeshed.mesh;
            const auto sample = [&](Index i) -> const sprayworkpiece::SurfaceSample& {
                return input.samples[original.sourceIndices[i]];
            };
            const auto unchanged = [&](Mesh::Vertex_index v) {
                const auto origin = remeshed.origins[v];
                return origin != noIndex && mesh.point(v) == point(sample(origin).position);
            };
            std::vector<Index> indices(original.sourceIndices.size(), noIndex);
            std::size_t vertexCount = mesh.number_of_vertices();
            for(const auto v : mesh.vertices()) {
                op.tick();
                if(unchanged(v)) { indices[remeshed.origins[v]] = 0; }
            }
            for(const auto& face : original.untouched) {
                op.tick();
                for(const auto i : face) {
                    if(indices[i] == noIndex) { ++vertexCount; indices[i] = 0; }
                }
            }
            std::fill(indices.begin(), indices.end(), noIndex);
            output.samples.reserve(vertexCount);
            output.triangleIndices.reserve(3 * (mesh.number_of_faces() + original.untouched.size()));
            auto appendVertex = [&](Index sourceIndex, const Vec& position) {
                auto vertex = sample(sourceIndex);
                vertex.position = position;
                vertex.areaWeight = 0.0;
                vertex.normal.setZero();
                const auto i = static_cast<Index>(output.samples.size());
                output.samples.push_back(vertex);
                return i;
            };
            std::vector<Index> vertices(mesh.number_of_vertices());
            for(const auto v : mesh.vertices()) {
                op.tick();
                const Vec p = coordinates(mesh.point(v));
                if(unchanged(v)) {
                    const auto origin = remeshed.origins[v];
                    vertices[v.idx()] = indices[origin] = appendVertex(origin, p);
                } else {
                    const auto nearest = source.closest_point_and_primitive(mesh.point(v));
                    const auto& face = sourceFaces[nearest.second - triangles.cbegin()];
                    const auto closest = std::min_element(face.begin(), face.end(), [&](Index a, Index b) {
                        return (sample(a).position - p).squaredNorm() < (sample(b).position - p).squaredNorm();
                    });
                    vertices[v.idx()] = appendVertex(*closest, p);
                }
            }
            auto appendFace = [&](const Face& face) {
                const Vec& a = output.samples[face[0]].position;
                const Vec& b = output.samples[face[1]].position;
                const Vec& c = output.samples[face[2]].position;
                const Vec normal = (b - a).cross(c - a);
                const double thirdArea = normal.norm() / 6.0;
                for(const auto i : face) {
                    output.triangleIndices.push_back(i);
                    output.samples[i].normal += normal;
                    output.samples[i].areaWeight += thirdArea;
                }
            };
            for(const auto f : mesh.faces()) {
                op.tick();
                const auto h = mesh.halfedge(f);
                appendFace({vertices[mesh.source(h).idx()], vertices[mesh.target(h).idx()],
                    vertices[mesh.target(mesh.next(h)).idx()]});
            }
            for(const auto& face : original.untouched) {
                op.tick();
                Face mapped{};
                for(int j = 0; j < 3; ++j) {
                    auto& i = indices[face[j]];
                    if(i == noIndex) { i = appendVertex(face[j], sample(face[j]).position); }
                    mapped[j] = i;
                }
                appendFace(mapped);
            }
            for(auto& sample : output.samples) {
                op.tick();
                const double length = sample.normal.norm();
                if(length > 0.0) { sample.normal /= length; } else { sample.normal = Vec::UnitZ(); }
            }
            return output;
        }
    }

    std::pair<sprayworkpiece::WorkpieceModel, SprayFootprintRemeshReport> remeshWorkpieceForFootprint(
        const Workpiece& input, const SprayFootprintRemeshOptions& options,
        std::function<bool()> isCancelled, std::function<void(int, const std::string&)> onProgress)
    {
        SprayFootprintRemeshReport report;
        Workpiece output;
        const auto start = std::chrono::steady_clock::now();
        Operation op{std::min(options.maxOutputTriangles, kMaxSprayFootprintTriangles), isCancelled, onProgress};
        report.inputTriangleCount = input.triangleIndices.size() / 3;
        try {
            op.check();
            const double k = std::sqrt(-2.0 * std::log(options.footprintCutoffRatio));
            const double phi = k * options.deposition.sigmaPhiRadians;
            const double psi = k * options.deposition.sigmaPsiRadians;
            if(!std::isfinite(options.sprayHeightMeters) || options.sprayHeightMeters <= 0.0
                || options.minTrianglesPerFootprint < 1 || options.minTrianglesPerFootprint > 500
                || !(phi > 0.0 && phi < pi / 2.0 && psi > 0.0 && psi < pi / 2.0)
                || !(options.sharpEdgeAngleDegrees > 0.0 && options.sharpEdgeAngleDegrees <= 180.0)
                || options.remeshIterations == 0 || op.limit == 0) {
                throw std::runtime_error("Invalid spray height, footprint, N, or remeshing settings.");
            }
            const double a = options.sprayHeightMeters * std::tan(phi);
            const double b = options.sprayHeightMeters * std::tan(psi);
            const double radius = std::sqrt(a * b);
            const double area = pi * a * b;
            double length = 0.75 * std::sqrt(area / (options.minTrianglesPerFootprint * equilateralArea));
            if(!std::isfinite(std::max(a, b)) || !std::isfinite(area) || !(length > 0.0 && radius > 0.0)) {
                throw std::runtime_error("The spray footprint is out of range.");
            }
            report.footprintMajorHalfAxisMeters = std::max(a, b);
            report.footprintMinorHalfAxisMeters = std::min(a, b);
            report.footprintAreaSquareMeters = area;
            op.stage(2, "Cleaning the source mesh");
            auto original = clean(input, options, radius, op);
            const auto estimate = [&](double edge) {
                const double refined = original.selectedArea / (equilateralArea * edge * edge);
                const double total = original.untouched.size() + refined;
                if(!(total <= static_cast<double>(op.limit))) {
                    throw std::runtime_error("Estimated face count " + std::to_string(total) + " exceeds the "
                        + std::to_string(op.limit) + " face limit. Reduce N or refine a smaller region.");
                }
                return total;
            };
            report.targetEdgeLengthMeters = length;
            const double estimated = estimate(length);
            std::vector<Triangle> triangles;
            triangles.reserve(original.selected.size());
            for(const auto& f : original.selected) {
                op.tick();
                triangles.emplace_back(point(original.points[f[0]]), point(original.points[f[1]]), point(original.points[f[2]]));
            }
            TriangleTree projection(triangles.cbegin(), triangles.cend());
            projection.build();
            projection.accelerate_distance_queries();
            const auto sourceFaces = original.selected;
            op.stage(12, "Pre-subdividing the mesh");
            // Keep the midpoint target slightly coarser to give CGAL room
            // to break regular right-triangle lattices.
            subdivide(original, length * 1.25, op);
            op.stage(30, "Building the CGAL mesh");
            CgalMesh remeshed(original, options.sharpEdgeAngleDegrees, op);
            protectTransition(remeshed);
            std::vector<Vec>().swap(original.points);
            std::vector<Face>().swap(original.selected);
            std::unordered_set<std::uint64_t>().swap(original.untouchedEdges);
            for(int attempt = 0; attempt <= 2; ++attempt) {
                const int percent = 35 + 18 * attempt;
                op.stage(percent, "Remeshing and projecting onto the source surface");
                const unsigned iterations = estimated > 500000 ? std::min(2u, options.remeshIterations)
                    : options.remeshIterations;
                remesh(remeshed, projection, length, attempt ? 1u : iterations, options.allowCoarsening,
                    original.untouched.size(), op);
                op.stage(percent + 9, "Verifying interior footprint coverage");
                Coverage(remeshed.mesh, report.footprintMinorHalfAxisMeters, radius, op).verify(
                    remeshed.mesh, options.minTrianglesPerFootprint, report, op);
                if(report.verificationCenters > 0 && report.verifiedMinTrianglesInFootprint >= options.minTrianglesPerFootprint) {
                    op.stage(94, "Rebuilding vertices, indices and normals");
                    measureAngles(remeshed.mesh, report, op);
                    output = writeBack(input, original, remeshed, projection, triangles, sourceFaces, op);
                    break;
                }
                if(attempt == 2) {
                    throw std::runtime_error(report.verificationCenters == 0
                        ? "The selected region has no verifiable interior footprint center."
                        : "The required interior footprint coverage could not be certified after refinement.");
                }
                length *= 0.92 * std::sqrt(std::max(1, report.verifiedMinTrianglesInFootprint)
                    / static_cast<double>(options.minTrianglesPerFootprint));
                report.targetEdgeLengthMeters = length;
                estimate(length);
            }
            op.stage(100, "Footprint remeshing complete");
            report.outputTriangleCount = output.triangleIndices.size() / 3;
            report.success = true;
            report.message = "Footprint remeshing complete.";
        } catch(const Cancelled&) {
            output = {};
            report.cancelled = true;
            report.message = "Footprint remeshing cancelled.";
        } catch(const std::exception& exception) {
            output = {};
            report.message = exception.what();
        }
        report.elapsedSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        return {std::move(output), std::move(report)};
    }
}
