#pragma once

#include <SprayTrajectoryOptimization/SprayTrajectoryOptimization.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>

namespace sprayoptimization::detail
{
    constexpr double kPi = 3.1415926535897932384626433832795;
    inline Eigen::Vector3d safeNormalized(
        const Eigen::Vector3d& v,
        const Eigen::Vector3d& fallback)
    {
        const double normSq = v.squaredNorm();
        if (normSq > 1.0e-20 && std::isfinite(normSq))
            return v / std::sqrt(normSq);
        return fallback;
    }

    inline Eigen::Isometry3d interpolatePose(
        const Eigen::Isometry3d& a,
        const Eigen::Isometry3d& b,
        double alpha)
    {
        const double t = std::clamp(alpha, 0.0, 1.0);
        const Eigen::Quaterniond qa(a.linear());
        const Eigen::Quaterniond qb(b.linear());
        Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
        out.linear() = qa.slerp(t, qb).normalized().toRotationMatrix();
        out.translation() = a.translation() * (1.0 - t) + b.translation() * t;
        return out;
    }

    inline double historyCorrectionFactor(
        double tauSeconds,
        const spraythickness::HeatHistoryParameters& history)
    {
        const double scale = std::max(history.historyScaleSeconds, 1.0e-6);
        return std::max(
            1.0,
            1.0 + history.correctionAmplitude
                * (std::exp(-tauSeconds / scale)
                    - std::exp(-history.referenceHistorySeconds / scale)));
    }

    class WorkpieceRayBvh
    {
    public:
        explicit WorkpieceRayBvh(const sprayworkpiece::WorkpieceModel& workpiece)
            : m_workpiece(workpiece)
        {
            const std::size_t triCount = workpiece.triangleIndices.size() / 3;
            m_order.reserve(triCount);
            for (std::size_t t = 0; t < triCount; ++t)
            {
                const std::uint32_t ia = workpiece.triangleIndices[t * 3];
                const std::uint32_t ib = workpiece.triangleIndices[t * 3 + 1];
                const std::uint32_t ic = workpiece.triangleIndices[t * 3 + 2];
                if (ia < workpiece.samples.size()
                    && ib < workpiece.samples.size()
                    && ic < workpiece.samples.size())
                {
                    m_order.push_back(static_cast<std::uint32_t>(t));
                }
            }
            if (!m_order.empty())
            {
                m_nodes.reserve(m_order.size() * 2);
                build(0, m_order.size());
            }
        }

        bool hasMesh() const
        {
            return !m_nodes.empty();
        }

        bool raycastClosest(
            const Eigen::Vector3d& origin,
            const Eigen::Vector3d& direction,
            double minDistance,
            double maxDistance,
            Eigen::Vector3d& hitPosition,
            Eigen::Vector3d& hitNormal,
            double& hitDistance) const
        {
            if (m_nodes.empty())
                return false;

            double closest = maxDistance;
            bool found = false;
            std::uint32_t bestTri = 0;
            double bestU = 0.0;
            double bestV = 0.0;

            const Eigen::Vector3d invDir = inverseDirection(direction);
            std::array<std::uint32_t, 96> stack{};
            std::size_t sp = 1;
            stack[0] = 0;

            while (sp > 0)
            {
                const Node& node = m_nodes[stack[--sp]];
                double boxNear = 0.0;
                if (!rayBox(origin, invDir, node.minBound, node.maxBound, minDistance, closest, boxNear))
                    continue;

                if (node.isLeaf())
                {
                    for (std::uint32_t k = 0; k < node.count; ++k)
                    {
                        const std::uint32_t tri = m_order[node.first + k];
                        const auto& sa = m_workpiece.samples[m_workpiece.triangleIndices[tri * 3]];
                        const auto& sb = m_workpiece.samples[m_workpiece.triangleIndices[tri * 3 + 1]];
                        const auto& sc = m_workpiece.samples[m_workpiece.triangleIndices[tri * 3 + 2]];
                        double t = 0.0;
                        double u = 0.0;
                        double v = 0.0;
                        if (rayTriangle(origin, direction, sa.position, sb.position, sc.position, t, u, v)
                            && t >= minDistance && t < closest)
                        {
                            closest = t;
                            bestTri = tri;
                            bestU = u;
                            bestV = v;
                            found = true;
                        }
                    }
                }
                else if (sp + 2 <= stack.size())
                {
                    double leftNear = 0.0;
                    double rightNear = 0.0;
                    const bool hitL = rayBox(
                        origin, invDir, m_nodes[node.left].minBound, m_nodes[node.left].maxBound,
                        minDistance, closest, leftNear);
                    const bool hitR = rayBox(
                        origin, invDir, m_nodes[node.right].minBound, m_nodes[node.right].maxBound,
                        minDistance, closest, rightNear);
                    if (hitL && hitR)
                    {
                        if (leftNear <= rightNear)
                        {
                            stack[sp++] = node.right;
                            stack[sp++] = node.left;
                        }
                        else
                        {
                            stack[sp++] = node.left;
                            stack[sp++] = node.right;
                        }
                    }
                    else if (hitL)
                    {
                        stack[sp++] = node.left;
                    }
                    else if (hitR)
                    {
                        stack[sp++] = node.right;
                    }
                }
            }

            if (!found)
                return false;

            const auto& sa = m_workpiece.samples[m_workpiece.triangleIndices[bestTri * 3]];
            const auto& sb = m_workpiece.samples[m_workpiece.triangleIndices[bestTri * 3 + 1]];
            const auto& sc = m_workpiece.samples[m_workpiece.triangleIndices[bestTri * 3 + 2]];
            const double w = 1.0 - bestU - bestV;
            hitPosition = w * sa.position + bestU * sb.position + bestV * sc.position;
            Eigen::Vector3d n = w * sa.normal + bestU * sb.normal + bestV * sc.normal;
            if (n.squaredNorm() <= 1.0e-18)
                n = (sb.position - sa.position).cross(sc.position - sa.position);
            hitNormal = safeNormalized(n, -direction);
            hitDistance = closest;
            return true;
        }

        bool isOccluded(
            const Eigen::Vector3d& vertexPos,
            const Eigen::Vector3d& dirToSpray,
            double sprayDistance,
            double shadowBias) const
        {
            if (m_nodes.empty())
                return false;

            const double maxRayLen = sprayDistance - shadowBias;
            if (maxRayLen <= shadowBias)
                return false;

            const Eigen::Vector3d invDir = inverseDirection(dirToSpray);
            std::array<std::uint32_t, 96> stack{};
            std::size_t sp = 1;
            stack[0] = 0;

            while (sp > 0)
            {
                const Node& node = m_nodes[stack[--sp]];
                double boxNear = 0.0;
                if (!rayBox(vertexPos, invDir, node.minBound, node.maxBound, shadowBias, maxRayLen, boxNear))
                    continue;

                if (node.isLeaf())
                {
                    for (std::uint32_t k = 0; k < node.count; ++k)
                    {
                        const std::uint32_t tri = m_order[node.first + k];
                        const auto& sa = m_workpiece.samples[m_workpiece.triangleIndices[tri * 3]];
                        const auto& sb = m_workpiece.samples[m_workpiece.triangleIndices[tri * 3 + 1]];
                        const auto& sc = m_workpiece.samples[m_workpiece.triangleIndices[tri * 3 + 2]];
                        double t = 0.0;
                        double u = 0.0;
                        double v = 0.0;
                        if (rayTriangle(vertexPos, dirToSpray, sa.position, sb.position, sc.position, t, u, v)
                            && t > shadowBias && t < maxRayLen)
                        {
                            return true;
                        }
                    }
                }
                else if (sp + 2 <= stack.size())
                {
                    stack[sp++] = node.right;
                    stack[sp++] = node.left;
                }
            }
            return false;
        }

    private:
        struct Node
        {
            Eigen::Vector3d minBound = Eigen::Vector3d::Zero();
            Eigen::Vector3d maxBound = Eigen::Vector3d::Zero();
            std::uint32_t first{ 0 };
            std::uint32_t count{ 0 };
            std::uint32_t left{ std::numeric_limits<std::uint32_t>::max() };
            std::uint32_t right{ std::numeric_limits<std::uint32_t>::max() };

            bool isLeaf() const
            {
                return left == std::numeric_limits<std::uint32_t>::max();
            }
        };

        static Eigen::Vector3d inverseDirection(const Eigen::Vector3d& d)
        {
            Eigen::Vector3d inv;
            for (int axis = 0; axis < 3; ++axis)
            {
                const double val = d[axis];
                const double s = val < 0.0 ? -1.0 : 1.0;
                inv[axis] = s / std::max(std::abs(val), 1.0e-12);
            }
            return inv;
        }

        static bool rayBox(
            const Eigen::Vector3d& origin,
            const Eigen::Vector3d& invDir,
            const Eigen::Vector3d& minimum,
            const Eigen::Vector3d& maximum,
            double minDist,
            double maxDist,
            double& nearOut)
        {
            const Eigen::Vector3d t0 = (minimum - origin).cwiseProduct(invDir);
            const Eigen::Vector3d t1 = (maximum - origin).cwiseProduct(invDir);
            const Eigen::Vector3d nearV = t0.cwiseMin(t1);
            const Eigen::Vector3d farV = t0.cwiseMax(t1);
            const double tNear = nearV.maxCoeff();
            const double tFar = farV.minCoeff();
            nearOut = tNear;
            return tFar >= minDist && tNear <= tFar && tNear < maxDist;
        }

        static bool rayTriangle(
            const Eigen::Vector3d& origin,
            const Eigen::Vector3d& direction,
            const Eigen::Vector3d& a,
            const Eigen::Vector3d& b,
            const Eigen::Vector3d& c,
            double& distanceOut,
            double& uOut,
            double& vOut)
        {
            const Eigen::Vector3d edge1 = b - a;
            const Eigen::Vector3d edge2 = c - a;
            const Eigen::Vector3d p = direction.cross(edge2);
            const double det = edge1.dot(p);
            if (std::abs(det) < 1.0e-12)
                return false;
            const double invDet = 1.0 / det;
            const Eigen::Vector3d offset = origin - a;
            const double u = offset.dot(p) * invDet;
            if (u < 0.0 || u > 1.0)
                return false;
            const Eigen::Vector3d q = offset.cross(edge1);
            const double v = direction.dot(q) * invDet;
            if (v < 0.0 || u + v > 1.0)
                return false;
            distanceOut = edge2.dot(q) * invDet;
            uOut = u;
            vOut = v;
            return distanceOut > 0.0;
        }

        std::uint32_t build(std::size_t first, std::size_t count)
        {
            const std::uint32_t nodeIdx = static_cast<std::uint32_t>(m_nodes.size());
            m_nodes.emplace_back();

            Eigen::Vector3d bMin = Eigen::Vector3d::Constant(std::numeric_limits<double>::max());
            Eigen::Vector3d bMax = Eigen::Vector3d::Constant(std::numeric_limits<double>::lowest());
            Eigen::Vector3d cMin = bMin;
            Eigen::Vector3d cMax = bMax;

            for (std::size_t i = first; i < first + count; ++i)
            {
                const std::uint32_t tri = m_order[i];
                const Eigen::Vector3d& a = m_workpiece.samples[m_workpiece.triangleIndices[tri * 3]].position;
                const Eigen::Vector3d& b = m_workpiece.samples[m_workpiece.triangleIndices[tri * 3 + 1]].position;
                const Eigen::Vector3d& c = m_workpiece.samples[m_workpiece.triangleIndices[tri * 3 + 2]].position;
                bMin = bMin.cwiseMin(a).cwiseMin(b).cwiseMin(c);
                bMax = bMax.cwiseMax(a).cwiseMax(b).cwiseMax(c);
                const Eigen::Vector3d centroid = (a + b + c) * (1.0 / 3.0);
                cMin = cMin.cwiseMin(centroid);
                cMax = cMax.cwiseMax(centroid);
            }

            m_nodes[nodeIdx].minBound = bMin;
            m_nodes[nodeIdx].maxBound = bMax;

            if (count <= 8)
            {
                m_nodes[nodeIdx].first = static_cast<std::uint32_t>(first);
                m_nodes[nodeIdx].count = static_cast<std::uint32_t>(count);
                return nodeIdx;
            }

            const Eigen::Vector3d extent = cMax - cMin;
            int axis = 0;
            if (extent.y() > extent.x() && extent.y() >= extent.z())
                axis = 1;
            else if (extent.z() > extent.x() && extent.z() > extent.y())
                axis = 2;

            const std::size_t mid = first + count / 2;
            std::nth_element(
                m_order.begin() + static_cast<std::ptrdiff_t>(first),
                m_order.begin() + static_cast<std::ptrdiff_t>(mid),
                m_order.begin() + static_cast<std::ptrdiff_t>(first + count),
                [this, axis](std::uint32_t lhs, std::uint32_t rhs)
                {
                    const double lc = m_workpiece.samples[m_workpiece.triangleIndices[lhs * 3]].position[axis]
                        + m_workpiece.samples[m_workpiece.triangleIndices[lhs * 3 + 1]].position[axis]
                        + m_workpiece.samples[m_workpiece.triangleIndices[lhs * 3 + 2]].position[axis];
                    const double rc = m_workpiece.samples[m_workpiece.triangleIndices[rhs * 3]].position[axis]
                        + m_workpiece.samples[m_workpiece.triangleIndices[rhs * 3 + 1]].position[axis]
                        + m_workpiece.samples[m_workpiece.triangleIndices[rhs * 3 + 2]].position[axis];
                    return lc < rc;
                });

            const std::uint32_t leftIdx = build(first, mid - first);
            const std::uint32_t rightIdx = build(mid, first + count - mid);
            m_nodes[nodeIdx].left = leftIdx;
            m_nodes[nodeIdx].right = rightIdx;
            return nodeIdx;
        }

        const sprayworkpiece::WorkpieceModel& m_workpiece;
        std::vector<std::uint32_t> m_order;
        std::vector<Node> m_nodes;
    };

    struct PassIntervalRange
    {
        int passIndex{ 0 };
        std::size_t segmentIndex{ 0 };
        std::size_t startPointIndex{ 0 };
        std::size_t endPointIndex{ 0 };
    };

    struct RawPassCandidate
    {
        std::size_t segmentIndex{ 0 };
        std::size_t startPointIndex{ 0 };
        std::size_t endPointIndex{ 0 };
        double lengthMeters{ 0.0 };
        bool startedAfterTurn{ false };
        bool endedBeforeTurn{ false };
    };

    inline std::vector<PassIntervalRange> detectActivePasses(
        const spraytrajectory::SprayTrajectory& trajectory,
        double turnaroundBreakAngleDegrees,
        double jumpBreakDistanceMeters, bool continuous = false)
    {
        const double cosTurnThreshold = turnaroundBreakAngleDegrees > 0.0
            ? std::cos(std::clamp(turnaroundBreakAngleDegrees, 1.0, 179.0) * kPi / 180.0)
            : -2.0;

        std::vector<RawPassCandidate> candidates;
        for (std::size_t segIdx = 0; segIdx < trajectory.segments.size(); ++segIdx)
        {
            const auto& segment = trajectory.segments[segIdx];
            if (segment.points.empty() || (!continuous && !segment.sprayEnabled))
                continue;

            bool inPass = false;
            bool passStartedAfterTurn = false;
            std::size_t passStart = 0;
            double accumLen = 0.0;
            Eigen::Vector3d prevDir = Eigen::Vector3d::Zero();
            bool hasPrevDir = false;

            for (std::size_t ptIdx = 0; ptIdx + 1 < segment.points.size(); ++ptIdx)
            {
                const auto& p0 = segment.points[ptIdx];
                const auto& p1 = segment.points[ptIdx + 1];
                const Eigen::Vector3d delta = p1.tcpPose.translation() - p0.tcpPose.translation();
                const double len = delta.norm();
                const bool activeInterval = (continuous || (p0.sprayEnabled &&
                    p0.pointType == spraytrajectory::SprayPathPointType::Regular))
                    && !p1.isJointMove
                    && len > 1.0e-7;

                if (!activeInterval)
                {
                    if (inPass)
                    {
                        candidates.push_back({
                            segIdx, passStart, ptIdx, accumLen, passStartedAfterTurn, false });
                        inPass = false;
                        hasPrevDir = false;
                    }
                    continue;
                }

                const Eigen::Vector3d dir = delta / len;
                const bool jumpBreak = jumpBreakDistanceMeters > 0.0 && len > jumpBreakDistanceMeters;
                const bool turnBreak = hasPrevDir && turnaroundBreakAngleDegrees > 0.0
                    && prevDir.dot(dir) < cosTurnThreshold;

                if (inPass && (jumpBreak || turnBreak))
                {
                    candidates.push_back({
                        segIdx, passStart, ptIdx, accumLen, passStartedAfterTurn, turnBreak });
                    inPass = false;
                    hasPrevDir = false;
                }

                if (!inPass)
                {
                    inPass = true;
                    passStart = ptIdx;
                    accumLen = 0.0;
                    passStartedAfterTurn = turnBreak;
                }
                accumLen += len;
                prevDir = dir;
                hasPrevDir = true;
            }

            if (inPass)
            {
                candidates.push_back({
                    segIdx, passStart, segment.points.size() - 1, accumLen, passStartedAfterTurn, false });
            }
            if (continuous) {
                // The motion stream also interpolates the last point to the next segment's first.
                auto next = segIdx + 1;
                while (next < trajectory.segments.size() && trajectory.segments[next].points.empty()) ++next;
                if (next == trajectory.segments.size()) continue;
                const auto& arrival = trajectory.segments[next].points.front();
                const double length = (arrival.tcpPose.translation() - segment.points.back().tcpPose.translation()).norm();
                if (arrival.isJointMove || length <= 1.0e-7) continue;
                if (inPass) {
                    ++candidates.back().endPointIndex;
                    candidates.back().lengthMeters += length;
                } else {
                    candidates.push_back({segIdx, segment.points.size()-1, segment.points.size(), length, false, false});
                }
            }
        }

        double maxPassLen = 0.0;
        for (const auto& c : candidates)
            maxPassLen = std::max(maxPassLen, c.lengthMeters);

        std::vector<PassIntervalRange> passes;
        passes.reserve(candidates.size());
        int passCounter = 0;
        for (const auto& c : candidates)
        {
            const std::size_t segCount = c.endPointIndex - c.startPointIndex;
            // Filter out short stepover/turnaround bridges bounded by sharp turns on both ends
            // (e.g., serpentine .LS stepover moves) so transition bridges preserve nominal speed.
            const bool isShortTurnaroundBridge =
                candidates.size() >= 3
                && c.startedAfterTurn
                && c.endedBeforeTurn
                && segCount <= 3
                && c.lengthMeters < 0.45 * maxPassLen;
            if (isShortTurnaroundBridge && !continuous)
                continue;

            passes.push_back({ passCounter++, c.segmentIndex, c.startPointIndex, c.endPointIndex });
        }
        return passes;
    }

    inline PassUniformityMetrics calculatePassMetrics(
        const std::vector<PassTargetThicknessSample>& samples,
        bool useAfter,
        double targetThicknessMeters,
        bool interiorOnly)
    {
        PassUniformityMetrics m;
        std::vector<double> values;
        values.reserve(samples.size());
        for (const auto& s : samples)
        {
            if (!s.valid || s.occluded)
                continue;
            if (interiorOnly && !s.interiorWeightActive)
                continue;
            values.push_back(useAfter ? s.afterThicknessMeters : s.beforeThicknessMeters);
        }
        if (values.empty() && interiorOnly)
        {
            for (const auto& s : samples)
            {
                if (s.valid && !s.occluded)
                    values.push_back(useAfter ? s.afterThicknessMeters : s.beforeThicknessMeters);
            }
        }
        if (values.empty())
            return m;

        m.validSampleCount = values.size();
        m.minThicknessMeters = *std::min_element(values.begin(), values.end());
        m.maxThicknessMeters = *std::max_element(values.begin(), values.end());
        m.rangeThicknessMeters = m.maxThicknessMeters - m.minThicknessMeters;
        const double sum = std::accumulate(values.begin(), values.end(), 0.0);
        m.meanThicknessMeters = sum / static_cast<double>(values.size());

        double varSum = 0.0;
        double sqErrSum = 0.0;
        double maxErr = 0.0;
        for (double v : values)
        {
            const double dv = v - m.meanThicknessMeters;
            varSum += dv * dv;
            const double err = std::abs(v - targetThicknessMeters);
            maxErr = std::max(maxErr, err);
            sqErrSum += err * err;
        }
        m.stdDevThicknessMeters = std::sqrt(varSum / static_cast<double>(values.size()));
        m.coefficientOfVariation = m.meanThicknessMeters > 1.0e-12
            ? (m.stdDevThicknessMeters / m.meanThicknessMeters)
            : 0.0;
        m.maxAbsErrorMeters = maxErr;
        m.rmseMeters = std::sqrt(sqErrSum / static_cast<double>(values.size()));
        return m;
    }

}
