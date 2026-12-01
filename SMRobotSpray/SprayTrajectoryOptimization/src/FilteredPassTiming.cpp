#include "FilteredPassTiming.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace sprayoptimization::detail
{
    int commandTicks(double length, double command, double overrideRatio)
    {
        const double ratio = length / (itp * (command * overrideRatio));
        const double nearest = std::round(ratio);
        const double value = std::abs(ratio - nearest) <= 8 * std::numeric_limits<double>::epsilon() * ratio
            ? nearest : std::ceil(ratio);
        if (!std::isfinite(value) || value > std::numeric_limits<int>::max() - 72)
            throw std::length_error("ITP duration exceeds the representable tick count.");
        return std::max(1, static_cast<int>(value));
    }

    double lockedCommand(double length, int ticks, double overrideRatio)
    {
        const double scale = length * 1000.0 / (itp * overrideRatio);
        double mm = std::ceil(scale / ticks) + 1;
        if (ticks > 1 && mm >= scale / (ticks - 1))
            --mm;
        return mm * 0.001;
    }

    namespace
    {
        // Prefix mass of the causal discrete Box(36)*Box(36) impulse response.
        double trianglePrefix(std::int64_t n)
        {
            constexpr int support = 2 * boxWidth - 1;
            constexpr double denominator = 2.0 * boxWidth * boxWidth;
            if (n <= 0) return 0;
            if (n >= support) return 1;
            if (n <= boxWidth) return double(n * (n + 1)) / denominator;
            const auto tail = support - n;
            return 1.0 - double(tail * (tail + 1)) / denominator;
        }
    }

    struct NormalEquations
    {
        Eigen::MatrixXd h;
        Eigen::VectorXd rhs;
        explicit NormalEquations(int n) : h(Eigen::MatrixXd::Zero(n,n)), rhs(Eigen::VectorXd::Zero(n)) {}
    };

    static Eigen::VectorXd evaluateFilter(const TimingFit& fit, NormalEquations* system)
    {
        const int count = static_cast<int>(fit.blocks.size());
        const int rows = static_cast<int>(fit.sampleArcs.size());
        Eigen::VectorXd slow(rows);
        std::vector<double> coefficients(fit.variableCount);
        std::vector<std::int64_t> starts(count + 1);
        std::vector<double> contributions(count);
        for (int j = 0; j < count; ++j)
            starts[j + 1] = starts[j] + fit.ticks[j] + fit.blocks[j].gapAfter;

        // The monotonically filtered scalar path coordinate associates a point on
        // the original polyline with its ITP interval, even at a reversing corner.
        // Speed is the norm of the filtered VECTOR increment in that interval.
        int row = 0, first = 0, last = 0;
        double arc = 0;
        for (std::int64_t tick = 0; row < rows && tick < starts.back() + 70; ++tick) {
            while (last + 1 < count && starts[last + 1] <= tick) ++last;
            while (first < last && starts[first] + fit.ticks[first] + 70 <= tick) ++first;
            Eigen::Vector3d delta = Eigen::Vector3d::Zero();
            double advance = 0;
            for (int j = first; j <= last; ++j) {
                const auto age = tick - starts[j] + 1;
                const double share = (trianglePrefix(age) - trianglePrefix(age - fit.ticks[j])) / fit.ticks[j];
                contributions[j] = share * fit.blocks[j].length;
                advance += contributions[j];
                delta += share * fit.blocks[j].delta;
            }
            // Interior of a long constant pulse has identical filtered increments.
            std::int64_t repeat = 1;
            if (first == last && tick >= starts[first] + 70 && tick < starts[first] + fit.ticks[first])
                repeat = starts[first] + fit.ticks[first] - tick;
            const double endArc = arc + advance * repeat;
            if (row < rows && advance > 0 && fit.sampleArcs[row] <= endArc) {
                const double slowness = itp / std::max(1.0e-12, delta.norm());
                const int from = std::max(first, fit.firstVariable);
                const int to = std::min(last, fit.firstVariable + fit.variableCount - 1);
                double localSlowness = 0;
                if (system) {
                    for (int j = from; j <= to; ++j) {
                        const double share = slowness * contributions[j] / advance;
                        coefficients[j-fit.firstVariable] = share / fit.ticks[j];
                        localSlowness += share;
                    }
                }
                double weight = 0, weightedTarget = 0;
                do {
                    slow[row] = slowness;
                    if (system) {
                        weight += fit.weights[row];
                        weightedTarget += fit.weights[row] * fit.target[row];
                    }
                    ++row;
                } while (row < rows && fit.sampleArcs[row] <= endArc);
                if (system) {
                    // Rows in one ITP interval share the same sparse kernel. Accumulate
                    // K'WK and K'W(target - fixed context) directly in the little SPD system.
                    const double rhs = weightedTarget - weight * (slowness - localSlowness);
                    for (int j = from-fit.firstVariable; j <= to-fit.firstVariable; ++j) {
                        system->rhs[j] += coefficients[j] * rhs;
                        const double weighted = coefficients[j] * weight;
                        for (int k = from-fit.firstVariable; k <= j; ++k)
                            system->h(j,k) += weighted * coefficients[k];
                    }
                }
            }
            arc = endArc;
            tick += repeat - 1;
        }
        if (row != rows) throw std::runtime_error("Filtered path did not cover the spray samples.");
        return slow;
    }

    Eigen::VectorXd filteredSlowness(const TimingFit& fit)
    {
        return evaluateFilter(fit, nullptr);
    }

    namespace
    {
        int feasibleTicks(const MotionBlock& block, double desired, double ratio)
        {
            int ticks = static_cast<int>(std::round(std::clamp(desired, double(block.minTicks), double(block.maxTicks))));
            // Slow, long moves can skip tick bins at integer mm/sec resolution.
            const double scale = block.length * 1000 / (itp * ratio);
            const double threshold = std::ceil(scale / ticks);
            int best = -1;
            for (double mm : {threshold, std::max(1.0, threshold - 1)}) {
                const int actual = commandTicks(block.length, mm * 0.001, ratio);
                if (actual >= block.minTicks && actual <= block.maxTicks &&
                    commandTicks(block.length, lockedCommand(block.length, actual, ratio), ratio) == actual &&
                    (best < 0 || std::abs(actual - desired) < std::abs(best - desired)))
                    best = actual;
            }
            if (best < 0) throw std::runtime_error("No integer mm/sec command within the segment tick bounds.");
            return best;
        }

        Eigen::VectorXd boundedFit(const Eigen::MatrixXd& h, const Eigen::VectorXd& rhs,
            const Eigen::VectorXd& lower, const Eigen::VectorXd& upper)
        {
            Eigen::VectorXd x = h.ldlt().solve(rhs).cwiseMax(lower).cwiseMin(upper);
            Eigen::VectorXd gradient = h * x - rhs;
            for (int sweep = 0; sweep < 100; ++sweep) {
                double change = 0;
                for (Eigen::Index j = 0; j < x.size(); ++j) {
                    const double next = std::clamp(x[j] - gradient[j] / h(j,j), lower[j], upper[j]);
                    const double step = next - x[j];
                    x[j] = next;
                    gradient.noalias() += h.col(j) * step;
                    change = std::max(change, std::abs(step));
                }
                if (change < 1e-6) break;
            }
            return x;
        }
    }

    void fitIntegerTicks(TimingFit& fit, const PassSpeedOptimizationOptions& options,
        SinglePassSpeedResult& result, double& kernelSolveMilliseconds)
    {
        const int n = fit.variableCount;
        const int first = fit.firstVariable;
        Eigen::VectorXd lower(n), upper(n), invLength(n), x(n);
        for (int j = 0; j < n; ++j) {
            const auto& b = fit.blocks[first + j];
            lower[j] = b.minTicks;
            upper[j] = b.maxTicks;
            invLength[j] = itp / b.length;
        }
        const auto start = std::chrono::steady_clock::now();
        for (int iteration = 0; iteration < 2; ++iteration) {
            NormalEquations system(n);
            evaluateFilter(fit, &system);
            auto& h = system.h;
            auto& rhs = system.rhs;
            h.triangularView<Eigen::StrictlyUpper>() = h.transpose();
            for (int j = 0; j < n; ++j) x[j] = fit.ticks[first + j];
            for (int j = 0; j < n; ++j) {
                // Positive diagonal also anchors unobserved segments at their seed.
                const bool air = fit.blocks[first + j].air;
                const double ridge = (air ? 1e-4 : 1e-8) / (lower[j] * lower[j]);
                h(j,j) += ridge;
                rhs[j] += ridge * (air ? lower[j] : x[j]);
                for (int order = 1; order <= 2 && order <= j; ++order) {
                    Eigen::Vector3d diff(invLength[j], -order * invLength[j-1],
                        order == 2 ? invLength[j-2] : 0);
                    const double weight = order == 1 ? options.firstOrderSmoothness : options.secondOrderSmoothness;
                    for (int a = 0; a <= order; ++a)
                        for (int b = 0; b <= order; ++b)
                            h(j-a,j-b) += std::max(0.0, weight) * diff[a] * diff[b];
                }
            }
            x = boundedFit(h, rhs, lower, upper);
            double carry = 0;
            for (int j = 0; j < n; ++j) {
                int& ticks = fit.ticks[first + j];
                ticks = feasibleTicks(fit.blocks[first + j], x[j] + carry, options.speedOverrideRatio);
                carry += x[j] - ticks;
            }
            ++result.qpIterations;
        }
        kernelSolveMilliseconds += std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count();

        const auto error = [&] {
            return (filteredSlowness(fit) - fit.target).array().square().matrix().dot(fit.weights)
                / fit.weights.sum();
        };
        double best = error();
        for (int sweep = 0; sweep < 2; ++sweep) {
            for (int j = first; j < first + n; ++j) {
                for (int transfer : {0, 1}) {
                    if (transfer && j + 1 == first + n) continue;
                    for (int step : {-1, 1}) {
                        const auto valid = [&](int k, int change) {
                            const int m = fit.ticks[k] + change;
                            const auto& b = fit.blocks[k];
                            return m >= b.minTicks && m <= b.maxTicks && commandTicks(b.length,
                                lockedCommand(b.length, m, options.speedOverrideRatio), options.speedOverrideRatio) == m;
                        };
                        if (!valid(j, step) || (transfer && !valid(j + 1, -step))) continue;
                        fit.ticks[j] += step;
                        if (transfer) fit.ticks[j+1] -= step;
                        const double trial = error();
                        if (trial < best || (!transfer && step < 0 && trial - best < 1e-4)) {
                            best = trial;
                        } else {
                            fit.ticks[j] -= step;
                            if (transfer) fit.ticks[j+1] += step;
                        }
                    }
                }
            }
        }
    }
}
