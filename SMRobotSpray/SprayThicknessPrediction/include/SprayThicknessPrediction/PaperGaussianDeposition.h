#pragma once

#include <SprayThicknessPrediction/ThicknessPrediction.h>

#include <algorithm>
#include <cmath>

namespace spraythickness
{
    // The calibrated CPU deposition model shared by spacing and pass-speed optimization.
    class PaperGaussianDeposition
    {
    public:
        explicit PaperGaussianDeposition(const PaperGaussianParameters& dep,
            double processScale = 1.0)
            : m_patternCosine(std::cos(dep.rotationRadians)),
              m_patternSine(std::sin(dep.rotationRadians)),
              m_phiOffset(dep.phiOffsetRadians),
              m_psiOffset(dep.psiOffsetRadians),
              m_invSigmaPhi(1.0 / std::max(dep.sigmaPhiRadians, 1.0e-6)),
              m_invSigmaPsi(1.0 / std::max(dep.sigmaPsiRadians, 1.0e-6)),
              m_maxSigma(std::max({ dep.sigmaPhiRadians, dep.sigmaPsiRadians, 1.0e-6 })),
              m_referenceDistanceMm(std::max(dep.referenceDistanceMeters * 1000.0, 1.0e-3)),
              m_referenceProjection(std::max(1.0e-6,
                  std::cos((90.0 - dep.referenceAngleDegrees) * kPi / 180.0))),
              m_referenceDistanceEfficiency(distanceEfficiency(m_referenceDistanceMm)),
              m_referenceAngleEfficiency(angleEfficiency(dep.referenceAngleDegrees)),
              m_peakScale(dep.amplitudeMillimeters * processScale
                  / std::max(dep.referenceExposureSeconds, 1.0e-6))
        {
        }

        double maxSigmaRadians() const { return m_maxSigma; }
        double referenceDistanceMillimeters() const { return m_referenceDistanceMm; }

        double normalizedPatternRadiusSquared(double phiAxisMm, double psiAxisMm,
            double axialDistanceMm) const
        {
            const double phi = std::atan2(phiAxisMm, axialDistanceMm) - m_phiOffset;
            const double psi = std::atan2(psiAxisMm, axialDistanceMm) - m_psiOffset;
            const double rPhi = (m_patternCosine * phi + m_patternSine * psi) * m_invSigmaPhi;
            const double rPsi = (-m_patternSine * phi + m_patternCosine * psi) * m_invSigmaPsi;
            return rPhi * rPhi + rPsi * rPsi;
        }

        double peakRateMillimetersPerSecond(double distanceMm, double cosineIncidence) const
        {
            const double angleDeg = 90.0 - std::acos(std::clamp(cosineIncidence, -1.0, 1.0))
                * 180.0 / kPi;
            const double geometryScale = (m_referenceDistanceMm * m_referenceDistanceMm
                / std::max(distanceMm * distanceMm, 1.0e-12))
                * (std::max(1.0e-6, cosineIncidence) / m_referenceProjection);
            return m_peakScale * geometryScale
                * (distanceEfficiency(distanceMm) / m_referenceDistanceEfficiency)
                * (angleEfficiency(angleDeg) / m_referenceAngleEfficiency);
        }

        static double distanceEfficiency(double distanceMm)
        {
            const double x = std::max(distanceMm, 1.0e-6);
            const double z = std::log(x / 106.8615) / 0.0839;
            return 0.9789 + 0.1456 * std::exp(-(z * z));
        }

        static double angleEfficiency(double angleDegrees)
        {
            return std::max(1.0e-6, (40.81414 + 0.73808 * angleDegrees
                - 0.000838598 * angleDegrees * angleDegrees) * 0.01);
        }

    private:
        static constexpr double kPi = 3.1415926535897932384626433832795;
        double m_patternCosine;
        double m_patternSine;
        double m_phiOffset;
        double m_psiOffset;
        double m_invSigmaPhi;
        double m_invSigmaPsi;
        double m_maxSigma;
        double m_referenceDistanceMm;
        double m_referenceProjection;
        double m_referenceDistanceEfficiency;
        double m_referenceAngleEfficiency;
        double m_peakScale;
    };
}
