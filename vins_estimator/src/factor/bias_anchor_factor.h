#pragma once
#include "navbridge/bias_anchor.hpp"
#include <ceres/ceres.h>

// Holds the accelerometer bias of one frame near a reference (see navbridge/bias_anchor.hpp).
// Parameter block: one speed-bias block of size 9.
class BiasAnchorFactor : public ceres::SizedCostFunction<3, 9>
{
  public:
    BiasAnchorFactor() = delete;
    BiasAnchorFactor(const double *reference, double frame_sigma) : frame_sigma_(frame_sigma)
    {
        for (int k = 0; k < 3; ++k)
            reference_[k] = reference[k];
    }
    virtual bool Evaluate(double const *const *parameters, double *residuals, double **jacobians) const
    {
        navbridge::bias_anchor_evaluate(parameters[0], reference_, frame_sigma_, residuals,
                                        jacobians ? jacobians[0] : nullptr);
        return true;
    }

  private:
    double reference_[3];
    double frame_sigma_;
};
