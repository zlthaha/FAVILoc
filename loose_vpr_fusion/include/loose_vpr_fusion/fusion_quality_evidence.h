#pragma once

#include "loose_vpr_fusion/fusion_types.h"

#include <vpr_loose_msgs/msg/loose_vpr_measurement.hpp>

#include <cstdint>
#include <string>

namespace loose_vpr_fusion
{

// Runtime subset of the offline candidate-quality policy.  GT is never used
// here; missing contextual fields are neutral rather than negative evidence.
struct QualityEvidenceResult
{
    bool evaluated = false;
    bool pass = true;
    int primary_votes = 0;
    int score = 0;
    bool geometry_pass = false;
    bool temporal_known = false;
    bool temporal_consistent = false;
    bool prediction_known = false;
    bool prediction_close = false;
    bool retrieval_margin_known = false;
    bool retrieval_margin_support = false;
    std::string detail;
};

QualityEvidenceResult evaluateQualityEvidence(
    const vpr_loose_msgs::msg::LooseVprMeasurement& measurement,
    const TemporalConsistencyDiagnostic& temporal);

// Returns a bounded covariance multiplier for a geometrically valid but
// weak-evidence candidate.  Evidence is confidence information, not a hard
// validity test; geometry failures are left to the normal Fusion gates.
double qualityEvidenceCovarianceInflation(const QualityEvidenceResult& result);

// Scale a copy of an accepted ordinary graph factor's covariance. Raw Matcher
// and admission covariance must not be passed here. Unknown support is neutral.
double applyPrincipalSupportFactorInflation(
    const vpr_loose_msgs::msg::LooseVprMeasurement& measurement,
    double weak_support_inflation, Eigen::Matrix2d* factor_covariance);

}  // namespace loose_vpr_fusion
