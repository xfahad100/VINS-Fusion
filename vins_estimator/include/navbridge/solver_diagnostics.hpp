#pragma once
// Opt-in observation only: never writes estimator state, solver parameters,
// solver options, health, reset requests, calibration, or wire messages.
#include <ceres/ceres.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <locale>
#include <sstream>
#include <string>
#include <vector>

namespace navbridge {
inline bool solver_diagnostics_enabled() {
    const char *value = std::getenv("VINS_SOLVER_DIAGNOSTICS");
    return value && std::strcmp(value, "1") == 0;
}
inline std::string diagnostic_string(const std::string &value) {
    std::string out = "\"";
    const char hex[] = "0123456789abcdef";
    for (unsigned char c : value) {
        if (c == '"' || c == '\\') { out += '\\'; out += char(c); }
        else if (c < 32) { out += "\\u00"; out += hex[c >> 4]; out += hex[c & 15]; }
        else out += char(c);
    }
    return out + '"';
}
inline void diagnostic_number(std::ostream &out, double x) {
    if (std::isfinite(x)) out << x;
    else out << "null";
}
class SolverDiagnosticSampler {
    bool enabled_;
    uint64_t last_ = 0;
  public:
    explicit SolverDiagnosticSampler(bool enabled) : enabled_(enabled) {}
    bool due(uint64_t now) {
        if (!enabled_) return false;
        if (last_ && now >= last_ && now - last_ < 1000000000) return false;
        last_ = now;
        return true;
    }
};
struct DiagnosticResidualGroup {
    std::vector<ceres::ResidualBlockId> ids;
    void add(ceres::ResidualBlockId id) { ids.push_back(id); }
};
struct DiagnosticResidualStats {
    size_t blocks = 0, scalars = 0;
    bool evaluated = false;
    double raw_cost = std::numeric_limits<double>::quiet_NaN();
    double cost = std::numeric_limits<double>::quiet_NaN();
    double raw_rms = std::numeric_limits<double>::quiet_NaN();
    double objective_rms = std::numeric_limits<double>::quiet_NaN();
};
inline DiagnosticResidualStats diagnostic_residuals(ceres::Problem &problem,
        const DiagnosticResidualGroup &group, bool has_loss) {
    DiagnosticResidualStats s;
    s.blocks = group.ids.size();
    // IMPORTANT: Ceres treats an empty selection as ALL residuals.
    // An absent group must therefore never call Evaluate with an empty list.
    if (group.ids.empty()) { s.raw_cost = s.cost = 0; return s; }
    ceres::Problem::EvaluateOptions options;
    options.residual_blocks = group.ids;
    options.apply_loss_function = false;
    options.num_threads = 1;
    std::vector<double> residuals;
    double raw_cost = 0, cost = 0;
    if (!problem.Evaluate(options, &raw_cost, &residuals, nullptr, nullptr) ||
        residuals.empty() || !std::isfinite(raw_cost) || raw_cost < 0) return s;
    for (double r : residuals) if (!std::isfinite(r)) return s;
    cost = raw_cost;
    if (has_loss) {
        options.apply_loss_function = true;
        if (!problem.Evaluate(options, &cost, nullptr, nullptr, nullptr) ||
            !std::isfinite(cost) || cost < 0) return s;
    }
    s.scalars = residuals.size(); s.evaluated = true;
    s.raw_cost = raw_cost; s.cost = cost;
    s.raw_rms = std::sqrt(2 * raw_cost / s.scalars);
    s.objective_rms = std::sqrt(2 * cost / s.scalars);
    return s;
}
// Classify only the explicit Ceres termination message. Elapsed time alone
// cannot establish why the solver stopped. -1 means an unknown NO_CONVERGENCE.
inline int diagnostic_limit(const ceres::Solver::Summary &summary, bool time_limit) {
    const bool timed = summary.message.find("Maximum solver time reached") != std::string::npos;
    const bool iterated = summary.message.find("Maximum number of iterations reached") != std::string::npos;
    if (summary.termination_type == ceres::NO_CONVERGENCE && !timed && !iterated) return -1;
    return time_limit ? int(timed) : int(iterated);
}
struct SolverDiagnosticContext {
    uint64_t host_ns = 0, sensor_ns = 0, capture_ns = 0, tracker_session = 0;
    uint32_t generation = 0;
    int state_before_health_update = 0;
    double residual_limit = 0;
};
inline std::string solver_diagnostic_event(ceres::Problem &problem,
        const DiagnosticResidualGroup &visual, const DiagnosticResidualGroup &imu,
        const DiagnosticResidualGroup &prior, const ceres::Solver::Options &options,
        const ceres::Solver::Summary &summary, const SolverDiagnosticContext &context,
        double solve_wall_s, double diagnostic_start_s, double (*now_s)()) {
    const auto vs = diagnostic_residuals(problem, visual, true);
    const auto is = diagnostic_residuals(problem, imu, false);
    const auto ps = diagnostic_residuals(problem, prior, false);
    const bool complete = (vs.blocks == 0 || vs.evaluated) &&
                          (is.blocks == 0 || is.evaluated) &&
                          (ps.blocks == 0 || ps.evaluated);
    const double sum = complete ? vs.cost + is.cost + ps.cost :
        std::numeric_limits<double>::quiet_NaN();
    const size_t scalars = vs.scalars + is.scalars + ps.scalars;
    const bool matches = complete && std::isfinite(summary.final_cost) &&
        std::abs(sum-summary.final_cost) <= 1e-6 * std::max(1.0,std::abs(summary.final_cost)) &&
        scalars == size_t(std::max(0,summary.num_residuals));
    std::ostringstream out;
    out.imbue(std::locale::classic()); out.precision(17);
    out << "VINS_SOLVER {\"host_ns\":" << context.host_ns
        << ",\"sensor_ns\":" << context.sensor_ns << ",\"capture_ns\":" << context.capture_ns
        << ",\"generation\":" << context.generation << ",\"tracker_session\":" << context.tracker_session
        << ",\"state_before_health_update\":" << context.state_before_health_update
        << ",\"termination\":" << diagnostic_string(ceres::TerminationTypeToString(summary.termination_type))
        << ",\"message\":" << diagnostic_string(summary.message)
        << ",\"solution_usable\":" << (summary.IsSolutionUsable() ? "true" : "false")
        << ",\"iteration_records\":" << summary.iterations.size() << ",\"last_iteration\":";
    if (summary.iterations.empty()) out << "null"; else out << summary.iterations.back().iteration;
    out << ",\"successful_steps\":" << summary.num_successful_steps
        << ",\"unsuccessful_steps\":" << summary.num_unsuccessful_steps
        << ",\"max_iterations\":" << options.max_num_iterations << ",\"max_solver_time_s\":";
    diagnostic_number(out,options.max_solver_time_in_seconds);
    const auto limit = [&](const char *name, int reached) {
        out << ",\"" << name << "\":";
        if (reached < 0) out << "null"; else out << (reached ? "true" : "false");
    };
    limit("time_limit_reached",diagnostic_limit(summary,true));
    limit("iteration_limit_reached",diagnostic_limit(summary,false));
    out << ",\"solve_wall_s\":"; diagnostic_number(out,solve_wall_s);
    out << ",\"ceres_total_s\":"; diagnostic_number(out,summary.total_time_in_seconds);
    out << ",\"ceres_minimizer_s\":"; diagnostic_number(out,summary.minimizer_time_in_seconds);
    out << ",\"initial_cost\":"; diagnostic_number(out,summary.initial_cost);
    out << ",\"final_cost\":"; diagnostic_number(out,summary.final_cost);
    out << ",\"num_residuals\":" << summary.num_residuals << ",\"gated_rms\":";
    const double rms = summary.IsSolutionUsable() && std::isfinite(summary.final_cost) &&
        summary.num_residuals > 0 ? std::sqrt(2*summary.final_cost/summary.num_residuals) :
        std::numeric_limits<double>::quiet_NaN();
    diagnostic_number(out,rms);
    out << ",\"residual_limit\":"; diagnostic_number(out,context.residual_limit);
    out << ",\"evaluated_cost_sum\":"; diagnostic_number(out,sum);
    out << ",\"cost_partition_matches\":" << (matches ? "true" : "false");
    const auto group = [&](const char *name, const DiagnosticResidualStats &s) {
        out << ",\"" << name << "\":{\"blocks\":" << s.blocks << ",\"scalars\":" << s.scalars
            << ",\"evaluated\":" << (s.evaluated ? "true" : "false") << ",\"weighted_raw_rms\":";
        diagnostic_number(out,s.raw_rms);
        out << ",\"objective_rms\":"; diagnostic_number(out,s.objective_rms);
        out << ",\"raw_cost\":"; diagnostic_number(out,s.raw_cost);
        out << ",\"objective_cost\":"; diagnostic_number(out,s.cost);
        out << ",\"cost_fraction\":";
        diagnostic_number(out,matches && summary.final_cost > 0 ? s.cost/summary.final_cost :
            std::numeric_limits<double>::quiet_NaN());
        out << '}';
    };
    group("visual",vs); group("imu",is); group("marginalization",ps);
    out << ",\"diagnostic_s\":"; diagnostic_number(out,now_s()-diagnostic_start_s);
    out << '}'; return out.str();
}
} // namespace navbridge
