/**
 * Timed-trajectory executor of zmq_io.
 *
 * Service thread side (srv_traj_*): parses and validates requests, allocates trajectories and
 * their recordings, keeps the ended trajectories until they are fetched, enforces the memory
 * budget. Loop side (traj_tick and below, called from run()): applies the submission policy,
 * replays the running trajectory one tick at a time and records it.
 *
 * The two sides meet in _traj_inbox / _traj_outbox / _traj_snapshot under _traj_mtx. The loop
 * only try_locks it (a busy lock is retried on the next tick) and never allocates or frees a
 * trajectory: both happen on the service thread.
 */
#include "zmq_io.h"
#include <xbot2/context/context.h>
#include <fmt/format.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <set>

uint64_t monotonic_ns(); // zmq_io.cpp

using namespace XBot;

namespace {

constexpr size_t TRAJ_MAX_RESULTS = 1000;      // unfetched results kept at most, oldest dropped first
constexpr size_t TRAJ_MAX_EVICTED_IDS = 1000;  // evicted ids remembered for traj_status

struct RecGroupInfo {
    const char* name;
    uint32_t bit;
    std::vector<const char*> quantities;
};

// Order of the groups inside the columns of one joint.
const std::vector<RecGroupInfo>& rec_groups()
{
    static const std::vector<RecGroupInfo> groups = {
        {"joint",               TRAJ_REC_JOINT,     {"pos", "vel", "eff"}},
        {"motor",               TRAJ_REC_MOTOR,     {"pos", "vel", "torque"}},
        {"filtered_references", TRAJ_REC_FILTERED,  {"pos", "vel", "eff", "stiffness", "damping"}},
        {"commanded",           TRAJ_REC_COMMANDED, {"pos", "vel", "eff", "stiffness", "damping"}},
        {"temperature",         TRAJ_REC_TEMP,      {"motor", "board"}},
    };
    return groups;
}

const char* state_name(TrajState s)
{
    switch(s)
    {
    case TrajState::Queued:    return "queued";
    case TrajState::Running:   return "running";
    case TrajState::Success:   return "success";
    case TrajState::Aborted:   return "aborted";
    case TrajState::Preempted: return "preempted";
    case TrajState::Cancelled: return "cancelled";
    case TrajState::Rejected:  return "rejected";
    }
    return "unknown";
}

int64_t steady_ns()
{
    // xbot2 steady clock: follows the simulation time when xbot2 runs on it
    return chrono::steady_clock::now().time_since_epoch().count();
}

std::string missing_field(const char* key)
{
    return "missing or invalid '" + std::string(key) + "' field";
}

/**
 * Motor torque, on xbot2 versions whose robot interface has getMotorTorque(); returns false
 * (out untouched) on the others.
 */
template <typename Robot>
bool read_motor_torque(Robot& robot, Eigen::VectorXd& out)
{
    if constexpr (requires { robot.getMotorTorque(out); })
    {
        robot.getMotorTorque(out);
        return true;
    }
    else
    {
        return false;
    }
}

}

/* ------------------------------------------------------------------------------------------ */
/*                                       initialization                                       */
/* ------------------------------------------------------------------------------------------ */

bool ZmqIO::traj_init()
{
    getParam("~traj_max_samples", _traj_max_samples);
    getParam("~traj_max_queue", _traj_max_queue);
    getParam("~traj_max_recording_mb", _traj_max_recording_mb);
    getParam("~traj_start_tolerance", _traj_start_tolerance);
    getParam("~traj_clamp_to_limits", _traj_clamp_to_limits);
    getParam("~traj_velocity_limit", _traj_vel_limit);
    getParam("~traj_effort_limit", _traj_eff_limit);
    getParam("~traj_position_error_limit", _traj_pos_err_limit);

    if(_traj_max_samples < 1 || _traj_max_queue < 0 || !(_traj_max_recording_mb > 0.0) ||
       !(_traj_start_tolerance >= 0.0))
    {
        jerror("invalid trajectory parameters: traj_max_samples {}, traj_max_queue {}, "
               "traj_max_recording_mb {}, traj_start_tolerance {}",
               _traj_max_samples, _traj_max_queue, _traj_max_recording_mb, _traj_start_tolerance);
        return false;
    }

    _period_s = getPeriodSec();
    if(!(_period_s > 0.0))
    {
        jwarn("could not read the plugin period, trajectories assume 1 ms");
        _period_s = 0.001;
    }

    _nv = _robot->getNv();
    _nv_offset = _nv - getStateJointNum();
    _robot->getJointLimits(_qmin_all, _qmax_all);

    // Size the state buffers once, so that reading them in the loop does not allocate.
    _robot->getJointPosition(_ts_q);
    _ts_q_min.resize(_nv);
    _robot->positionToMinimal(_ts_q, _ts_q_min);
    _robot->getPositionReferenceFeedback(_ts_posref);
    _ts_posref_min.resize(_nv);
    _robot->positionToMinimal(_ts_posref, _ts_posref_min);
    _robot->getPositionReference(_ts_cmdref);
    _ts_cmdref_min.resize(_nv);
    _robot->positionToMinimal(_ts_cmdref, _ts_cmdref_min);
    _robot->getStiffness(_ts_stiff);
    _ts_commanded.assign(_nv, 0);
    _robot->getMotorPosition(_ts_motor_q);
    _ts_motor_q_min.resize(_nv);
    _robot->positionToMinimal(_ts_motor_q, _ts_motor_q_min);
    if(!read_motor_torque(*_robot, _ts_motor_tau))
    {
        _ts_motor_tau.setConstant(_nv, std::numeric_limits<double>::quiet_NaN());
        jinfo("this xbot2 version does not report the motor torque: 'motor/torque' is recorded as NaN");
    }
    _robot->getTemperatureMotor(_ts_temp_motor);
    _robot->getTemperatureBoard(_ts_temp_board);

    // Capacities used by the loop, so that pushing into them does not allocate.
    _traj_queue.reserve(_traj_max_queue);
    _traj_ended.reserve(_traj_max_queue + 4);
    _traj_outbox.reserve(_traj_max_queue + 4);
    _traj_snapshot.queue.reserve(_traj_max_queue);

    jinfo("trajectories: max {} ticks ({:.1f} s), queue {}, recording budget {} MB, start tolerance {} rad",
          _traj_max_samples, _traj_max_samples * _period_s, _traj_max_queue,
          _traj_max_recording_mb, _traj_start_tolerance);
    return true;
}

/* ------------------------------------------------------------------------------------------ */
/*                                    service thread side                                     */
/* ------------------------------------------------------------------------------------------ */

/**
 * Hands a submit/cancel to the loop and waits for its verdict. Returns false if the loop did
 * not process it in time (zmq_io not running): the request is then withdrawn untouched, and
 * a submitted trajectory is back in in.traj.
 */
bool ZmqIO::traj_send_to_loop(TrajInbox& in)
{
    const std::chrono::duration<double> timeout(std::max(0.2, 50.0 * _period_s));

    std::unique_lock<std::mutex> lk(_traj_mtx);
    _traj_inbox = std::move(in);
    _traj_inbox.done = false;
    _traj_inbox_pending.store(true, std::memory_order_release);

    const bool done = _traj_cv.wait_for(lk, timeout, [this]() { return _traj_inbox.done; });

    // With the lock held the loop cannot be processing it: either it is done or untouched.
    _traj_inbox_pending.store(false, std::memory_order_release);
    in = std::move(_traj_inbox);
    _traj_inbox = TrajInbox();
    return done;
}

/**
 * Moves the trajectories ended in the loop into the results store, freeing their waypoints
 * and the unused part of their recording.
 */
void ZmqIO::traj_collect()
{
    std::vector<TrajPtr> ended;
    {
        std::lock_guard<std::mutex> lk(_traj_mtx);
        ended.swap(_traj_outbox);
        _traj_outbox.reserve(_traj_max_queue + 4);
    }

    for(auto& t : ended)
    {
        _traj_bytes_in_use -= t->spec_bytes;
        t->release_spec();

        if(t->rec_rows < t->rec.rows())
        {
            RowMajorMatrixXd used = t->rec.topRows(t->rec_rows);
            t->rec.swap(used);
            const size_t bytes = static_cast<size_t>(t->rec.size()) * sizeof(double);
            _traj_bytes_in_use -= t->rec_bytes - bytes;
            t->rec_bytes = bytes;
        }

        const uint64_t id = t->id;
        _traj_result_order.push_back(id);
        _traj_results[id] = std::move(t);
    }

    while(_traj_results.size() > TRAJ_MAX_RESULTS)
        traj_evict_oldest_result();
}

/**
 * Drops the result that ended first.
 */
void ZmqIO::traj_evict_oldest_result()
{
    if(_traj_result_order.empty())
        return;

    const uint64_t id = _traj_result_order.front();
    _traj_result_order.pop_front();

    auto it = _traj_results.find(id);
    if(it != _traj_results.end())
    {
        _traj_bytes_in_use -= it->second->rec_bytes;
        _traj_results.erase(it);
    }

    _traj_evicted.push_back(id);
    while(_traj_evicted.size() > TRAJ_MAX_EVICTED_IDS)
        _traj_evicted.pop_front();

    Context().journal().jwarn("trajectory {} dropped before being fetched", id);
}

std::string ZmqIO::traj_reason_text(const TrajEnd& e, const std::vector<std::string>& joint_names) const
{
    const std::string jn = (e.joint >= 0 && e.joint < static_cast<int>(joint_names.size()))
        ? joint_names[e.joint] : std::string("?");

    switch(e.reason)
    {
    case TrajReason::None:
        return "";
    case TrajReason::Busy:
        return "a trajectory is running or queued (policy 'reject')";
    case TrajReason::QueueFull:
        return fmt::format("the queue is full (traj_max_queue = {})", _traj_max_queue);
    case TrajReason::StartTolerance:
        return fmt::format("joint '{}': the first waypoint is {:.4f} rad from its {}, more than the start tolerance {:.4f}",
                           jn, e.value,
                           e.start_ref == TrajStartRef::ZmqIoReference ? "position reference"
                           : e.start_ref == TrajStartRef::ReportedReference
                               ? "reported position reference (zmq_io is not commanding it)"
                               : "measured position (zmq_io is not commanding it and its stiffness is 0)",
                           e.limit);
    case TrajReason::QueueContinuity:
        return fmt::format("joint '{}': the first waypoint is {:.4f} rad from the last waypoint of trajectory {}, "
                           "more than the start tolerance {:.4f}", jn, e.value, e.other_id, e.limit);
    case TrajReason::UnknownJoint:
        return fmt::format("joint '{}' not found in the robot interface", jn);
    case TrajReason::PreemptedBy:
        return fmt::format("preempted by trajectory {}", e.other_id);
    case TrajReason::DroppedByPreempt:
        return fmt::format("dropped from the queue by trajectory {} (policy 'preempt')", e.other_id);
    case TrajReason::CancelRequest:
        return "cancelled by request";
    case TrajReason::VelocityLimit:
        return fmt::format("joint '{}' velocity {:.4f} exceeded traj_velocity_limit {:.4f}", jn, e.value, e.limit);
    case TrajReason::EffortLimit:
        return fmt::format("joint '{}' effort {:.4f} exceeded traj_effort_limit {:.4f}", jn, e.value, e.limit);
    case TrajReason::TrackingError:
        return fmt::format("joint '{}' tracking error {:.4f} exceeded traj_position_error_limit {:.4f}",
                           jn, e.value, e.limit);
    case TrajReason::SafetyTriggered:
        return "joint safety triggered";
    case TrajReason::PluginStopped:
        return "zmq_io stopped";
    }
    return "";
}

/**
 * traj_submit: yaml header + one binary frame with the waypoints, float64 row-major,
 * W x (1 + 5N): time from the start, then per joint [pos, vel, eff, stiffness, damping].
 *
 * Header fields: joint_names (N), ctrl_mode (N), n_waypoints (W), interp ('zoh' | 'linear',
 * default 'zoh'), record (list of groups, default none), policy ('reject' | 'preempt' |
 * 'queue', default 'reject'), start_tolerance (rad, default traj_start_tolerance).
 */
void ZmqIO::srv_traj_submit(const YAML::Node& req, const Blobs& in_blobs, YAML::Node& resp, Blobs&)
{
    traj_collect();

    if(in_blobs.size() != 1)
    {
        resp["message"] = "traj_submit needs exactly one binary frame with the waypoints";
        return;
    }
    if(!req["joint_names"] || !req["joint_names"].IsSequence())
    {
        resp["message"] = missing_field("joint_names");
        return;
    }
    if(!req["ctrl_mode"] || !req["ctrl_mode"].IsSequence())
    {
        resp["message"] = missing_field("ctrl_mode");
        return;
    }
    if(!req["n_waypoints"] || !req["n_waypoints"].IsScalar())
    {
        resp["message"] = missing_field("n_waypoints");
        return;
    }

    const auto names = req["joint_names"].as<std::vector<std::string>>();
    const auto modes = req["ctrl_mode"].as<std::vector<int>>();
    const int N = static_cast<int>(names.size());
    const int W = req["n_waypoints"].as<int>();

    if(N < 1 || static_cast<int>(modes.size()) != N)
    {
        resp["message"] = "joint_names must be non-empty and ctrl_mode must have one entry per joint";
        return;
    }
    if(W < 1 || W > _traj_max_samples)
    {
        resp["message"] = fmt::format("n_waypoints must be between 1 and traj_max_samples ({})", _traj_max_samples);
        return;
    }

    const std::string interp = req["interp"] ? req["interp"].as<std::string>() : std::string("zoh");
    if(interp != "zoh" && interp != "linear")
    {
        resp["message"] = "unknown interp '" + interp + "', expected 'zoh' or 'linear'";
        return;
    }

    const std::string policy_str = req["policy"] ? req["policy"].as<std::string>() : std::string("reject");
    TrajPolicy policy;
    if(policy_str == "reject")       policy = TrajPolicy::Reject;
    else if(policy_str == "preempt") policy = TrajPolicy::Preempt;
    else if(policy_str == "queue")   policy = TrajPolicy::Queue;
    else
    {
        resp["message"] = "unknown policy '" + policy_str + "', expected 'reject', 'preempt' or 'queue'";
        return;
    }

    uint32_t groups = 0;
    std::vector<std::string> group_names;
    std::vector<std::string> columns_per_joint;
    if(req["record"])
    {
        if(!req["record"].IsSequence())
        {
            resp["message"] = missing_field("record");
            return;
        }
        std::set<std::string> requested;
        for(const auto& g : req["record"])
            requested.insert(g.as<std::string>());
        for(const auto& g : requested)
        {
            auto it = std::find_if(rec_groups().begin(), rec_groups().end(),
                                   [&g](const RecGroupInfo& info) { return g == info.name; });
            if(it == rec_groups().end())
            {
                resp["message"] = "unknown record group '" + g + "'";
                return;
            }
            groups |= it->bit;
        }
        // columns in the fixed group order, whatever the request order
        for(const auto& info : rec_groups())
        {
            if(!(groups & info.bit))
                continue;
            group_names.push_back(info.name);
            for(const char* q : info.quantities)
                columns_per_joint.push_back(std::string(info.name) + "/" + q);
        }
    }

    double tol = _traj_start_tolerance;
    if(req["start_tolerance"])
        tol = req["start_tolerance"].as<double>();
    if(!(tol >= 0.0) || !std::isfinite(tol))
    {
        resp["message"] = missing_field("start_tolerance");
        return;
    }

    // joints
    std::vector<int> vidx(N);
    std::set<std::string> seen;
    for(int i = 0; i < N; ++i)
    {
        auto it = std::find(_joint_names.begin(), _joint_names.end(), names[i]);
        if(it == _joint_names.end())
        {
            resp["message"] = "unknown joint '" + names[i] + "'";
            return;
        }
        if(!seen.insert(names[i]).second)
        {
            resp["message"] = "joint '" + names[i] + "' appears more than once";
            return;
        }
        vidx[i] = _nv_offset + static_cast<int>(std::distance(_joint_names.begin(), it));
    }

    // waypoints (copied out of the frame: its data is not guaranteed to be aligned)
    const int wp_cols = 1 + 5 * N;
    const size_t expected = static_cast<size_t>(W) * wp_cols * sizeof(double);
    if(in_blobs[0].size() != expected)
    {
        resp["message"] = fmt::format("waypoint frame size mismatch: expected {} bytes, got {}",
                                      expected, in_blobs[0].size());
        return;
    }
    RowMajorMatrixXd wp(W, wp_cols);
    std::memcpy(wp.data(), in_blobs[0].data(), expected);

    if(!wp.allFinite())
    {
        resp["message"] = "the waypoints contain non-finite values";
        return;
    }
    if(wp(0, 0) < 0.0)
    {
        resp["message"] = "waypoint times must be >= 0";
        return;
    }
    for(int k = 1; k < W; ++k)
    {
        if(wp(k, 0) < wp(k - 1, 0))
        {
            resp["message"] = fmt::format("waypoint times decrease at waypoint {}", k);
            return;
        }
    }

    const double duration = wp(W - 1, 0);
    const double ticks = std::ceil(duration / _period_s) + 2.0;
    if(ticks > _traj_max_samples)
    {
        resp["message"] = fmt::format("trajectory too long: {:.3f} s needs {:.0f} ticks, more than traj_max_samples ({})",
                                      duration, ticks, _traj_max_samples);
        return;
    }

    // memory
    const int cols_per_joint = static_cast<int>(columns_per_joint.size());
    const int rec_capacity = groups
        ? static_cast<int>(ticks) + std::max(10, static_cast<int>(std::ceil(0.01 * ticks)))
        : 0;
    const int rec_cols = groups ? 1 + cols_per_joint * N : 0;
    const size_t rec_bytes = static_cast<size_t>(rec_capacity) * rec_cols * sizeof(double);
    const size_t spec_bytes = expected;
    const size_t total = rec_bytes + spec_bytes;
    const size_t budget = static_cast<size_t>(_traj_max_recording_mb * 1024.0 * 1024.0);

    if(total > budget)
    {
        resp["message"] = fmt::format("the trajectory needs {:.1f} MB, more than traj_max_recording_mb ({} MB)",
                                      total / 1048576.0, _traj_max_recording_mb);
        return;
    }

    // refusals that need no round trip to the loop, checked before evicting anything
    TrajSnapshot snap;
    {
        std::lock_guard<std::mutex> lk(_traj_mtx);
        snap = _traj_snapshot;
    }
    const bool busy = snap.running_id != 0 || !snap.queue.empty();
    if(policy == TrajPolicy::Reject && busy)
    {
        resp["message"] = "trajectory refused: " + traj_reason_text({TrajReason::Busy}, names);
        return;
    }
    if(policy == TrajPolicy::Queue && busy && static_cast<int>(snap.queue.size()) >= _traj_max_queue)
    {
        resp["message"] = "trajectory refused: " + traj_reason_text({TrajReason::QueueFull}, names);
        return;
    }

    // make room in the budget, dropping the oldest unfetched recordings
    while(_traj_bytes_in_use + total > budget)
    {
        auto it = std::find_if(_traj_result_order.begin(), _traj_result_order.end(),
                               [this](uint64_t id) { return _traj_results.at(id)->rec_bytes > 0; });
        if(it == _traj_result_order.end())
            break;
        const uint64_t id = *it;
        _traj_result_order.erase(it);
        _traj_bytes_in_use -= _traj_results.at(id)->rec_bytes;
        _traj_results.erase(id);
        _traj_evicted.push_back(id);
        while(_traj_evicted.size() > TRAJ_MAX_EVICTED_IDS)
            _traj_evicted.pop_front();
        Context().journal().jwarn("trajectory {} recording dropped before being fetched (traj_max_recording_mb)", id);
    }
    if(_traj_bytes_in_use + total > budget)
    {
        resp["message"] = fmt::format("trajectory refused: {:.1f} MB of traj_max_recording_mb ({} MB) are used by "
                                      "queued or running trajectories, it needs {:.1f} MB",
                                      _traj_bytes_in_use / 1048576.0, _traj_max_recording_mb, total / 1048576.0);
        return;
    }

    // build
    auto t = std::make_unique<Trajectory>();
    t->id = _traj_next_id++;
    t->W = W;
    t->N = N;
    t->linear = interp == "linear";
    t->joint_names = names;
    t->ctrl_modes = modes;
    t->vidx = vidx;
    t->start_tolerance = tol;
    t->qmin.assign(N, -std::numeric_limits<double>::infinity());
    t->qmax.assign(N, std::numeric_limits<double>::infinity());
    if(_traj_clamp_to_limits)
    {
        for(int i = 0; i < N; ++i)
        {
            t->qmin[i] = _qmin_all[vidx[i]];
            t->qmax[i] = _qmax_all[vidx[i]];
        }
    }
    t->times = wp.col(0);
    t->pvesd = wp.rightCols(5 * N);
    t->duration = duration;
    t->rec_groups = groups;
    t->rec_cols_per_joint = cols_per_joint;
    t->rec.resize(rec_capacity, rec_cols);
    t->rec_bytes = rec_bytes;
    t->spec_bytes = spec_bytes;
    t->joints.resize(N);
    t->cmd.assign(5 * N, 0.0);

    const uint64_t id = t->id;
    TrajInbox in;
    in.cmd = TrajCmd::Submit;
    in.traj = std::move(t);
    in.policy = policy;

    if(!traj_send_to_loop(in))
    {
        resp["message"] = "zmq_io is not running (the control loop did not take the trajectory)";
        return;
    }
    if(!in.accepted)
    {
        resp["message"] = "trajectory refused: " + traj_reason_text(in.verdict, names);
        return;
    }

    _traj_bytes_in_use += total;
    resp["success"] = true;
    resp["data"]["id"] = id;
}

/**
 * traj_status: with 'id', the state of that trajectory; without, the running trajectory,
 * the queue and the ended trajectories not yet fetched.
 */
void ZmqIO::srv_traj_status(const YAML::Node& req, const Blobs&, YAML::Node& resp, Blobs&)
{
    traj_collect();

    TrajSnapshot snap;
    {
        std::lock_guard<std::mutex> lk(_traj_mtx);
        snap = _traj_snapshot;
    }

    if(!req["id"])
    {
        if(snap.running_id != 0)
        {
            resp["data"]["running"]["id"] = snap.running_id;
            resp["data"]["running"]["elapsed"] = snap.running_elapsed;
            resp["data"]["running"]["duration"] = snap.running_duration;
            resp["data"]["running"]["ticks"] = snap.running_ticks;
        }
        else
        {
            resp["data"]["running"] = YAML::Node(YAML::NodeType::Null);
        }
        resp["data"]["queue"] = snap.queue;
        resp["data"]["ended"] = std::vector<uint64_t>(_traj_result_order.begin(), _traj_result_order.end());
        resp["data"]["recording_mb_in_use"] = _traj_bytes_in_use / 1048576.0;
        resp["success"] = true;
        return;
    }

    const uint64_t id = req["id"].as<uint64_t>();
    resp["data"]["id"] = id;

    if(snap.running_id == id)
    {
        resp["data"]["state"] = state_name(TrajState::Running);
        resp["data"]["elapsed"] = snap.running_elapsed;
        resp["data"]["duration"] = snap.running_duration;
        resp["data"]["ticks"] = snap.running_ticks;
        resp["success"] = true;
        return;
    }

    auto qit = std::find(snap.queue.begin(), snap.queue.end(), id);
    if(qit != snap.queue.end())
    {
        resp["data"]["state"] = state_name(TrajState::Queued);
        resp["data"]["queue_position"] = static_cast<int>(std::distance(snap.queue.begin(), qit));
        resp["success"] = true;
        return;
    }

    auto rit = _traj_results.find(id);
    if(rit != _traj_results.end())
    {
        const Trajectory& t = *rit->second;
        resp["data"]["state"] = state_name(t.state);
        resp["data"]["reason"] = traj_reason_text(t.end, t.joint_names);
        resp["data"]["ticks"] = t.ticks;
        resp["data"]["overruns"] = t.overruns;
        resp["data"]["truncated"] = t.truncated;
        resp["data"]["n_samples"] = t.rec_rows;
        resp["success"] = true;
        return;
    }

    if(std::find(_traj_evicted.begin(), _traj_evicted.end(), id) != _traj_evicted.end())
    {
        resp["data"]["state"] = "evicted";
        resp["success"] = true;
        return;
    }

    resp["message"] = fmt::format("unknown trajectory id {}", id);
}

/**
 * traj_fetch: the summary of an ended trajectory and, if it recorded anything, the recording
 * as one binary frame, float64 row-major, n_samples x (1 + len(columns_per_joint) * N):
 * time from the start, then the columns of each joint. The result is dropped once sent.
 */
void ZmqIO::srv_traj_fetch(const YAML::Node& req, const Blobs&, YAML::Node& resp, Blobs& out_blobs)
{
    traj_collect();

    if(!req["id"] || !req["id"].IsScalar())
    {
        resp["message"] = missing_field("id");
        return;
    }
    const uint64_t id = req["id"].as<uint64_t>();

    auto rit = _traj_results.find(id);
    if(rit == _traj_results.end())
    {
        TrajSnapshot snap;
        {
            std::lock_guard<std::mutex> lk(_traj_mtx);
            snap = _traj_snapshot;
        }
        if(snap.running_id == id)
            resp["message"] = fmt::format("trajectory {} is still running", id);
        else if(std::find(snap.queue.begin(), snap.queue.end(), id) != snap.queue.end())
            resp["message"] = fmt::format("trajectory {} is still queued", id);
        else if(std::find(_traj_evicted.begin(), _traj_evicted.end(), id) != _traj_evicted.end())
            resp["message"] = fmt::format("trajectory {} was dropped before being fetched", id);
        else
            resp["message"] = fmt::format("unknown trajectory id {}", id);
        return;
    }

    const Trajectory& t = *rit->second;

    std::vector<std::string> group_names, columns_per_joint;
    for(const auto& info : rec_groups())
    {
        if(!(t.rec_groups & info.bit))
            continue;
        group_names.push_back(info.name);
        for(const char* q : info.quantities)
            columns_per_joint.push_back(std::string(info.name) + "/" + q);
    }

    YAML::Node data;
    data["id"] = id;
    data["state"] = state_name(t.state);
    data["reason"] = traj_reason_text(t.end, t.joint_names);
    data["ticks"] = t.ticks;
    data["overruns"] = t.overruns;
    data["truncated"] = t.truncated;
    data["start_time"] = t.start_stamp;
    data["elapsed"] = t.elapsed;
    data["duration"] = t.duration;
    data["joint_names"] = t.joint_names;
    data["record"] = group_names;
    data["columns_per_joint"] = columns_per_joint;
    data["n_samples"] = t.rec_rows;
    resp["data"] = data;

    if(t.rec_rows > 0)
    {
        // row-major: the first rec_rows rows are contiguous
        const size_t n = static_cast<size_t>(t.rec_rows) * t.rec.cols();
        out_blobs.emplace_back(t.rec.data(), n * sizeof(double));
    }

    _traj_bytes_in_use -= t.rec_bytes;
    _traj_results.erase(rit);
    _traj_result_order.erase(std::find(_traj_result_order.begin(), _traj_result_order.end(), id));
    resp["success"] = true;
}

/**
 * traj_cancel: 'id' of a running or queued trajectory, or 'all'. A cancelled running
 * trajectory leaves the robot holding its current reference (see traj_hold).
 */
void ZmqIO::srv_traj_cancel(const YAML::Node& req, const Blobs&, YAML::Node& resp, Blobs&)
{
    traj_collect();

    if(!req["id"] || !req["id"].IsScalar())
    {
        resp["message"] = missing_field("id");
        return;
    }

    TrajInbox in;
    in.cmd = TrajCmd::Cancel;
    if(req["id"].as<std::string>() == "all")
    {
        in.cancel_all = true;
    }
    else
    {
        in.cancel_id = req["id"].as<uint64_t>();
        auto rit = _traj_results.find(in.cancel_id);
        if(rit != _traj_results.end())
        {
            resp["message"] = fmt::format("trajectory {} already ended ({})", in.cancel_id, state_name(rit->second->state));
            return;
        }
    }

    if(!traj_send_to_loop(in))
    {
        resp["message"] = "zmq_io is not running (the control loop did not answer)";
        return;
    }

    if(!in.cancel_all && in.cancelled == 0)
    {
        resp["message"] = fmt::format("no running or queued trajectory with id {}", in.cancel_id);
        return;
    }

    resp["success"] = true;
    resp["data"]["cancelled"] = in.cancelled;
}

/* ------------------------------------------------------------------------------------------ */
/*                                         loop side                                          */
/* ------------------------------------------------------------------------------------------ */

/**
 * Called by run() every tick. Returns true if a trajectory commanded the robot this tick,
 * in which case run() skips the streamed commands.
 */
bool ZmqIO::traj_tick()
{
    const bool pending = _traj_inbox_pending.load(std::memory_order_acquire);
    if(!_traj_running && _traj_queue.empty() && _traj_ended.empty() && !pending && !_traj_snapshot_stale)
        return false;

    // state for the start checks, the holds and the recordings of this tick
    uint32_t groups = 0;
    if(_traj_running)
        groups |= _traj_running->rec_groups;
    for(const auto& q : _traj_queue)
        groups |= q->rec_groups;
    if(pending)
        groups |= TRAJ_REC_MOTOR | TRAJ_REC_TEMP;
    traj_read_state(groups);

    if(_safety_flag && _safety_flag->load(std::memory_order_relaxed))
        traj_end_all(TrajReason::SafetyTriggered);
    else
        traj_start_next();

    traj_sync();

    if(!_traj_running)
        return false;

    drain_incoming_commands();
    traj_step();
    return true;
}

void ZmqIO::traj_read_state(uint32_t groups)
{
    _robot->sense(false);
    _robot->getJointPosition(_ts_q);
    _robot->positionToMinimal(_ts_q, _ts_q_min);
    _robot->getPositionReferenceFeedback(_ts_posref);
    _robot->positionToMinimal(_ts_posref, _ts_posref_min);
    _robot->getPositionReference(_ts_cmdref);
    _robot->positionToMinimal(_ts_cmdref, _ts_cmdref_min);
    _robot->getStiffness(_ts_stiff);

    if(groups & TRAJ_REC_MOTOR)
    {
        _robot->getMotorPosition(_ts_motor_q);
        _robot->positionToMinimal(_ts_motor_q, _ts_motor_q_min);
        read_motor_torque(*_robot, _ts_motor_tau);  // stays NaN where unavailable
    }
    if(groups & TRAJ_REC_TEMP)
    {
        _robot->getTemperatureMotor(_ts_temp_motor);
        _robot->getTemperatureBoard(_ts_temp_board);
    }
}

/**
 * Exchanges with the service thread, if the lock is free: processes the inbox, moves the
 * ended trajectories to the outbox, updates the snapshot.
 */
void ZmqIO::traj_sync()
{
    std::unique_lock<std::mutex> lk(_traj_mtx, std::try_to_lock);
    if(!lk.owns_lock())
        return;

    bool notify = false;
    if(_traj_inbox.cmd != TrajCmd::None && !_traj_inbox.done)
    {
        if(_traj_inbox.cmd == TrajCmd::Submit)
            traj_accept(_traj_inbox);
        else
            traj_cancel(_traj_inbox);
        _traj_inbox.done = true;
        notify = true;
    }

    for(auto& t : _traj_ended)
        _traj_outbox.push_back(std::move(t));
    _traj_ended.clear();

    _traj_snapshot.running_id = _traj_running ? _traj_running->id : 0;
    _traj_snapshot.running_elapsed = _traj_running ? _traj_running->elapsed : 0.0;
    _traj_snapshot.running_duration = _traj_running ? _traj_running->duration : 0.0;
    _traj_snapshot.running_ticks = _traj_running ? _traj_running->ticks : 0;
    _traj_snapshot.queue.clear();
    for(const auto& q : _traj_queue)
        _traj_snapshot.queue.push_back(q->id);
    _traj_snapshot_stale = false;

    lk.unlock();
    if(notify)
        _traj_cv.notify_all();
}

/**
 * Applies the submission policy. A refused trajectory stays in in.traj, for the service
 * thread to free.
 */
void ZmqIO::traj_accept(TrajInbox& in)
{
    in.accepted = false;
    TrajPtr& t = in.traj;

    if(_safety_flag && _safety_flag->load(std::memory_order_relaxed))
    {
        in.verdict.reason = TrajReason::SafetyTriggered;
        return;
    }

    const bool busy = _traj_running || !_traj_queue.empty();
    TrajEnd why;

    switch(in.policy)
    {
    case TrajPolicy::Reject:
        if(busy)
        {
            in.verdict.reason = TrajReason::Busy;
            return;
        }
        break;

    case TrajPolicy::Queue:
        if(busy)
        {
            if(static_cast<int>(_traj_queue.size()) >= _traj_max_queue)
            {
                in.verdict.reason = TrajReason::QueueFull;
                return;
            }
            // continuity with the trajectory it follows, on the joints they share
            const Trajectory& prev = _traj_queue.empty() ? *_traj_running : *_traj_queue.back();
            for(int i = 0; i < t->N; ++i)
            {
                for(int k = 0; k < prev.N; ++k)
                {
                    if(prev.vidx[k] != t->vidx[i])
                        continue;
                    const double d = std::abs(t->pvesd(0, 5 * i) - prev.pvesd(prev.W - 1, 5 * k));
                    if(d > t->start_tolerance)
                    {
                        in.verdict = {TrajReason::QueueContinuity, i, d, t->start_tolerance, prev.id};
                        return;
                    }
                }
            }
            t->state = TrajState::Queued;
            _traj_queue.push_back(std::move(t));
            _traj_snapshot_stale = true;
            in.accepted = true;
            return;
        }
        break;

    case TrajPolicy::Preempt:
    {
        const uint64_t new_id = t->id;
        TrajPtr old = std::move(_traj_running);
        if(!traj_start(t, why))
        {
            _traj_running = std::move(old);  // the running one goes on
            in.verdict = why;
            return;
        }
        if(old)
            traj_finish(std::move(old), TrajState::Preempted, {TrajReason::PreemptedBy, -1, 0.0, 0.0, new_id});
        for(auto& q : _traj_queue)
            traj_finish(std::move(q), TrajState::Cancelled, {TrajReason::DroppedByPreempt, -1, 0.0, 0.0, new_id});
        _traj_queue.clear();
        in.accepted = true;
        return;
    }
    }

    // nothing running: start now
    if(!traj_start(t, why))
    {
        in.verdict = why;
        return;
    }
    in.accepted = true;
}

void ZmqIO::traj_cancel(TrajInbox& in)
{
    in.cancelled = 0;

    if(_traj_running && (in.cancel_all || _traj_running->id == in.cancel_id))
    {
        traj_hold(*_traj_running);
        _robot->move();
        cmd_timeout = chrono::steady_clock::now() + 1s;
        traj_finish(std::move(_traj_running), TrajState::Cancelled, {TrajReason::CancelRequest});
        ++in.cancelled;
    }

    for(auto it = _traj_queue.begin(); it != _traj_queue.end();)
    {
        if(in.cancel_all || (*it)->id == in.cancel_id)
        {
            traj_finish(std::move(*it), TrajState::Cancelled, {TrajReason::CancelRequest});
            it = _traj_queue.erase(it);
            ++in.cancelled;
        }
        else
        {
            ++it;
        }
    }
}

/**
 * First waypoint, joint by joint, against the reference that is holding the joint (the
 * reference jump is what changes the commanded torque):
 * - the position reference zmq_io last set, if zmq_io commands the joint (it precedes the
 *   safety filter, so it does not lag behind the commands);
 * - else the reported position reference, if the reported stiffness is > 0;
 * - else the measured position.
 */
bool ZmqIO::traj_check_start(Trajectory& t, TrajEnd& why)
{
    for(int i = 0; i < t.N; ++i)
    {
        const int v = t.vidx[i];
        TrajStartRef kind;
        double ref;
        if(_ts_commanded[v])
        {
            kind = TrajStartRef::ZmqIoReference;
            ref = _ts_cmdref_min[v];
        }
        else if(_ts_stiff[v] > 0.0)
        {
            kind = TrajStartRef::ReportedReference;
            ref = _ts_posref_min[v];
        }
        else
        {
            kind = TrajStartRef::Measured;
            ref = _ts_q_min[v];
        }
        const double d = std::abs(t.pvesd(0, 5 * i) - ref);
        if(d > t.start_tolerance)
        {
            why = {TrajReason::StartTolerance, i, d, t.start_tolerance, 0, kind};
            return false;
        }
    }
    return true;
}

/**
 * Makes t the running trajectory if it passes the start check. On failure t is left as is.
 */
bool ZmqIO::traj_start(TrajPtr& t, TrajEnd& why)
{
    if(!traj_check_start(*t, why))
        return false;

    for(int i = 0; i < t->N; ++i)
    {
        t->joints[i] = _robot->getJoint(t->joint_names[i]);
        if(!t->joints[i])
        {
            why = {TrajReason::UnknownJoint, i, 0.0, 0.0, 0};
            return false;
        }
    }

    t->state = TrajState::Running;
    _traj_running = std::move(t);
    _traj_snapshot_stale = true;
    return true;
}

void ZmqIO::traj_start_next()
{
    while(!_traj_running && !_traj_queue.empty())
    {
        TrajPtr t = std::move(_traj_queue.front());
        _traj_queue.erase(_traj_queue.begin());
        _traj_snapshot_stale = true;

        TrajEnd why;
        if(!traj_start(t, why))
            traj_finish(std::move(t), TrajState::Rejected, why);
    }
}

/**
 * One tick of the running trajectory: command for the current time (zero-order hold or
 * linear), clamps, abort checks, recording, then the command (or a hold, on abort).
 */
void ZmqIO::traj_step()
{
    Trajectory& t = *_traj_running;

    const int64_t now = steady_ns();
    const int64_t period_ns = static_cast<int64_t>(_period_s * 1e9);
    if(!t.started)
    {
        t.started = true;
        t.start_ns = now;
        t.start_stamp = state_stamp_now();
    }
    else if(now - t.last_tick_ns > period_ns * 3 / 2)
    {
        ++t.overruns;
    }
    t.last_tick_ns = now;
    const double elapsed = (now - t.start_ns) * 1e-9;

    // zero-order-hold cursor, monotonic
    while(t.cursor + 1 < t.W && t.times(t.cursor + 1) <= elapsed)
        ++t.cursor;
    const int c = t.cursor;
    int c2 = c;
    double alpha = 0.0;
    if(t.linear && c + 1 < t.W)
    {
        const double t0 = t.times(c), t1 = t.times(c + 1);
        if(t1 > t0)
            alpha = std::min(std::max((elapsed - t0) / (t1 - t0), 0.0), 1.0);
        c2 = c + 1;
    }

    const auto vel = _robot->getJointVelocity();
    const auto eff = _robot->getJointEffort();
    const auto mvel = _robot->getMotorVelocity();
    const auto velref = _robot->getVelocityReferenceFeedback();
    const auto effref = _robot->getEffortReferenceFeedback();
    const auto stiff = _robot->getStiffness();
    const auto damp = _robot->getDamping();

    TrajEnd abort;
    for(int i = 0; i < t.N; ++i)
    {
        const int v = t.vidx[i];
        double* cmd = &t.cmd[5 * i];
        for(int k = 0; k < 5; ++k)
        {
            const double a = t.pvesd(c, 5 * i + k);
            cmd[k] = a + alpha * (t.pvesd(c2, 5 * i + k) - a);
        }
        cmd[0] = std::min(std::max(cmd[0], t.qmin[i]), t.qmax[i]);
        cmd[3] = std::max(cmd[3], 0.0);
        cmd[4] = std::max(cmd[4], 0.0);

        if(abort.reason != TrajReason::None)
            continue;
        if(_traj_vel_limit > 0.0 && std::abs(vel[v]) > _traj_vel_limit)
            abort = {TrajReason::VelocityLimit, i, std::abs(vel[v]), _traj_vel_limit, 0};
        else if(_traj_eff_limit > 0.0 && std::abs(eff[v]) > _traj_eff_limit)
            abort = {TrajReason::EffortLimit, i, std::abs(eff[v]), _traj_eff_limit, 0};
        else if(_traj_pos_err_limit > 0.0 && std::abs(_ts_q_min[v] - _ts_posref_min[v]) > _traj_pos_err_limit)
            abort = {TrajReason::TrackingError, i, std::abs(_ts_q_min[v] - _ts_posref_min[v]), _traj_pos_err_limit, 0};
    }

    if(t.rec.rows() > 0)
    {
        if(t.rec_rows < t.rec.rows())
        {
            double* row = &t.rec(t.rec_rows, 0);
            int k = 0;
            row[k++] = elapsed;
            for(int i = 0; i < t.N; ++i)
            {
                const int v = t.vidx[i];
                if(t.rec_groups & TRAJ_REC_JOINT)
                {
                    row[k++] = _ts_q_min[v];
                    row[k++] = vel[v];
                    row[k++] = eff[v];
                }
                if(t.rec_groups & TRAJ_REC_MOTOR)
                {
                    row[k++] = _ts_motor_q_min[v];
                    row[k++] = mvel[v];
                    row[k++] = _ts_motor_tau[v];
                }
                if(t.rec_groups & TRAJ_REC_FILTERED)
                {
                    row[k++] = _ts_posref_min[v];
                    row[k++] = velref[v];
                    row[k++] = effref[v];
                    row[k++] = stiff[v];
                    row[k++] = damp[v];
                }
                if(t.rec_groups & TRAJ_REC_COMMANDED)
                {
                    for(int q = 0; q < 5; ++q)
                        row[k++] = t.cmd[5 * i + q];
                }
                if(t.rec_groups & TRAJ_REC_TEMP)
                {
                    row[k++] = _ts_temp_motor[v];
                    row[k++] = _ts_temp_board[v];
                }
            }
            ++t.rec_rows;
        }
        else
        {
            t.truncated = true;
        }
    }

    if(abort.reason != TrajReason::None)
    {
        traj_hold(t);
    }
    else
    {
        for(int i = 0; i < t.N; ++i)
        {
            const double* cmd = &t.cmd[5 * i];
            auto& j = t.joints[i];
            j->setPositionReferenceMinimal(Eigen::Scalard(cmd[0]));
            j->setVelocityReference(Eigen::Scalard(cmd[1]));
            j->setEffortReference(Eigen::Scalard(cmd[2]));
            j->setStiffness(Eigen::Scalard(cmd[3]));
            j->setDamping(Eigen::Scalard(cmd[4]));
            j->setControlMode(static_cast<ControlMode::Type>(t.ctrl_modes[i]));
            _ts_commanded[t.vidx[i]] = 1;
        }
    }

    _robot->move();
    // keep the resources while the trajectory runs, and for 1 s after it ends
    cmd_timeout = chrono::steady_clock::now() + 1s;

    ++t.ticks;
    t.elapsed = elapsed;
    _traj_snapshot_stale = true;

    if(abort.reason != TrajReason::None)
    {
        jwarn("trajectory {} aborted after {} ticks: joint '{}' value {:.4f} over limit {:.4f}",
              t.id, t.ticks, t.joint_names[abort.joint], abort.value, abort.limit);
        traj_finish(std::move(_traj_running), TrajState::Aborted, abort);
    }
    else if(elapsed >= t.duration)
    {
        traj_finish(std::move(_traj_running), TrajState::Success);
    }
}

/**
 * Commands the trajectory's joints to hold their current position reference (zmq_io's own,
 * see traj_check_start for the joints it is not commanding), with zero velocity and effort
 * references and the current gains. Holding the reference instead of the measured position
 * makes no reference jump: under load the measured position differs from the reference, and
 * holding it would move the robot (and may be outside the joint limits). The effort reference
 * is zeroed, not kept: a kept one may contain non-static terms, and with zero stiffness it
 * would keep accelerating the joint.
 */
void ZmqIO::traj_hold(Trajectory& t)
{
    const auto stiff = _robot->getStiffness();
    const auto damp = _robot->getDamping();
    for(int i = 0; i < t.N; ++i)
    {
        auto& j = t.joints[i];
        if(!j)
            continue;
        const int v = t.vidx[i];
        const double pos = _ts_commanded[v] ? _ts_cmdref_min[v]
                         : _ts_stiff[v] > 0.0 ? _ts_posref_min[v]
                         : _ts_q_min[v];
        j->setPositionReferenceMinimal(Eigen::Scalard(pos));
        j->setVelocityReference(Eigen::Scalard(0.0));
        j->setEffortReference(Eigen::Scalard(0.0));
        j->setStiffness(Eigen::Scalard(stiff[v]));
        j->setDamping(Eigen::Scalard(damp[v]));
        j->setControlMode(static_cast<ControlMode::Type>(t.ctrl_modes[i]));
        _ts_commanded[v] = 1;
    }
}

void ZmqIO::traj_finish(TrajPtr t, TrajState state, TrajEnd end)
{
    t->state = state;
    t->end = end;
    _traj_ended.push_back(std::move(t));
    _traj_snapshot_stale = true;
}

/**
 * Ends the running trajectory (aborted) and the queued ones (cancelled), without commanding
 * the robot: used when the safety triggers or zmq_io stops, where resources are released.
 */
void ZmqIO::traj_end_all(TrajReason reason)
{
    if(_traj_running)
        traj_finish(std::move(_traj_running), TrajState::Aborted, {reason});
    for(auto& q : _traj_queue)
        traj_finish(std::move(q), TrajState::Cancelled, {reason});
    _traj_queue.clear();
}

/**
 * Like the outbox part of traj_sync, but waiting for the lock: used outside run(),
 * when the loop will not tick again soon (zmq_io stopping).
 */
void ZmqIO::traj_flush_ended_blocking()
{
    std::lock_guard<std::mutex> lk(_traj_mtx);
    for(auto& t : _traj_ended)
        _traj_outbox.push_back(std::move(t));
    _traj_ended.clear();
    _traj_snapshot.running_id = _traj_running ? _traj_running->id : 0;
    _traj_snapshot.running_elapsed = _traj_running ? _traj_running->elapsed : 0.0;
    _traj_snapshot.running_duration = _traj_running ? _traj_running->duration : 0.0;
    _traj_snapshot.running_ticks = _traj_running ? _traj_running->ticks : 0;
    _traj_snapshot.queue.clear();
    for(const auto& q : _traj_queue)
        _traj_snapshot.queue.push_back(q->id);
    _traj_snapshot_stale = false;
}

/**
 * While a trajectory runs, streamed commands are read and dropped, with a warning at most
 * once per second.
 */
void ZmqIO::drain_incoming_commands()
{
    zmq::message_t cmd;
    bool got = false;
    while(cmd_subscriber->recv(cmd, zmq::recv_flags::dontwait))
        got = true;
    if(!got)
        return;

    // the command stream restarts after the trajectory: reset its delay statistics then
    cmd_consecutive_steps = 0;

    const uint64_t now = monotonic_ns();
    if(now - _traj_warn_last_ns > 1'000'000'000ULL)
    {
        jwarn("ignoring streamed commands: trajectory {} is running", _traj_running->id);
        _traj_warn_last_ns = now;
    }
}
