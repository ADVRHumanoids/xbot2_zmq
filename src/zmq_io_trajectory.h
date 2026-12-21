#pragma once

#include <xbot2/robot_interface/robot_interface_xbot_rt.h>
#include <Eigen/Dense>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace XBot {

using RowMajorMatrixXd = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

using TrajJointPtr = decltype(std::declval<RobotInterfaceXBot2Rt&>().getJoint(std::declval<const std::string&>()));

/**
 * Lifecycle of a submitted trajectory. Queued and Running are owned by the plugin loop;
 * the others are final and the trajectory is handed back to the service thread.
 */
enum class TrajState { Queued, Running, Success, Aborted, Preempted, Cancelled, Rejected };

enum class TrajPolicy { Reject, Preempt, Queue };

/**
 * Why a trajectory ended or a request was refused by the loop. The loop only fills these
 * codes and numbers; the service thread turns them into text.
 */
enum class TrajReason {
    None,
    Busy,               // policy 'reject' while a trajectory is running or queued
    QueueFull,          // policy 'queue' with traj_max_queue trajectories already queued
    StartTolerance,     // first waypoint too far from the joint's start reference, see TrajStartRef
                        // (joint, value, limit, start_ref)
    QueueContinuity,    // first waypoint too far from the end of the previous trajectory (joint, value, limit, other_id)
    UnknownJoint,       // a joint could not be resolved by the robot interface (joint)
    PreemptedBy,        // replaced by a 'preempt' submission (other_id)
    DroppedByPreempt,   // queued trajectory dropped by a 'preempt' submission (other_id)
    CancelRequest,      // traj_cancel
    VelocityLimit,      // |measured velocity| > traj_velocity_limit (joint, value, limit)
    EffortLimit,        // |measured effort| > traj_effort_limit (joint, value, limit)
    TrackingError,      // |measured - filtered position reference| > traj_position_error_limit (joint, value, limit)
    SafetyTriggered,    // joint safety triggered
    PluginStopped,      // zmq_io stopped or aborted
};

/**
 * Recording column groups. Each recorded row is [time, joint_0 columns, joint_1 columns, ...];
 * the columns of one joint are the requested groups, in this order.
 */
enum TrajRecordGroup : uint32_t {
    TRAJ_REC_JOINT     = 1u << 0,  // measured joint-side position, velocity, effort
    TRAJ_REC_MOTOR     = 1u << 1,  // measured motor-side position, velocity, torque
    TRAJ_REC_FILTERED  = 1u << 2,  // references after the xbot2 safety filter: pos, vel, eff, stiffness, damping
    TRAJ_REC_COMMANDED = 1u << 3,  // what the trajectory commanded this tick: pos, vel, eff, stiffness, damping
    TRAJ_REC_TEMP      = 1u << 4,  // motor and board temperature
};

// What the start check compares a joint's first waypoint with.
enum class TrajStartRef : uint8_t {
    ZmqIoReference,     // zmq_io commands the joint: the position reference it last set (before the safety filter)
    ReportedReference,  // zmq_io does not command it, the reported stiffness is > 0: the reported position reference
    Measured,           // zmq_io does not command it, the reported stiffness is 0: the measured position
};

struct TrajEnd {
    TrajReason reason = TrajReason::None;
    int joint = -1;            // index into the trajectory's joints, -1 if not joint-specific
    double value = 0.0;
    double limit = 0.0;
    uint64_t other_id = 0;
    TrajStartRef start_ref = TrajStartRef::Measured; // StartTolerance: what the first waypoint was compared with
};

/**
 * A submitted trajectory with its recording. Built and allocated by the service thread;
 * the loop only reads the spec and writes the runtime fields and the recording rows.
 */
struct Trajectory {

    // --- specification ---
    uint64_t id = 0;
    int W = 0;                               // waypoints
    int N = 0;                               // joints
    bool linear = false;                     // linear interpolation, else zero-order hold
    std::vector<std::string> joint_names;
    std::vector<int> ctrl_modes;             // size N
    std::vector<int> vidx;                   // size N, index in the nv-sized state vectors
    std::vector<double> qmin, qmax;          // size N, position clamp (+-inf if disabled)
    double start_tolerance = 0.05;
    Eigen::VectorXd times;                   // size W, seconds from the start
    RowMajorMatrixXd pvesd;                  // W x 5N, per joint [pos, vel, eff, stiffness, damping]
    double duration = 0.0;
    uint32_t rec_groups = 0;
    int rec_cols_per_joint = 0;
    RowMajorMatrixXd rec;                    // capacity x (1 + rec_cols_per_joint * N); empty if not recording
    size_t rec_bytes = 0;                    // counted against the recording budget
    size_t spec_bytes = 0;                   // waypoints, counted while queued/running

    // --- runtime (written by the loop) ---
    std::vector<TrajJointPtr> joints;        // size N, resolved when the trajectory starts
    std::vector<double> cmd;                 // size 5N, command of the current tick
    TrajState state = TrajState::Queued;
    TrajEnd end;
    bool started = false;
    int cursor = 0;
    int64_t start_ns = 0;                    // xbot2 steady clock (follows sim time)
    int64_t last_tick_ns = 0;
    double start_stamp = -1.0;               // first tick, on the clock of the state messages
    double elapsed = 0.0;
    int ticks = 0;
    int rec_rows = 0;
    int overruns = 0;                        // ticks later than 1.5 periods after the previous one
    bool truncated = false;                  // recording buffer full before the end

    void release_spec()
    {
        times.resize(0);
        pvesd.resize(0, 0);
        joints.clear();
        joints.shrink_to_fit();
        cmd.clear();
        cmd.shrink_to_fit();
        spec_bytes = 0;
    }
};

using TrajPtr = std::unique_ptr<Trajectory>;

}
