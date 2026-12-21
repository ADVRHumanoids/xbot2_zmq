#include "zmq_io.h"
#include <xbot2/context/context.h>
#include <time.h>
#include <cstdint>
#include <atomic>
#include <chrono>

// The service thread blocks in recv() at most this long before re-checking
// whether it has to exit.
static constexpr int SERVICE_RECV_TIMEOUT_MS = 100;

uint64_t monotonic_ns() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts); // Use this specific clock to try to use the same time here and in C++, so at least on the same machine things should match
    return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL + ts.tv_nsec;
}

using namespace XBot;

DelayStatus ClientDelayStats::update(int64_t delay_ns, uint32_t seq) {
    // RT-safe: pure computation, no logging/I/O. Returns the anomalies for the caller to jwarn.
    DelayStatus w;
    bool had_prev = last_update_ns != 0;
    uint64_t now_ns = monotonic_ns();
    int64_t ipt_ns = last_update_ns == 0 ? 0 : static_cast<int64_t>(now_ns - last_update_ns);
    last_update_ns = now_ns;
    int packets_since_last = seq - last_seq;
    w.packets_since_last = packets_since_last;
    if (packets_since_last > 1)
        w.missed_packets = packets_since_last - 1;
    last_seq = seq;

    sum -= delays_ns[head];
    ipt_sum -= inter_packet_ns[head];
    delays_ns[head] = delay_ns;
    inter_packet_ns[head] = ipt_ns;
    sum += delay_ns;
    ipt_sum += ipt_ns;
    head = (head + 1) % WINDOW;
    if (count < WINDOW)
        ++count;

    avg_delay_ns = sum / static_cast<double>(count);
    avg_inter_packet_ns = ipt_sum / static_cast<double>(count);

    double var_delay = 0.0, var_ipt = 0.0;
    for (size_t i = 0; i < count; ++i)
    {
        double dd = delays_ns[i] - avg_delay_ns;
        var_delay += dd * dd;
        double di = inter_packet_ns[i] - avg_inter_packet_ns;
        var_ipt += di * di;
    }
    jitter_ns = std::sqrt(var_delay / static_cast<double>(count));
    inter_packet_jitter_ns = std::sqrt(var_ipt / static_cast<double>(count));

    double max_std_deviation = 5;
    if (std::abs(delay_ns - avg_delay_ns) > max_std_deviation * jitter_ns)
    {
        w.abnormal_delay = true;
        w.delay_ms = delay_ns * 1e-6;
        w.avg_delay_ms = avg_delay_ns * 1e-6;
        w.jitter_ms = jitter_ns * 1e-6;
    }
    if (had_prev && std::abs(ipt_ns - avg_inter_packet_ns) > max_std_deviation * inter_packet_jitter_ns)
    {
        w.abnormal_inter_packet = true;
        w.ipt_ms = ipt_ns * 1e-6;
        w.avg_ipt_ms = avg_inter_packet_ns * 1e-6;
        w.ipt_jitter_ms = inter_packet_jitter_ns * 1e-6;
    }
    return w;
}

void ClientDelayStats::reset(uint32_t initial_seq)
{   
    delays_ns.fill(0);
    inter_packet_ns.fill(0);
    head = 0;
    count = 0;
    sum = 0;
    ipt_sum = 0;
    avg_delay_ns = 0.0;
    jitter_ns = 0.0;
    avg_inter_packet_ns = 0.0;
    inter_packet_jitter_ns = 0.0;
    last_seq = initial_seq;
    last_update_ns = 0;
}


bool ZmqIO::on_initialize()
{
    std::string protocol = "ipc";
    getParam("~protocol", protocol);

    std::string stamp_clock = "system";
    getParam("~stamp_clock", stamp_clock);
    if (stamp_clock != "system" && stamp_clock != "steady")
    {
        jerror("Unknown stamp_clock '{}', expected 'system' or 'steady'", stamp_clock);
        return false;
    }
    _stamp_on_steady_clock = stamp_clock == "steady";

    std::string pub_bind_addr, cmd_sub_addr, service_bind_addr;

    if (protocol == "tcp")
    {
        int state_port = 5559, cmd_port = 5558, service_port = 5557;
        getParam("~tcp_state_port", state_port);
        getParam("~tcp_cmd_port", cmd_port);
        getParam("~tcp_service_port", service_port);
        pub_bind_addr = "tcp://*:" + std::to_string(state_port);
        cmd_sub_addr      = "tcp://*:" + std::to_string(cmd_port);
        service_bind_addr     = "tcp://*:" + std::to_string(service_port);
    }
    else if (protocol == "ipc")
    {
        std::string pub_path = "/tmp/xbot2_zmq_pub.ipc";
        std::string cmd_path = "/tmp/xbot2_zmq_cmd.ipc";
        std::string rep_path = "/tmp/xbot2_zmq_rep.ipc";
        getParam("~ipc_state_path", pub_path);
        getParam("~ipc_cmd_path", cmd_path);
        getParam("~ipc_service_path", rep_path);
        pub_bind_addr     = "ipc://" + pub_path;
        cmd_sub_addr      = "ipc://" + cmd_path;
        service_bind_addr = "ipc://" + rep_path;
    }
    else
    {
        jerror("Unknown protocol '{}', expected 'tcp' or 'ipc'", protocol);
        return false;
    }

    context = std::make_unique<zmq::context_t>(1);

    jinfo("Binding RAW PUB socket to {}", pub_bind_addr);
    raw_publisher = std::make_unique<zmq::socket_t>(*context, ZMQ_PUB);
    raw_publisher->bind(pub_bind_addr);

    jinfo("Binding CMD socket to {}", cmd_sub_addr);
    cmd_subscriber = std::make_unique<zmq::socket_t>(*context, ZMQ_SUB);
    cmd_subscriber->bind(cmd_sub_addr);
    cmd_subscriber->set(zmq::sockopt::subscribe, "");
    cmd_subscriber->set(zmq::sockopt::conflate, 1);

    jinfo("Binding REP socket to {}", service_bind_addr);
    req_resp_socket = std::make_unique<zmq::socket_t>(*context, ZMQ_REP);
    req_resp_socket->set(zmq::sockopt::rcvtimeo, SERVICE_RECV_TIMEOUT_MS);
    req_resp_socket->set(zmq::sockopt::linger, 0);
    req_resp_socket->bind(service_bind_addr);

    _safety_flag = Hal::JointSafety::get_shared_safety_flag();

    _urdf = _robot->getUrdfString();
    _srdf = _robot->getSrdfString();
    _joint_names = getStateJointNames();
    _imu_names.clear();
    for(auto [name, imu] : _robot->getImu())
        _imu_names.push_back(name);

    if(!traj_init())
        return false;

    // From here on req_resp_socket belongs to the service thread.
    _service_run = true;
    _service_thread = std::make_unique<XBot::thread>(&ZmqIO::service_loop, this);

    return true;
}

void ZmqIO::on_stop()
{
    // A trajectory must not outlive the plugin's control of the robot.
    traj_end_all(TrajReason::PluginStopped);
    traj_flush_ended_blocking();
    std::fill(_ts_commanded.begin(), _ts_commanded.end(), 0);
}

void ZmqIO::on_abort()
{
    traj_end_all(TrajReason::PluginStopped);
    traj_flush_ended_blocking();
    std::fill(_ts_commanded.begin(), _ts_commanded.end(), 0);
}

void ZmqIO::on_close()
{
    stop_service_thread();
}

ZmqIO::~ZmqIO()
{
    // The sockets and the context are destroyed after this body, so the
    // service thread is gone before its socket is.
    stop_service_thread();
}

void ZmqIO::stop_service_thread()
{
    _service_run = false;
    if(_service_thread)
    {
        _service_thread->join();
        _service_thread.reset();
    }
}

void ZmqIO::getJointPosition(Eigen::Ref<Eigen::VectorXd> out) const
{
    Eigen::VectorXd tmp_buffer;
    Eigen::VectorXd tmp_buffer2;

    int joints_num = getStateJointNum();

    _robot->getJointPosition(tmp_buffer);
    _robot->positionToMinimal(tmp_buffer, tmp_buffer2);
    tmp_buffer2 = tmp_buffer2.tail(joints_num); // Remove floating base joint if present
    out = tmp_buffer2;
}

void ZmqIO::getMotorPosition(Eigen::Ref<Eigen::VectorXd> out) const
{
    Eigen::VectorXd tmp_buffer;
    Eigen::VectorXd tmp_buffer2;

    int joints_num = getStateJointNum();

    _robot->getMotorPosition(tmp_buffer);
    _robot->positionToMinimal(tmp_buffer, tmp_buffer2);
    tmp_buffer2 = tmp_buffer2.tail(joints_num); // Remove floating base joint if present
    out = tmp_buffer2;
}

void ZmqIO::getJointPositionReference(Eigen::Ref<Eigen::VectorXd> out) const
{
    Eigen::VectorXd tmp_buffer;
    Eigen::VectorXd tmp_buffer2;

    int joints_num = getStateJointNum();

    _robot->getPositionReferenceFeedback(tmp_buffer);
    _robot->positionToMinimal(tmp_buffer, tmp_buffer2);
    tmp_buffer2 = tmp_buffer2.tail(joints_num); // Remove floating base joint if present
    out = tmp_buffer2;
}

int ZmqIO::getStateJointNum() const
{
    int joints_num = _robot->getJointNum();
    if(_robot->isFloatingBase())
        joints_num -= 1;
    return joints_num;
}

std::vector<std::string> ZmqIO::getStateJointNames() const
{
    std::vector<std::string> names = _robot->getJointNames();
    int joints_num = getStateJointNum();

    if(names.size() > static_cast<size_t>(joints_num))
        names.erase(names.begin(), names.end() - joints_num);

    return names;
}

/**
 * Current time on the clock of the state stamps (see build_state_msg_raw), in seconds.
 */
double ZmqIO::state_stamp_now() const
{
    const auto stamp_ns = _stamp_on_steady_clock
        ? chrono::steady_clock::now().time_since_epoch().count()
        : chrono::system_clock::now().time_since_epoch().count();
    return stamp_ns * 1e-9;
}

/**
 * Builds a raw state message string from the provided data. The output is structured as follows:
 * - All data is in 64-bit double precision for floating-point values and 32-bit integers for integer values.
 * - First integer is the sequence number (seq).
 * - Second double is the timestamp (stamp) in seconds on the XBot2 system clock (Unix
 *   time on a robot) or, with stamp_clock: steady, on its steady clock (monotonic, from
 *   an arbitrary origin). Both follow the simulation time when XBot2 runs on it.
 * - Next comes the number of IMUs (imus_num) as an integer.
 * - Next comes the number of joints (joints_num) as an integer.
 * - Then follows the joint states matrix (joints_state) serialized in row-major order, with dimensions (joints_num x 12).
 * - Finally, the IMU states matrix (imus_state) serialized in row-major order, with dimensions (imus_num x 10).
 * @param imu_names List of IMU names.
 * @param joints_state Matrix containing joint states.
 * @param joints_num Number of joints.
 * @param imus_state Matrix containing IMU states.
 * @return The serialized raw bytes message
 */
std::vector<uint8_t> ZmqIO::build_state_msg_raw(std::vector<std::string> imu_names,
                                    Eigen::Ref<Eigen::MatrixXd> joints_state,
                                    int joints_num,
                                    Eigen::Ref<Eigen::MatrixXd> imus_state)
{
    // ensure row-major for numpy compatibility
    Eigen::Matrix<DoubleType, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> joints_state_rm = joints_state;
    Eigen::Matrix<DoubleType, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> imus_state_rm = imus_state;

    IntType seq_val = static_cast<IntType>(seq++);
    DoubleType stamp = state_stamp_now();
    IntType imus_num = static_cast<IntType>(imu_names.size());
    IntType joints_num_val = static_cast<IntType>(joints_num);

    size_t total = sizeof(IntType) + sizeof(DoubleType) + sizeof(IntType) + sizeof(IntType)
                 + joints_state_rm.size() * sizeof(DoubleType)
                 + imus_state_rm.size() * sizeof(DoubleType);

    std::vector<uint8_t> out;
    out.reserve(total);

    auto append = [&](const void* data, size_t n) {
        const auto* p = reinterpret_cast<const uint8_t*>(data);
        out.insert(out.end(), p, p + n);
    };

    append(&seq_val,       sizeof(IntType));
    append(&stamp,         sizeof(DoubleType));
    append(&imus_num,      sizeof(IntType));
    append(&joints_num_val, sizeof(IntType));
    append(joints_state_rm.data(), joints_state_rm.size() * sizeof(DoubleType));
    append(imus_state_rm.data(),   imus_state_rm.size()   * sizeof(DoubleType));

    return out;
}

void ZmqIO::publish_state()
{
    _robot->sense(false);
    Eigen::VectorXd tmp_buffer;
    Eigen::VectorXd tmp_buffer2;

    int joints_num = getStateJointNum();
    Eigen::Matrix<DoubleType, Eigen::Dynamic, Eigen::Dynamic, Eigen::ColMajor> joints_state(joints_num, 12);
    getJointPosition(joints_state.col(0));
    getMotorPosition(joints_state.col(1));
    joints_state.col(2) = _robot->getJointVelocity().tail(joints_num);
    joints_state.col(3) = _robot->getMotorVelocity().tail(joints_num);
    joints_state.col(4) = _robot->getJointEffort().tail(joints_num);
    // _robot->getTemperatureMotor(joints_state.col(5));
    // _robot->getTemperatureBoard(joints_state.col(6));
    getJointPositionReference(joints_state.col(7));
    joints_state.col(8) = _robot->getVelocityReferenceFeedback().tail(joints_num);
    joints_state.col(9) = _robot->getEffortReferenceFeedback().tail(joints_num);
    joints_state.col(10) = _robot->getStiffness().tail(joints_num);
    joints_state.col(11) = _robot->getDamping().tail(joints_num);


    
    int imus_num = _robot->getImu().size();
    Eigen::Matrix<DoubleType, Eigen::Dynamic, Eigen::Dynamic, Eigen::ColMajor> imus_state(imus_num, 10);
    int i = 0;
    Eigen::Vector3d lin_acc, ang_vel;
    Eigen::Quaterniond quat;
    std::vector<std::string> imu_names;
    for(auto [name, imu] : _robot->getImu())
    {
        imu->getLinearAcceleration(lin_acc);
        imu->getAngularVelocity(ang_vel);
        imu->getOrientation(quat);
        imus_state.row(i).segment(0,3) = lin_acc;
        imus_state.row(i).segment(3,3) = ang_vel;
        imus_state.row(i).segment(6,4) = Eigen::Vector4d(quat.x(), quat.y(), quat.z(), quat.w());
        imu_names.push_back(name);
        i++;
    }

    std::vector<uint8_t> raw_msg = build_state_msg_raw(imu_names, joints_state, joints_num, imus_state);
    raw_publisher->send(zmq::buffer(raw_msg), zmq::send_flags::none);
    _last_state_publish_ns.store(monotonic_ns(), std::memory_order_relaxed); // consumed by the 'status' service (state freshness)
}

/**
 * Body of the service thread: serves the REP socket until stop_service_thread().
 * Every handler runs here, so YAML parsing and the blocking xbot2 calls
 * (getPluginState, JointSafety::enable_filter) never stall run().
 */
void ZmqIO::service_loop()
{
    XBot::this_thread::set_name("zmq_io_service");

    // Per-thread journal: the plugin's own journal belongs to the plugin thread.
    Journal& j = Context().journal();

    while(_service_run.load())
    {
        // frame 0: yaml request; further frames: binary payloads (e.g. traj_submit waypoints)
        Blobs frames;
        try
        {
            zmq::message_t first;
            // Empty result on SERVICE_RECV_TIMEOUT_MS, so _service_run is re-checked.
            if(!req_resp_socket->recv(first, zmq::recv_flags::none))
                continue;
            frames.push_back(std::move(first));
            // the frames of a multipart message arrive together
            while(req_resp_socket->get(zmq::sockopt::rcvmore))
            {
                zmq::message_t part;
                (void) req_resp_socket->recv(part, zmq::recv_flags::none);
                frames.push_back(std::move(part));
            }
        }
        catch(const zmq::error_t& e)
        {
            if(e.num() == ETERM)
                break;
            j.jerror("service socket recv failed: {}", e.what());
            continue;
        }

        Blobs out_blobs;
        const std::string resp_str = handle_request(frames, j, out_blobs);

        try
        {
            req_resp_socket->send(zmq::buffer(resp_str),
                                  out_blobs.empty() ? zmq::send_flags::none : zmq::send_flags::sndmore);
            for(size_t i = 0; i < out_blobs.size(); ++i)
            {
                req_resp_socket->send(out_blobs[i],
                                      i + 1 < out_blobs.size() ? zmq::send_flags::sndmore : zmq::send_flags::none);
            }
        }
        catch(const zmq::error_t& e)
        {
            j.jerror("service socket send failed: {}", e.what());
        }
    }
}

namespace {

/**
 * Reads the mandatory scalar field 'key' of a request into 'out'.
 * On failure sets resp["message"] and returns false.
 */
template <typename T>
bool read_field(const YAML::Node& req, const char* key, T& out, YAML::Node& resp)
{
    if(req[key] && req[key].IsScalar())
    {
        out = req[key].as<T>();
        return true;
    }
    resp["message"] = "missing or invalid '" + std::string(key) + "' field";
    return false;
}

}

/**
 * Parses a YAML request (frame 0), dispatches it on its mandatory 'type' field and
 * returns the YAML reply; binary reply frames, if any, go in out_blobs. Never throws:
 * any exception becomes a failure reply, so the REP socket always gets its reply.
 */
std::string ZmqIO::handle_request(const Blobs& frames, Journal& j, Blobs& out_blobs)
{
    using BlobHandler = void (ZmqIO::*)(const YAML::Node&, const Blobs&, YAML::Node&, Blobs&);
    static const std::map<std::string, BlobHandler> blob_handlers = {
        {"traj_submit", &ZmqIO::srv_traj_submit},
        {"traj_status", &ZmqIO::srv_traj_status},
        {"traj_fetch",  &ZmqIO::srv_traj_fetch},
        {"traj_cancel", &ZmqIO::srv_traj_cancel},
    };

    using Handler = void (ZmqIO::*)(const YAML::Node&, YAML::Node&);
    static const std::map<std::string, Handler> handlers = {
        {"urdf",                    &ZmqIO::srv_urdf},
        {"srdf",                    &ZmqIO::srv_srdf},
        {"joint_names",             &ZmqIO::srv_joint_names},
        {"imu_names",               &ZmqIO::srv_imu_names},
        {"set_filter_frequency_hz", &ZmqIO::srv_set_filter_frequency_hz},
        {"plugin_status",           &ZmqIO::srv_plugin_status},
        {"plugin_command",          &ZmqIO::srv_plugin_command},
        {"safety_restore",          &ZmqIO::srv_safety_restore},
        {"status",                  &ZmqIO::srv_status},
    };

    try
    {
        const YAML::Node req = YAML::Load(
            std::string(static_cast<const char*>(frames.at(0).data()), frames.at(0).size()));

        YAML::Node resp;
        resp["success"] = false;
        resp["message"] = "";

        std::string req_type;
        if(req["type"] && req["type"].IsScalar())
            req_type = req["type"].as<std::string>();

        if(req_type.empty())
        {
            j.jerror("missing 'type' field in request");
            resp["message"] = "missing 'type' field in request";
        }
        else if(auto it = handlers.find(req_type); it != handlers.end())
        {
            (this->*(it->second))(req, resp);
        }
        else if(auto bit = blob_handlers.find(req_type); bit != blob_handlers.end())
        {
            Blobs in_blobs;
            for(size_t i = 1; i < frames.size(); ++i)
                in_blobs.emplace_back(frames[i].data(), frames[i].size());
            (this->*(bit->second))(req, in_blobs, resp, out_blobs);
        }
        else
        {
            j.jerror("unknown request type: {}", req_type);
            resp["message"] = "unknown request type: " + req_type;
        }

        return YAML::Dump(resp);
    }
    catch(const std::exception& e)
    {
        j.jerror("exception while handling request: {}", e.what());
        out_blobs.clear();
        YAML::Node err;
        err["success"] = false;
        err["message"] = std::string("exception while handling request: ") + e.what();
        return YAML::Dump(err);
    }
}

void ZmqIO::srv_urdf(const YAML::Node&, YAML::Node& resp)
{
    resp["success"] = true;
    resp["data"] = _urdf;
}

void ZmqIO::srv_srdf(const YAML::Node&, YAML::Node& resp)
{
    resp["success"] = true;
    resp["data"] = _srdf;
}

void ZmqIO::srv_joint_names(const YAML::Node&, YAML::Node& resp)
{
    resp["success"] = true;
    resp["data"] = _joint_names;
}

void ZmqIO::srv_imu_names(const YAML::Node&, YAML::Node& resp)
{
    resp["success"] = true;
    resp["data"] = _imu_names;
}

void ZmqIO::srv_set_filter_frequency_hz(const YAML::Node& req, YAML::Node& resp)
{
    bool enabled = false;
    double cutoff_hz = 0.0;
    if(!read_field(req, "enabled", enabled, resp) ||
       !read_field(req, "cutoff_hz", cutoff_hz, resp))
        return;
    resp["success"] = Hal::JointSafety::enable_filter(enabled, cutoff_hz);
}

void ZmqIO::srv_plugin_status(const YAML::Node& req, YAML::Node& resp)
{
    std::string plugin_name;
    if(!read_field(req, "plugin", plugin_name, resp))
        return;
    Runnable::State plugin_state;
    const bool status_ok = getPluginState(plugin_name, plugin_state);
    resp["success"] = status_ok;
    if(status_ok)
        resp["data"]["state"] = Runnable::StateAsString(plugin_state);
    else
        resp["message"] = "failed to read plugin state for '" + plugin_name + "'";
}

void ZmqIO::srv_plugin_command(const YAML::Node& req, YAML::Node& resp)
{
    // NEUTERED: a ZMQ client must not have authority to start/stop/abort RT plugins.
    // The request parsing is kept and the original dispatch is left commented out for
    // reference; the handler performs no action and always reports failure.
    std::string plugin_name;
    std::string command_name;
    if(!read_field(req, "plugin", plugin_name, resp) ||
       !read_field(req, "command", command_name, resp))
        return;
    // Runnable::Command command;
    // if(command_name == "start")      command = Runnable::Command::Start;
    // else if(command_name == "stop")  command = Runnable::Command::Stop;
    // else if(command_name == "abort") command = Runnable::Command::Abort;
    // else { invalid command }
    // const bool command_ok = sendCommand(plugin_name, command);
    resp["success"] = false;
    resp["message"] = "plugin_command is not permitted from the ZMQ client";
}

void ZmqIO::srv_safety_restore(const YAML::Node&, YAML::Node& resp)
{
    // NEUTERED: a ZMQ client must not have authority to clear a latched joint-safety
    // trigger; that must be an explicit, local operator action. Handler kept for reference
    // with the actual restore commented out.
    // const bool restore_ok = Hal::JointSafety::restore();
    resp["success"] = false;
    resp["message"] = "safety_restore is not permitted from the ZMQ client";
}

void ZmqIO::srv_status(const YAML::Node&, YAML::Node& resp)
{
    // Single liveness + safety report. Folds in what the removed 'safety_status' service
    // returned. Every field here has a consumer in the adarl adapters (safety_triggered,
    // zmq_io_state{,_ok}, state_last_publish_age_s) plus the safety detail
    // (safety_enabled / filter_enabled / filter_cutoff_hz).
    // The publish stamp is read before now_ns, so the age is never negative.
    const uint64_t last_publish_ns = _last_state_publish_ns.load(std::memory_order_relaxed);
    const uint64_t now_ns = monotonic_ns();
    auto safety_status = Hal::JointSafety::status();
    Runnable::State plugin_state;
    const bool plugin_state_ok = getPluginState("zmq_io", plugin_state);
    resp["success"] = true;
    resp["data"]["zmq_io_state_ok"] = plugin_state_ok;
    resp["data"]["zmq_io_state"] = plugin_state_ok ? Runnable::StateAsString(plugin_state) : std::string();
    resp["data"]["safety_enabled"] = safety_status.safety_enabled;
    resp["data"]["filter_enabled"] = safety_status.filter_enabled;
    resp["data"]["filter_cutoff_hz"] = safety_status.cutoff_hz;
    resp["data"]["safety_triggered"] = _safety_flag && _safety_flag->load(std::memory_order_relaxed);
    resp["data"]["state_last_publish_age_s"] = last_publish_ns > 0
        ? static_cast<double>(now_ns - last_publish_ns) * 1e-9 : -1.0;
}

void ZmqIO::readToMat(const std::string& data_str, Eigen::Ref<Eigen::MatrixXd> out, 
                      int rows, int cols)
{
    if(data_str.size() != rows * cols * sizeof(DoubleType)) 
    {
        jerror("invalid data_str size: expected {}, got {}", 
                rows * cols * sizeof(DoubleType), 
                data_str.size());
        throw std::runtime_error("invalid data_str size in readToMat:"+
                std::to_string(rows * cols * sizeof(DoubleType))+
                " vs "+std::to_string(data_str.size()));
    }
    Eigen::Map<const Eigen::Matrix<DoubleType, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>> data_map(
        reinterpret_cast<const DoubleType*>(data_str.data()), rows, cols);
    out = data_map;
}

void ZmqIO::readToMat(const std::string& data_str, Eigen::Ref<Eigen::MatrixXi> out, 
                      int rows, int cols)
{
    if(data_str.size() != rows * cols * sizeof(IntType)) 
    {
        jerror("invalid data_str size: expected {}, got {}", 
                rows * cols * sizeof(IntType), 
                data_str.size());
        throw std::runtime_error("invalid data_str size in readToMat:"+
                std::to_string(rows * cols * sizeof(IntType))+
                " vs "+std::to_string(data_str.size()));
    }
    if(out.rows() != rows || out.cols() != cols) 
    {
        jerror("output matrix has invalid size: expected {}x{}, got {}x{}", 
                rows, cols, out.rows(), out.cols());
        throw std::runtime_error("invalid output matrix size in readToMat:"+
                std::to_string(rows)+"x"+std::to_string(cols)+
                " vs "+std::to_string(out.rows())+"x"+std::to_string(out.cols()));
    }
    // std::cout<<"data_str = "<<data_str<<std::endl;
    Eigen::Map<const Eigen::Matrix<IntType, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>> data_map(
        reinterpret_cast<const IntType*>(data_str.data()), rows, cols);
    // std::cout<<"data_map = "<<data_map<<std::endl;
    out = data_map;
}

void ZmqIO::readToMat(const DoubleType* data, size_t byte_size, Eigen::Ref<Eigen::MatrixXd> out,
                      int rows, int cols)
{
    size_t expected = rows * cols * sizeof(DoubleType);
    if(byte_size != expected)
    {
        jerror("invalid data size: expected {}, got {}", expected, byte_size);
        throw std::runtime_error("invalid data size in readToMat: " +
                std::to_string(expected) + " vs " + std::to_string(byte_size));
    }
    Eigen::Map<const Eigen::Matrix<DoubleType, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>> data_map(
        data, rows, cols);
    out = data_map;
}

void ZmqIO::readToMat(const IntType* data, size_t byte_size, Eigen::Ref<Eigen::MatrixXi> out,
                      int rows, int cols)
{
    size_t expected = rows * cols * sizeof(IntType);
    if(byte_size != expected)
    {
        jerror("invalid data size: expected {}, got {}", expected, byte_size);
        throw std::runtime_error("invalid data size in readToMat: " +
                std::to_string(expected) + " vs " + std::to_string(byte_size));
    }
    Eigen::Map<const Eigen::Matrix<IntType, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>> data_map(
        data, rows, cols);
    out = data_map;
}

/**
 * Receives a command message in the raw bytes format, parses it, and applies the commands to the robot's joints. The expected command message format is as follows:
 * - A message sequence number (seq) as a 32-bit integer.                               1 x uint32
 * - A timestamp (stamp_ns) as a 64-bit unsigned integer.                               1 x uint64
 * - The number of commanded joints (joints_num) as a 32-bit integer.                   1 x uint32
 * - Client session ID                                                                  1 x uint64
 * - Then we have a list of the id of the commanded joints, as integers (joint_ids).    joints_num x int32
 * - Then we have a matrix of position, velocity, effort, stiffness and damping
 *   references (joints_pvesd), as doubles, in row-major order.                         joints_num x 5 x float64
 * - Then we have a matrix of control modes (joints_ctrl), in row-major order.          joints_num x int32
 */
void ZmqIO::recv_cmd_v3()
{
    // currently not used
    zmq::message_t cmd;

    bool safety_triggered = _safety_flag && _safety_flag->load(std::memory_order_relaxed);

    if (cmd_subscriber->recv(cmd, zmq::recv_flags::dontwait))
    {
        if(safety_triggered)
        {
            jerror("joint safety is triggered, ignoring command");
        }
        else
        {
            try
            {
                size_t header_size = sizeof(uint32_t) + sizeof(uint64_t) + sizeof(uint32_t) + sizeof(uint64_t);
                if (cmd.size() < header_size)
                {
                    jerror("invalid command size: expected at least {}, got {}, SKIPPING COMMAND.", header_size, cmd.size());
                    return;
                }
                const char* ptr = static_cast<const char*>(cmd.data());
                uint32_t seq               = *reinterpret_cast<const uint32_t*>(ptr);
                uint64_t stamp_ns          = *reinterpret_cast<const uint64_t*>(ptr + sizeof(uint32_t));
                uint32_t cmd_joints_num    = *reinterpret_cast<const uint32_t*>(ptr + sizeof(uint32_t) + sizeof(uint64_t));
                uint64_t client_session_id = *reinterpret_cast<const uint64_t*>(ptr + sizeof(uint32_t) + sizeof(uint64_t) + sizeof(uint32_t));

                uint64_t now_ns = monotonic_ns();
                if(cmd_consecutive_steps > 0)
                {
                    // Command-stream quality diagnostics (transport delay, rate jitter, packet loss).
                    // Not used for control; logged via the RT-safe jwarn only on an anomaly.
                    DelayStatus w = _client_delay_stats[client_session_id].update(
                        static_cast<int64_t>((now_ns - stamp_ns)), seq);
                    if(w.missed_packets > 0)
                        jwarn("missed {} command packet(s) from client", w.missed_packets);
                    if(w.abnormal_delay)
                        jwarn("abnormal client delay: {:.3f} ms (avg {:.3f}, jitter {:.3f}, pkgs since last {})",
                            w.delay_ms, w.avg_delay_ms, w.jitter_ms, w.packets_since_last);
                    if(w.abnormal_inter_packet)
                        jwarn("abnormal inter-packet time: {:.3f} ms (avg {:.3f}, jitter {:.3f})",
                            w.ipt_ms, w.avg_ipt_ms, w.ipt_jitter_ms);
                }
                else
                    _client_delay_stats[client_session_id].reset(seq);

                size_t joint_ids_size    = cmd_joints_num * sizeof(int32_t);
                size_t joints_pvesd_size = cmd_joints_num * 5 * sizeof(DoubleType);
                size_t joints_ctrl_size  = cmd_joints_num * sizeof(int32_t);
                size_t expected_size     = header_size + joint_ids_size + joints_pvesd_size + joints_ctrl_size;
                if(cmd.size() != expected_size)
                {
                    jerror("invalid command size: expected {}, got {}, SKIPPING COMMAND.", expected_size, cmd.size());
                    return;
                }

                // jinfo("Received command seq: {}, stamp: {}, joints_num: {}", seq, stamp, cmd_joints_num);

                std::vector<std::string> joint_names(cmd_joints_num);
                const int32_t* joint_ids = reinterpret_cast<const int32_t*>(ptr + header_size);
                std::vector<std::string> all_joint_names = getStateJointNames();
                for(int i = 0; i < cmd_joints_num; ++i)
                {
                    int32_t idx = joint_ids[i];
                    if(idx < 0 || idx >= all_joint_names.size())
                    {
                        jerror("invalid joint id {} at index {}, joints_number: {}, SKIPPING COMMAND.", idx, i, all_joint_names.size());
                        return;
                    }
                    joint_names[i] = all_joint_names.at(idx);
                }

                const DoubleType* pvesd_raw = reinterpret_cast<const DoubleType*>(ptr + header_size + joint_ids_size);
                Eigen::Matrix<DoubleType, Eigen::Dynamic, Eigen::Dynamic> joints_pvesd(cmd_joints_num, 5);
                readToMat(pvesd_raw, joints_pvesd_size, joints_pvesd, cmd_joints_num, 5);

                const IntType* ctrl_raw = reinterpret_cast<const IntType*>(ptr + header_size + joint_ids_size + joints_pvesd_size);
                Eigen::Matrix<IntType, Eigen::Dynamic, Eigen::Dynamic> joints_ctrl(cmd_joints_num, 1);
                readToMat(ctrl_raw, joints_ctrl_size, joints_ctrl, cmd_joints_num, 1);

                for (int i = 0; i < joint_names.size(); ++i)
                {
                    const std::string& joint_name = joint_names[i];
                    auto j = _robot->getJoint(joint_name);

                    if(!j)
                    {
                        jerror("unknown joint '{}'", joint_name);
                        continue;
                    }
                    auto joint_cmd_vec   = joints_pvesd.row(i);
                    auto joints_ctrl_vec = joints_ctrl.row(i);
                    // std::cout << "Joint '" << joint_name << "' cmd: " << joint_cmd_vec.transpose() << " ctrl: " << joints_ctrl_vec.transpose() << std::endl;
                    j->setPositionReferenceMinimal(Eigen::Scalard(joint_cmd_vec[0]));
                    j->setVelocityReference(Eigen::Scalard(joint_cmd_vec[1]));
                    j->setEffortReference(Eigen::Scalard(joint_cmd_vec[2]));
                    j->setStiffness(Eigen::Scalard(joint_cmd_vec[3]));
                    j->setDamping(Eigen::Scalard(joint_cmd_vec[4]));
                    j->setControlMode(static_cast<ControlMode::Type>(joints_ctrl_vec[0]));
                    _ts_commanded[_nv_offset + joint_ids[i]] = 1;
                }

                cmd_timeout = chrono::steady_clock::now() + 1s;
                cmd_consecutive_steps++;

                _robot->move();
            }
            catch(const std::exception& e)
            {
                jerror("exception while processing command, SKIPPING: {}", e.what());
            }
        }
    }

    // if no command received for 1s, release all control mode
    if( safety_triggered || 
        (cmd_timeout.time_since_epoch().count() != 0 && 
        chrono::steady_clock::now() > cmd_timeout)) 
    {
        jinfo("Releasing resources, safety_triggered: {}, cmd_timeout: {}, now: {}", safety_triggered, cmd_timeout.time_since_epoch().count(), chrono::steady_clock::now().time_since_epoch().count());
        _robot->releaseResources();
        cmd_timeout = decltype(cmd_timeout)();
        cmd_consecutive_steps = 0;
        std::fill(_ts_commanded.begin(), _ts_commanded.end(), 0);
    }

}



void ZmqIO::run()
{
    // A running trajectory owns the robot: streamed commands are ignored meanwhile.
    if(!traj_tick())
        recv_cmd_v3();

    publish_state();

    // Requests are served by _service_thread (service_loop).
}



XBOT2_REGISTER_PLUGIN(ZmqIO, zmq_io)
