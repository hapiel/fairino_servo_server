#define _USE_MATH_DEFINES
#define ENABLE_LED

#include <robot.h>
#include <robot_types.h>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <csignal>
#include <mutex>
#include <thread>

#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <timeapi.h>

#pragma comment(lib, "ws2_32.lib")
#pragma comment(lib, "winmm.lib")

// ============================================================
//  Constants
// ============================================================

static constexpr const char* ROBOT_IP = "192.168.58.2";
static constexpr int         ROBOT_PORT_RPC = 0;       // default, handled by SDK
static constexpr int         ROBOT_PORT_TELEM = 8083;
static constexpr const char* OSC_OUT_IP = "127.0.0.1";
static constexpr int         OSC_OUT_PORT = 8000;
static constexpr int         OSC_IN_PORT = 9000;

static constexpr double CMD_T = 0.006;          // ~167 Hz servo period (s)
static constexpr double BUSY_WAIT_GUARD = 0.0002; // busy-wait last 0.2 ms

// Speed limits (deg/s)
static constexpr double MAX_SPEED_J123 = 149.0;
static constexpr double MAX_SPEED_J456 = 179.0;
// Hard acceleration limit (deg/s^2) - robot will never exceed this
static constexpr double MAX_ACCEL = 4000.0;
// Per-tick velocity delta at max accel
static constexpr double MAX_DVEL_TICK = MAX_ACCEL * CMD_T;

// Error move speed (deg/s)
static constexpr double ERROR_SPEED = 10.0;

// Thresholds
static constexpr double ERROR_DIST_THRESH = 20.0;  // deg - triggers error move
static constexpr double ERROR_CLEAR_THRESH = 1.0;  // deg - exits error move

// After this many seconds without a packet, velocity decelerates to zero
static constexpr double DROPOUT_TIMEOUT = 1.550;   // seconds
// Deceleration rate applied during dropout (deg/s^2)
static constexpr double DROPOUT_DECEL = 200.0;     // deg/s^2

// ---- PID control tuning ---------------------------------------------------
// P: proportional to position error — drives fast initial response.
// I: integrates residual error over time — eliminates steady-state offset
//    and the slow 20-second tail you'd get from P alone.
// D: derivative of position error — damps overshoot, acts as a smart filter
//    that replaces the crude velocity deadband.
// I_MAX: anti-windup clamp — prevents the integrator from saturating when the
//    robot is blocked or at a joint limit for a long time.
static constexpr double PID_P = 17.0;   // deg/s per deg of error
static constexpr double PID_I = 0.0;   // deg/s per (deg * s) accumulated
static constexpr double PID_D = 0.0;   // deg/s per (deg/s) error rate
static constexpr double PID_I_MAX = 20.0;  // anti-windup clamp (deg*s)

// Joint position limits (degrees)
static constexpr double JOINT_MIN[6] = { -174.9, -264.9, -159.9, -264.9, -174.9, -359.9 };
static constexpr double JOINT_MAX[6] = { 174.9,   84.9,  159.9,   84.9,  174.9,  359.9 };

// ============================================================
//  State
// ============================================================

enum class ServoState { IDLE, RUNNING, ERROR_MOVE };

static const char* servo_state_name(ServoState s) {
    switch (s) {
    case ServoState::IDLE:       return "IDLE";
    case ServoState::RUNNING:    return "RUNNING";
    case ServoState::ERROR_MOVE: return "ERROR_MOVE";
    }
    return "UNKNOWN";
}

struct SharedState {
    // --- OSC Listener writes, Servo Loop reads ---
    std::mutex   osc_mutex;
    double       osc_target[6] = {};
    double       osc_received_time = -1.0;  // <0 means never received

    // --- Command flags (atomic) ---
    std::atomic<bool> servo_enable_requested{ false };
    std::atomic<bool> servo_disable_requested{ false };
    std::atomic<bool> drag_enable_requested{ false };
    std::atomic<bool> drag_disable_requested{ false };
    std::atomic<bool> robot_enable_requested{ false };
    std::atomic<bool> robot_disable_requested{ false };
    std::atomic<bool> stop_motion_requested{ false };
    std::atomic<bool> reset_error_requested{ false };

    // --- Telemetry thread writes, Servo Loop reads ---
    std::mutex   telem_mutex;
    double       actual_joint_pos[6] = {};
    bool         actual_pos_valid = false;
    std::atomic<int> robot_mode{ 0 };

    // --- Servo Loop writes ---
    std::atomic<ServoState> servo_state{ ServoState::IDLE };
    std::atomic<bool>       in_drag{ false };
    std::atomic<ServoState> pre_drag_state{ ServoState::IDLE };

    // --- Drag detection ---
    std::atomic<bool> drag_enter_detected{ false };  // telemetry -> servo loop
    std::atomic<bool> drag_exit_detected{ false };   // telemetry -> servo loop

    // --- Runtime-tunable PID params (atomic, set via OSC /servo/tune) ---
    std::atomic<double> pid_p{ PID_P };
    std::atomic<double> pid_i{ PID_I };
    std::atomic<double> pid_d{ PID_D };
};

static SharedState g_state;
static std::atomic<bool> g_running{ true };

// ============================================================
//  Global robot instance (shared across threads via pointer)
// ============================================================
static FRRobot* g_robot = nullptr;

// ============================================================
//  High-resolution time (seconds)
// ============================================================

static double now_sec() {
    LARGE_INTEGER freq, count;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&count);
    return (double)count.QuadPart / (double)freq.QuadPart;
}

// ============================================================
//  Precise sleep (waitable timer + busy-wait tail)
// ============================================================

static void precise_sleep(double seconds) {
    if (seconds <= 0.0) return;
    double sleep_until = now_sec() + seconds;
    double sleep_duration = seconds - BUSY_WAIT_GUARD;
    if (sleep_duration > 0.0) {
        HANDLE timer = CreateWaitableTimer(NULL, TRUE, NULL);
        if (timer != NULL) {
            LARGE_INTEGER li;
            li.QuadPart = -(LONGLONG)(sleep_duration * 1e7);
            SetWaitableTimer(timer, &li, 0, NULL, NULL, FALSE);
            WaitForSingleObject(timer, INFINITE);
            CloseHandle(timer);
        }
    }
    while (now_sec() < sleep_until) { /* spin */ }
}

// ============================================================
//  OSC helpers
// ============================================================

static SOCKET g_osc_out_sock = INVALID_SOCKET;
static SOCKET g_osc_in_sock = INVALID_SOCKET;
static struct sockaddr_in g_osc_out_addr;

static int osc_pad(int len) { return (len + 3) & ~3; }

static void write_u32(char* buf, uint32_t val) {
    val = htonl(val);
    memcpy(buf, &val, 4);
}

static int osc_write_float(char* buf, int pos, float val) {
    uint32_t raw;
    memcpy(&raw, &val, 4);
    write_u32(buf + pos, raw);
    return pos + 4;
}

static int osc_write_int32(char* buf, int pos, int32_t val) {
    write_u32(buf + pos, (uint32_t)val);
    return pos + 4;
}

static int osc_write_header(char* buf, const char* address, const char* typetag) {
    int pos = 0;
    int alen = (int)strlen(address) + 1;
    memcpy(buf + pos, address, alen);
    pos += osc_pad(alen);

    int tlen = (int)strlen(typetag) + 1;
    memcpy(buf + pos, typetag, tlen);
    pos += osc_pad(tlen);
    return pos;
}

static void osc_send(const char* buf, int len) {
    sendto(g_osc_out_sock, buf, len, 0,
        (struct sockaddr*)&g_osc_out_addr, sizeof(g_osc_out_addr));
}

static void osc_send_float(const char* address, float value) {
    char buf[128] = {};
    int pos = osc_write_header(buf, address, ",f");
    pos = osc_write_float(buf, pos, value);
    osc_send(buf, pos);
}

static void osc_send_6f(const char* address, const double vals[6]) {
    char buf[256] = {};
    int pos = osc_write_header(buf, address, ",ffffff");
    for (int i = 0; i < 6; i++)
        pos = osc_write_float(buf, pos, (float)vals[i]);
    osc_send(buf, pos);
}

static void osc_send_3i(const char* address, int32_t a, int32_t b, int32_t c) {
    char buf[128] = {};
    int pos = osc_write_header(buf, address, ",iii");
    pos = osc_write_int32(buf, pos, a);
    pos = osc_write_int32(buf, pos, b);
    pos = osc_write_int32(buf, pos, c);
    osc_send(buf, pos);
}

static void osc_send_int32(const char* address, int32_t val) {
    char buf[128] = {};
    int pos = osc_write_header(buf, address, ",i");
    pos = osc_write_int32(buf, pos, val);
    osc_send(buf, pos);
}

static void osc_send_string(const char* address, const char* str) {
    char buf[256] = {};
    int pos = osc_write_header(buf, address, ",s");
    int slen = (int)strlen(str) + 1;
    memcpy(buf + pos, str, slen);
    pos += osc_pad(slen);
    osc_send(buf, pos);
}

// ============================================================
//  LED helper
// ============================================================

static void set_led(bool r, bool g, bool b) {
#ifdef ENABLE_LED
    if (g_robot) {
        errno_t ret = g_robot->SetUserLEDColor(r, g, b);
        if (ret != 0)
            printf("[WARN] SetUserLEDColor(%d,%d,%d) returned %d\n",
                (int)r, (int)g, (int)b, ret);
    }
#endif
}

static void led_idle() { set_led(false, true, false); }
static void led_running() { set_led(false, false, true); }
static void led_error_move() { set_led(true, false, false); }
static void led_shutdown() { set_led(false, true, false); }

// ============================================================
//  Signal handler
// ============================================================

static void handle_sigint(int) {
    g_running = false;
}

// ============================================================
//  SDK callback (required, can be empty)
// ============================================================

void UDPFrameCallBack(int, int, int, int, std::string) {}

// ============================================================
//  OSC Listener Thread
// ============================================================

static float read_be_float(const char* buf, int pos) {
    uint32_t raw;
    memcpy(&raw, buf + pos, 4);
    raw = ntohl(raw);
    float val;
    memcpy(&val, &raw, 4);
    return val;
}

static void osc_listener_thread() {
    char buf[512];
    struct sockaddr_in sender;
    int sender_len = sizeof(sender);

    u_long mode = 1;
    ioctlsocket(g_osc_in_sock, FIONBIO, &mode);

    while (g_running) {
        int len = recvfrom(g_osc_in_sock, buf, sizeof(buf) - 1, 0,
            (struct sockaddr*)&sender, &sender_len);
        if (len <= 0) {
            Sleep(1);
            continue;
        }
        buf[len] = 0;

        const char* address = buf;
        int addr_padded = osc_pad((int)strlen(address) + 1);
        if (addr_padded >= len) continue;

        const char* typetag = buf + addr_padded;
        int tag_padded = osc_pad((int)strlen(typetag) + 1);
        int data_start = addr_padded + tag_padded;

        if (strcmp(address, "/servo/joints") == 0) {
            // Expect 6 floats: ,ffffff
            if (len < data_start + 24) continue;
            float targets[6];
            for (int i = 0; i < 6; i++)
                targets[i] = read_be_float(buf, data_start + i * 4);

            double t = now_sec();
            std::unique_lock<std::mutex> lock(g_state.osc_mutex, std::try_to_lock);
            if (lock.owns_lock()) {
                for (int i = 0; i < 6; i++)
                    g_state.osc_target[i] = (double)targets[i];
                g_state.osc_received_time = t;
            }
        }
        else if (strcmp(address, "/servo/enable") == 0) {
            g_state.servo_enable_requested = true;
        }
        else if (strcmp(address, "/servo/disable") == 0) {
            g_state.servo_disable_requested = true;
        }
        else if (strcmp(address, "/drag/enable") == 0) {
            g_state.drag_enable_requested = true;
        }
        else if (strcmp(address, "/drag/disable") == 0) {
            g_state.drag_disable_requested = true;
        }
        else if (strcmp(address, "/robot/enable") == 0) {
            g_state.robot_enable_requested = true;
        }
        else if (strcmp(address, "/robot/disable") == 0) {
            g_state.robot_disable_requested = true;
        }
        else if (strcmp(address, "/robot/stop") == 0) {
            g_state.stop_motion_requested = true;
        }
        else if (strcmp(address, "/robot/reset_errors") == 0) {
            g_state.reset_error_requested = true;
        }
        else if (strcmp(address, "/servo/tune") == 0) {
            // Expect 3 floats: pid_p, pid_i, pid_d
            if (len < data_start + 12) continue;
            float p = read_be_float(buf, data_start + 0);
            float i = read_be_float(buf, data_start + 4);
            float d = read_be_float(buf, data_start + 8);
            g_state.pid_p = (double)p;
            g_state.pid_i = (double)i;
            g_state.pid_d = (double)d;
            printf("[TUNE] pid_p=%.3f  pid_i=%.3f  pid_d=%.3f\n",
                (double)p, (double)i, (double)d);
            // Echo back so the sender can confirm
            char echo[256] = {};
            int pos = osc_write_header(echo, "/servo/tune", ",fff");
            pos = osc_write_float(echo, pos, p);
            pos = osc_write_float(echo, pos, i);
            pos = osc_write_float(echo, pos, d);
            osc_send(echo, pos);
        }
    }
}

// ============================================================
//  Telemetry Thread
// ============================================================

static void telemetry_thread() {
    bool was_in_drag = false;

    while (g_running) {
        SOCKET sock = socket(AF_INET, SOCK_STREAM, 0);
        struct sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(ROBOT_PORT_TELEM);
        inet_pton(AF_INET, ROBOT_IP, &addr.sin_addr);

        if (connect(sock, (struct sockaddr*)&addr, sizeof(addr)) != 0) {
            printf("[TELEM] Failed to connect to port %d, retrying...\n", ROBOT_PORT_TELEM);
            closesocket(sock);
            Sleep(500);
            continue;
        }
        printf("[TELEM] Connected to high-speed stream (port %d)\n", ROBOT_PORT_TELEM);

        DWORD timeout_ms = 500;
        setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO,
            (const char*)&timeout_ms, sizeof(timeout_ms));

        std::vector<uint8_t> buffer;
        buffer.reserve(4096);
        uint8_t chunk[2048];

        while (g_running) {
            int received = recv(sock, (char*)chunk, sizeof(chunk), 0);
            if (received <= 0) {
                if (received == 0 || WSAGetLastError() != WSAETIMEDOUT) {
                    printf("[TELEM] Connection lost, reconnecting...\n");
                    std::unique_lock<std::mutex> lock(g_state.telem_mutex);
                    g_state.actual_pos_valid = false;
                    break;
                }
                continue;
            }

            buffer.insert(buffer.end(), chunk, chunk + received);

            while (buffer.size() >= 5) {
                size_t hdr = std::string::npos;
                for (size_t i = 0; i + 1 < buffer.size(); i++) {
                    if (buffer[i] == 0x5A && buffer[i + 1] == 0x5A) {
                        hdr = i;
                        break;
                    }
                }
                if (hdr == std::string::npos) {
                    buffer.erase(buffer.begin(), buffer.end() - 1);
                    break;
                }
                if (hdr > 0) {
                    buffer.erase(buffer.begin(), buffer.begin() + hdr);
                }
                if (buffer.size() < 5) break;

                uint16_t data_len;
                memcpy(&data_len, buffer.data() + 3, 2);
                size_t total = 5 + data_len + 2;
                if (buffer.size() < total) break;

                const uint8_t* pkt = buffer.data();

                uint8_t  base_error = pkt[6];
                uint8_t  robot_mode = pkt[7];
                double   joints[6], tcp[6], torques[6], ft[6];
                int32_t  main_err, sub_err;

                memcpy(joints, pkt + 8, 6 * sizeof(double));
                memcpy(tcp, pkt + 56, 6 * sizeof(double));
                memcpy(torques, pkt + 108, 6 * sizeof(double));
                memcpy(ft, pkt + 184, 6 * sizeof(double));
                memcpy(&main_err, pkt + 314, 4);
                memcpy(&sub_err, pkt + 318, 4);

                {
                    std::unique_lock<std::mutex> lock(g_state.telem_mutex);
                    memcpy(g_state.actual_joint_pos, joints, sizeof(joints));
                    g_state.actual_pos_valid = true;
                }
                g_state.robot_mode = (int)robot_mode;

                bool currently_drag = (robot_mode == 2);
                if (currently_drag && !was_in_drag)
                    g_state.drag_enter_detected = true;
                else if (!currently_drag && was_in_drag)
                    g_state.drag_exit_detected = true;
                was_in_drag = currently_drag;

                osc_send_6f("/j_pos", joints);
                osc_send_6f("/tcp_pos", tcp);
                osc_send_6f("/j_torq", torques);
                osc_send_6f("/ft_sens", ft);
                osc_send_int32("/robot_mode", (int32_t)robot_mode);
                osc_send_3i("/error", (int32_t)base_error, main_err, sub_err);

                if (g_robot) {
                    uint8_t btn_state = 0;
                    errno_t btn_ret = g_robot->GetAxlePointRecordBtnState(&btn_state);
                    if (btn_ret == 0)
                        osc_send_int32("/robot/record_btn", (int32_t)btn_state);
                }

                if (g_state.in_drag)
                    osc_send_string("/servo/state", "DRAG");
                else
                    osc_send_string("/servo/state",
                        servo_state_name(g_state.servo_state.load()));

                buffer.erase(buffer.begin(), buffer.begin() + total);
            }
        }
        closesocket(sock);
        Sleep(500);
    }
}

// ============================================================
//  Helpers
// ============================================================

static double clamp(double val, double lo, double hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

// ============================================================
//  Enter / exit servo move, with LED
// ============================================================

static void do_servo_move_end() {
    g_robot->ServoMoveEnd(1);
    g_robot->MotionQueueClear();
    led_idle();
}

static void do_servo_move_start() {
    g_robot->ServoMoveStart(1);
    led_running();
}

// ============================================================
//  Enter / exit drag
// ============================================================

static void enter_drag(ServoState current_state) {
    printf("[DRAG] Entering drag mode (pre-drag state: %s)\n",
        servo_state_name(current_state));
    g_state.pre_drag_state = current_state;
    g_state.in_drag = true;

    if (current_state == ServoState::RUNNING ||
        current_state == ServoState::ERROR_MOVE) {
        do_servo_move_end();
    }
    g_robot->DragTeachSwitch(1);
}

static void exit_drag() {
    printf("[DRAG] Exiting drag mode\n");
    g_robot->DragTeachSwitch(0);
    g_state.in_drag = false;

    ServoState restore = g_state.pre_drag_state.load();
    if (restore == ServoState::RUNNING || restore == ServoState::ERROR_MOVE) {
        printf("[DRAG] Restoring servo (RUNNING)\n");
        do_servo_move_start();
        g_state.servo_state = ServoState::RUNNING;
    }
    else {
        printf("[DRAG] Restoring to IDLE\n");
        led_idle();
        g_state.servo_state = ServoState::IDLE;
    }
}

// ============================================================
//  Servo Loop Thread
// ============================================================

static void servo_loop_thread() {
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);

    ServoState state = ServoState::IDLE;
    bool       error_move = false;

    // Per-joint tracking
    double servo_pos[6] = {};  // current commanded position (deg)
    double servo_vel[6] = {};  // current commanded velocity (deg/s)
    double pid_integral[6] = {};  // accumulated position error (deg*s) — I term
    double prev_pos_err[6] = {};  // previous tick's error for D term

    // Snapshot of OSC state for this tick
    double osc_pos[6] = {};
    double osc_time_snap = -1.0;

    ExaxisPos epos = {};
    float acc = 0.0f, vel = 0.0f, filterT = 0.0f, gain = 0.0f;
    int   cmdID = 0;

    double last_tick_end = now_sec();

    while (g_running) {
        double tick_start = now_sec();

        // --- Detect overrun from previous tick ---
        double since_last = tick_start - last_tick_end;
        if (last_tick_end > 0.0 && since_last > CMD_T * 1.5) {
            printf("[SERVO] WARNING: loop overran by %.2f ms\n",
                (since_last - CMD_T) * 1000.0);
            last_tick_end = now_sec();
            continue;
        }

        // -----------------------------------------------
        //  Handle drag entry/exit flags
        // -----------------------------------------------
        if (g_state.drag_enter_detected.exchange(false)) {
            if (!g_state.in_drag)
                enter_drag(state);
        }
        if (g_state.drag_exit_detected.exchange(false)) {
            if (g_state.in_drag) {
                exit_drag();
                state = g_state.servo_state.load();
                error_move = (state == ServoState::ERROR_MOVE);
            }
        }

        // OSC drag commands
        if (g_state.drag_enable_requested.exchange(false)) {
            if (!g_state.in_drag)
                enter_drag(state);
        }
        if (g_state.drag_disable_requested.exchange(false)) {
            if (g_state.in_drag) {
                exit_drag();
                state = g_state.servo_state.load();
                error_move = false;
            }
        }

        // Robot enable/disable/stop
        if (g_state.robot_enable_requested.exchange(false)) {
            errno_t ret = g_robot->RobotEnable(1);
            if (ret != 0) printf("[ROBOT] RobotEnable(1) failed: %d\n", ret);
            else          printf("[ROBOT] Robot enabled\n");
        }
        if (g_state.robot_disable_requested.exchange(false)) {
            errno_t ret = g_robot->RobotEnable(0);
            if (ret != 0) printf("[ROBOT] RobotEnable(0) failed: %d\n", ret);
            else          printf("[ROBOT] Robot disabled\n");
        }
        if (g_state.stop_motion_requested.exchange(false)) {
            errno_t ret = g_robot->StopMotion();
            if (ret != 0) printf("[ROBOT] StopMotion failed: %d\n", ret);
            else          printf("[ROBOT] StopMotion called\n");
        }
        if (g_state.reset_error_requested.exchange(false)) {
            errno_t ret = g_robot->ResetAllError();
            if (ret != 0) printf("[ROBOT] ResetAllError failed: %d\n", ret);
            else          printf("[ROBOT] ResetAllError called\n");
        }

        // While in drag, do nothing else
        if (g_state.in_drag) {
            precise_sleep(CMD_T);
            last_tick_end = now_sec();
            continue;
        }

        // -----------------------------------------------
        //  Handle servo enable / disable
        // -----------------------------------------------
        if (g_state.servo_disable_requested.exchange(false)) {
            if (state == ServoState::RUNNING || state == ServoState::ERROR_MOVE) {
                printf("[SERVO] Servo disabled\n");
                do_servo_move_end();
                state = ServoState::IDLE;
                error_move = false;
                g_state.servo_state = state;
                // Reset PID state so the next enable starts clean
                memset(pid_integral, 0, sizeof(pid_integral));
                memset(prev_pos_err, 0, sizeof(prev_pos_err));
                osc_send_string("/servo/state", servo_state_name(state));
            }
        }

        if (g_state.servo_enable_requested.exchange(false)) {
            if (state == ServoState::IDLE) {
                bool valid = false;
                {
                    std::unique_lock<std::mutex> lock(g_state.telem_mutex);
                    valid = g_state.actual_pos_valid;
                    if (valid)
                        memcpy(servo_pos, g_state.actual_joint_pos, sizeof(servo_pos));
                }
                if (!valid) {
                    printf("[SERVO] Cannot enable: no telemetry yet\n");
                }
                else {
                    // Seed OSC target with actual position so the PID starts
                    // with zero error and no integrator kick.
                    {
                        std::unique_lock<std::mutex> lock(g_state.osc_mutex);
                        memcpy(g_state.osc_target, servo_pos, sizeof(servo_pos));
                        g_state.osc_received_time = -1.0;
                    }
                    memset(servo_vel, 0, sizeof(servo_vel));
                    memset(pid_integral, 0, sizeof(pid_integral));
                    memset(prev_pos_err, 0, sizeof(prev_pos_err));
                    memcpy(osc_pos, servo_pos, sizeof(osc_pos));
                    osc_time_snap = -1.0;
                    cmdID = 0;
                    do_servo_move_start();
                    state = ServoState::RUNNING;
                    g_state.servo_state = state;
                    printf("[SERVO] Servo enabled. Starting at J=[%.2f %.2f %.2f %.2f %.2f %.2f]\n",
                        servo_pos[0], servo_pos[1], servo_pos[2],
                        servo_pos[3], servo_pos[4], servo_pos[5]);
                    osc_send_string("/servo/state", servo_state_name(state));
                }
            }
        }

        // -----------------------------------------------
        //  Servo running / error move
        // -----------------------------------------------
        if (state == ServoState::RUNNING || state == ServoState::ERROR_MOVE) {

            // Snapshot OSC state (try_lock — skip if contended)
            {
                std::unique_lock<std::mutex> lock(g_state.osc_mutex, std::try_to_lock);
                if (lock.owns_lock()) {
                    memcpy(osc_pos, g_state.osc_target, sizeof(osc_pos));
                    osc_time_snap = g_state.osc_received_time;
                }
            }

            // No OSC packet ever received: hold position, keep servo alive
            if (osc_time_snap < 0.0) {
                JointPos j_hold;
                for (int i = 0; i < 6; i++) j_hold.jPos[i] = (float)servo_pos[i];
                g_robot->ServoJ(&j_hold, &epos, acc, vel, (float)CMD_T, filterT, gain, cmdID, 1);
                cmdID++;
                osc_send_float("/servo/loop_interval", (float)(tick_start - last_tick_end));
                double elapsed = now_sec() - tick_start;
                double remaining = CMD_T - elapsed;
                if (remaining > 0.0) precise_sleep(remaining);
                last_tick_end = now_sec();
                continue;
            }

            bool fresh = (osc_time_snap > 0.0 &&
                (tick_start - osc_time_snap) < CMD_T * 1.5);
            bool dropout = !fresh;
            bool timed_out = (osc_time_snap > 0.0 &&
                (tick_start - osc_time_snap) >= DROPOUT_TIMEOUT);

            // --- Error move check (fresh packets only) ---
            if (fresh) {
                bool should_error = false;
                for (int i = 0; i < 6; i++) {
                    if (fabs(osc_pos[i] - servo_pos[i]) > ERROR_DIST_THRESH) {
                        should_error = true;
                        break;
                    }
                }
                if (should_error && !error_move) {
                    error_move = true;
                    led_error_move();
                    printf("[SERVO] ERROR MOVE: OSC position jumped too far\n");
                    printf("  osc=  [%.2f %.2f %.2f %.2f %.2f %.2f]\n",
                        osc_pos[0], osc_pos[1], osc_pos[2],
                        osc_pos[3], osc_pos[4], osc_pos[5]);
                    printf("  servo=[%.2f %.2f %.2f %.2f %.2f %.2f]\n",
                        servo_pos[0], servo_pos[1], servo_pos[2],
                        servo_pos[3], servo_pos[4], servo_pos[5]);
                    osc_send_string("/servo/state", "ERROR_MOVE");
                }
                if (error_move) {
                    bool clear = true;
                    for (int i = 0; i < 6; i++) {
                        if (fabs(osc_pos[i] - servo_pos[i]) > ERROR_CLEAR_THRESH) {
                            clear = false; break;
                        }
                    }
                    if (clear) {
                        error_move = false;
                        led_running();
                        printf("[SERVO] ERROR MOVE cleared\n");
                        osc_send_string("/servo/state", "RUNNING");
                    }
                }
            }

            // --- PID control ---
            // Read tuning params once per tick (atomic)
            double t_p = g_state.pid_p.load();
            double t_i = g_state.pid_i.load();
            double t_d = g_state.pid_d.load();

            for (int i = 0; i < 6; i++) {
                double desired_vel;

                if (error_move) {
                    // Slow crawl toward OSC position — bypass PID entirely.
                    // We don't want the integrator winding up during a large
                    // jump, so we also clear it here.
                    double pos_err = osc_pos[i] - servo_pos[i];
                    desired_vel = clamp(pos_err / CMD_T, -ERROR_SPEED, ERROR_SPEED);
                    pid_integral[i] = 0.0;
                    prev_pos_err[i] = pos_err;
                }
                else if (timed_out) {
                    // Hard timeout: decelerate to zero and let integrator drain.
                    desired_vel = 0.0;
                    pid_integral[i] = 0.0;
                    prev_pos_err[i] = 0.0;
                }
                else if (dropout) {
                    // Short dropout: coast and decelerate gently.
                    // Don't touch the integrator — it will naturally correct
                    // any drift once packets resume.
                    double dvel = -clamp(servo_vel[i],
                        -DROPOUT_DECEL * CMD_T, DROPOUT_DECEL * CMD_T);
                    servo_vel[i] += dvel;
                    servo_pos[i] += servo_vel[i] * CMD_T;
                    servo_pos[i] = clamp(servo_pos[i], JOINT_MIN[i], JOINT_MAX[i]);
                    continue;  // skip normal PID below
                }
                else {
                    // Normal operation — full PID on position error.
                    //
                    // P: proportional correction (fast response)
                    // I: accumulated error drives out steady-state offset
                    // D: rate of change damps overshoot (acts like a smart
                    //    filter that replaces the old crude deadband)
                    double pos_err = osc_pos[i] - servo_pos[i];

                    // Integrate error over time (with anti-windup clamp)
                    pid_integral[i] += pos_err * CMD_T;
                    pid_integral[i] = clamp(pid_integral[i], -PID_I_MAX, PID_I_MAX);

                    // Derivative: rate of change of error (finite difference)
                    double pos_err_dot = (pos_err - prev_pos_err[i]) / CMD_T;
                    prev_pos_err[i] = pos_err;

                    desired_vel = t_p * pos_err
                        + t_i * pid_integral[i]
                        + t_d * pos_err_dot;
                }

                // Apply speed and acceleration limits
                double max_spd = error_move ? ERROR_SPEED
                    : (i < 3 ? MAX_SPEED_J123 : MAX_SPEED_J456);
                desired_vel = clamp(desired_vel, -max_spd, max_spd);

                double dvel = desired_vel - servo_vel[i];
                dvel = clamp(dvel, -MAX_DVEL_TICK, MAX_DVEL_TICK);
                servo_vel[i] += dvel;

                servo_pos[i] += servo_vel[i] * CMD_T;
                servo_pos[i] = clamp(servo_pos[i], JOINT_MIN[i], JOINT_MAX[i]);
            }

            // --- Send ServoJ ---
            JointPos j;
            for (int i = 0; i < 6; i++)
                j.jPos[i] = (float)servo_pos[i];

            g_robot->ServoJ(&j, &epos, acc, vel, (float)CMD_T, filterT, gain, cmdID, 1);
            cmdID++;

            osc_send_float("/servo/loop_interval", (float)(tick_start - last_tick_end));
        }

        // -----------------------------------------------
        //  Sleep for remainder of tick
        // -----------------------------------------------
        double elapsed = now_sec() - tick_start;
        double remaining = CMD_T - elapsed;
        if (remaining > 0.0)
            precise_sleep(remaining);

        last_tick_end = now_sec();
    }

    // Cleanup on exit
    if (state == ServoState::RUNNING || state == ServoState::ERROR_MOVE) {
        do_servo_move_end();
    }
    if (g_state.in_drag) {
        g_robot->DragTeachSwitch(0);
    }
}

// ============================================================
//  Main
// ============================================================

int main() {
    signal(SIGINT, handle_sigint);

    timeBeginPeriod(1);

    // ---- Winsock init ----
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        printf("[MAIN] WSAStartup failed\n");
        return -1;
    }

    // Outbound OSC socket
    g_osc_out_sock = socket(AF_INET, SOCK_DGRAM, 0);
    memset(&g_osc_out_addr, 0, sizeof(g_osc_out_addr));
    g_osc_out_addr.sin_family = AF_INET;
    g_osc_out_addr.sin_port = htons(OSC_OUT_PORT);
    inet_pton(AF_INET, OSC_OUT_IP, &g_osc_out_addr.sin_addr);

    // Inbound OSC socket
    g_osc_in_sock = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in in_addr = {};
    in_addr.sin_family = AF_INET;
    in_addr.sin_port = htons(OSC_IN_PORT);
    in_addr.sin_addr.s_addr = INADDR_ANY;
    if (bind(g_osc_in_sock, (struct sockaddr*)&in_addr, sizeof(in_addr)) != 0) {
        printf("[MAIN] Failed to bind OSC input socket on port %d\n", OSC_IN_PORT);
        return -1;
    }

    // ---- Robot RPC ----
    FRRobot robot;
    g_robot = &robot;
    robot.SetCmdRpyCallback(UDPFrameCallBack);
    robot.LoggerInit();
    robot.SetLoggerLevel(1);

    {
        int rpc_ret = -1;
        while (g_running && rpc_ret != 0) {
            rpc_ret = robot.RPC(ROBOT_IP);
            if (rpc_ret != 0) {
                printf("[MAIN] Failed to connect to robot RPC at %s, retrying...\n", ROBOT_IP);
                Sleep(2000);
            }
        }
    }

    if (g_running) {
        robot.SetReConnectParam(true, 30000, 500);
        printf("[MAIN] Connected to robot at %s\n", ROBOT_IP);
        led_idle();
    }

    std::thread t_telem(telemetry_thread);
    std::thread t_osc(osc_listener_thread);

    if (g_running) {
        printf("[MAIN] Waiting for telemetry...\n");
        while (g_running) {
            std::unique_lock<std::mutex> lock(g_state.telem_mutex);
            if (g_state.actual_pos_valid) break;
            lock.unlock();
            Sleep(50);
        }
    }

    if (g_running) {
        printf("[MAIN] Telemetry ready. Starting servo loop.\n");
        std::thread t_servo(servo_loop_thread);
        t_servo.join();
    }

    g_running = false;
    printf("[MAIN] Shutting down...\n");

    t_telem.join();
    t_osc.join();

    led_shutdown();
    robot.CloseRPC();

    closesocket(g_osc_in_sock);
    closesocket(g_osc_out_sock);
    WSACleanup();
    timeEndPeriod(1);

    printf("[MAIN] Clean exit.\n");
    return 0;
}