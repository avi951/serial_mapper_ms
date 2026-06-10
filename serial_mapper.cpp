#include <iostream>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <linux/uinput.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <arpa/inet.h>
#include <cstdlib>
#include <cstring>
#include <string>
#include <algorithm>
#include <map>
#include <cmath>
#include <chrono>
#include <poll.h>

// --- HARDWARE CALIBRATION ---
const int SCREEN_WIDTH = 800;
const int SCREEN_HEIGHT = 600;

// Tuned from captured press/release dataset to reduce touch-pointer spatial gap.
const int SENSOR_MIN_X = 0x0015;
const int SENSOR_MAX_X = 0x0317;
const int SENSOR_MIN_Y = 0x0018;
const int SENSOR_MAX_Y = 0x01CB;

const int X_OFFSET = 0;   
const int Y_OFFSET = -6; 
const int GRID_COLS = 64;
const int GRID_ROWS = 32;

const float ALPHA_STATIONARY = 0.95f;
const float ALPHA_MOVING = 1.0f;
const int TOUCH_RELEASE_TIMEOUT_MS = 20;
const int CONTINUOUS_PRESS_PACKETS = 2;
const int DOUBLE_TAP_TIMEOUT_MS = 220;
const int DOUBLE_TAP_MAX_DISTANCE_PX = 35;
const float TOUCH_NOISE_DEADZONE_PX = 0.8f;
const bool PRINT_TOUCH_COORDINATES = false;
const unsigned int TOUCH_RELEASE_FLAG_MASK = 0x200u;
const int CLICK_PULSE_US = 1500;
const int DOUBLE_CLICK_GAP_US = 5000;
const int SERIAL_POLL_TIMEOUT_MS = 1;

// Optional: notify another process via Unix datagram socket:
// - digits 0-9: payload is uint32_t index (network byte order)
// - nav keys: payload is ASCII label (MENU/ENTER/UP/DOWN/LEFT/RIGHT)
// SERIAL_MAPPER_SOCKET: "" disables;
// unset defaults to /tmp/serial_mapper_keys.sock.

// --- STATE ---
bool is_touch_down = false;
auto last_packet_time = std::chrono::steady_clock::now();
float smooth_x = -1.0f, smooth_y = -1.0f;
unsigned int current_point_id = 0;
int touch_packet_count = 0;
bool pending_single_tap = false;
int pending_tap_x = 0;
int pending_tap_y = 0;
auto pending_tap_time = std::chrono::steady_clock::now();

// Firmware toggles the LSB in the trailing TP field during drag updates.
// Mask it out so move packets are not treated as fresh touch presses.
static inline unsigned int normalize_touch_id(unsigned int raw_tp_id) {
    return raw_tp_id & ~(0x1u | TOUCH_RELEASE_FLAG_MASK);
}

static inline bool is_release_packet(unsigned int raw_tp_id) {
    return (raw_tp_id & TOUCH_RELEASE_FLAG_MASK) != 0;
}

struct KeyInfo { int index; int linux_code; std::string name; };
std::map<uint32_t, KeyInfo> key_map = {
    { 0x3FF0043, { 0, KEY_0, "0" } }, { 0x3FF0144, { 1, KEY_1, "1" } },
    { 0x3FF0245, { 2, KEY_2, "2" } }, { 0x3FF0346, { 3, KEY_3, "3" } },
    { 0x3FF0447, { 4, KEY_4, "4" } }, { 0x3FF0548, { 5, KEY_5, "5" } },
    { 0x3FF0649, { 6, KEY_6, "6" } }, { 0x3FF074A, { 7, KEY_7, "7" } },
    { 0x3FF084B, { 8, KEY_8, "8" } }, { 0x3FF094C, { 9, KEY_9, "9" } },
    { 0x3FF1246, { -1, KEY_DOWN, "Down" } }, { 0x3FF1145, { -1, KEY_ENTER, "Enter" } },
    { 0x3FF464D, { -1, KEY_ESC, "Exit" } }, { 0x3FF1F5A, { -1, KEY_LEFT, "Left" } },
    { 0x3FF6049, { -1, KEY_MENU, "Menu" } }, { 0x3FF1347, { -1, KEY_RIGHT, "Right" } },
    { 0x3FF1044, { -1, KEY_UP, "Up" } }
};

static int notify_sock = -1;
static struct sockaddr_un notify_addr;
static socklen_t notify_addrlen = 0;

static const char* notify_socket_path() {
    const char* p = std::getenv("SERIAL_MAPPER_SOCKET");
    if (p && p[0] == '\0')
        return nullptr;
    if (!p)
        return "/tmp/serial_mapper_keys.sock";
    return p;
}

static void init_key_notify_socket() {
    const char* path = notify_socket_path();
    if (!path)
        return;
    notify_sock = socket(AF_UNIX, SOCK_DGRAM, 0);
    if (notify_sock < 0) {
        perror("serial_mapper: key notify socket");
        return;
    }
    memset(&notify_addr, 0, sizeof(notify_addr));
    notify_addr.sun_family = AF_UNIX;
    strncpy(notify_addr.sun_path, path, sizeof(notify_addr.sun_path) - 1);
    notify_addrlen = sizeof(notify_addr);
}

static void send_key_index(int idx) {
    if (notify_sock < 0 || notify_addrlen == 0)
        return;
    uint32_t net = htonl(static_cast<uint32_t>(idx));
    (void)sendto(notify_sock, &net, sizeof(net), 0,
                 reinterpret_cast<struct sockaddr*>(&notify_addr), notify_addrlen);
}

static void send_key_label(const char* label) {
    if (notify_sock < 0 || notify_addrlen == 0 || !label)
        return;
    size_t len = strlen(label);
    if (len == 0)
        return;
    (void)sendto(notify_sock, label, len, 0,
                 reinterpret_cast<struct sockaddr*>(&notify_addr), notify_addrlen);
}

void emit_event(int fd, int type, int code, int val) {
    struct input_event ie;
    memset(&ie, 0, sizeof(ie));
    ie.type = type; ie.code = code; ie.value = val;
    write(fd, &ie, sizeof(ie));
}

static inline void emit_click(int uifd) {
    emit_event(uifd, EV_KEY, BTN_TOUCH, 1);
    emit_event(uifd, EV_KEY, BTN_LEFT, 1);
    emit_event(uifd, EV_SYN, SYN_REPORT, 0);
    usleep(CLICK_PULSE_US);
    emit_event(uifd, EV_KEY, BTN_TOUCH, 0);
    emit_event(uifd, EV_KEY, BTN_LEFT, 0);
    emit_event(uifd, EV_SYN, SYN_REPORT, 0);
}

static inline void emit_double_click(int uifd) {
    emit_click(uifd);
    usleep(DOUBLE_CLICK_GAP_US);
    emit_click(uifd);
}

static inline void release_touch_hold(int uifd) {
    emit_event(uifd, EV_KEY, BTN_TOUCH, 0);
    emit_event(uifd, EV_KEY, BTN_LEFT, 0);
    emit_event(uifd, EV_SYN, SYN_REPORT, 0);
}

static inline void reset_touch_session() {
    is_touch_down = false;
    current_point_id = 0;
    touch_packet_count = 0;
    smooth_x = -1.0f;
    smooth_y = -1.0f;
}

static inline void flush_pending_single_tap_if_due(int uifd, std::chrono::steady_clock::time_point now) {
    (void)uifd;
    (void)now;
}

static inline void handle_tap_release(int uifd, int tap_x, int tap_y, std::chrono::steady_clock::time_point now) {
    if (pending_single_tap) {
        auto dt_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - pending_tap_time).count();
        int dist = std::abs(tap_x - pending_tap_x) + std::abs(tap_y - pending_tap_y);

        if (dt_ms <= DOUBLE_TAP_TIMEOUT_MS && dist <= DOUBLE_TAP_MAX_DISTANCE_PX) {
            // First click was already emitted on previous tap; this second click completes double-click.
            emit_click(uifd);
            pending_single_tap = false;
            return;
        }
    }

    // Emit single click immediately to avoid perceived latency.
    emit_click(uifd);
    pending_single_tap = true;
    pending_tap_x = tap_x;
    pending_tap_y = tap_y;
    pending_tap_time = now;
}

void process_merged_buffer(int uifd, std::string& buffer) {
    if (buffer.empty()) return;

    if (buffer.substr(0, 3) == "$TP") {
        unsigned int rx, ry, raux;
        if (sscanf(buffer.c_str() + 3, "%4x%4x%3x", &rx, &ry, &raux) >= 2) {
            auto now = std::chrono::steady_clock::now();
            bool packet_is_release = is_release_packet(raux);
            unsigned int normalized_point_id = normalize_touch_id(raux);
            
            // 1. Convert Raw to Screen Pixels
            float target_x = ((float)(rx - SENSOR_MIN_X) / (SENSOR_MAX_X - SENSOR_MIN_X)) * SCREEN_WIDTH + X_OFFSET;
            float target_y = ((float)(ry - SENSOR_MIN_Y) / (SENSOR_MAX_Y - SENSOR_MIN_Y)) * SCREEN_HEIGHT + Y_OFFSET;
            target_x = std::max(0.0f, std::min(target_x, (float)(SCREEN_WIDTH - 1)));
            target_y = std::max(0.0f, std::min(target_y, (float)(SCREEN_HEIGHT - 1)));

            // 2. THE INSTANT TOUCH FIX
            if (!packet_is_release && (smooth_x < 0 || current_point_id != normalized_point_id)) {
                // End previous touch session before starting a new one.
                if (smooth_x >= 0) {
                    if (is_touch_down) {
                        release_touch_hold(uifd);
                    } else {
                        int tap_x = std::max(0, std::min((int)smooth_x, SCREEN_WIDTH - 1));
                        int tap_y = std::max(0, std::min((int)smooth_y, SCREEN_HEIGHT - 1));
                        handle_tap_release(uifd, tap_x, tap_y, now);
                    }
                    reset_touch_session();
                }

                // FIRST TOUCH: No smoothing! Jump exactly to the finger.
                smooth_x = target_x; 
                smooth_y = target_y;
                current_point_id = normalized_point_id; 
                touch_packet_count = 1;

                // Send position BEFORE the click to ensure the OS knows where the mouse is
                emit_event(uifd, EV_ABS, ABS_X, (int)smooth_x);
                emit_event(uifd, EV_ABS, ABS_Y, (int)smooth_y);
                emit_event(uifd, EV_SYN, SYN_REPORT, 0);
            } else if (smooth_x >= 0) {
                touch_packet_count++;

                // MOVING: keep pointer tightly aligned to finger, only ignore tiny sensor jitter.
                float dist = std::abs(target_x - smooth_x) + std::abs(target_y - smooth_y);
                if (dist <= TOUCH_NOISE_DEADZONE_PX) {
                    // Within jitter zone: keep current point stable.
                } else {
                    float alpha = (dist > 4.0f) ? ALPHA_MOVING : ALPHA_STATIONARY;
                    smooth_x = (target_x * alpha) + (smooth_x * (1.0f - alpha));
                    smooth_y = (target_y * alpha) + (smooth_y * (1.0f - alpha));
                }

                // Continuous pressed points mean user is dragging/selecting.
                if (!packet_is_release && !is_touch_down && touch_packet_count >= CONTINUOUS_PRESS_PACKETS) {
                    emit_event(uifd, EV_KEY, BTN_TOUCH, 1);
                    emit_event(uifd, EV_KEY, BTN_LEFT, 1);
                    emit_event(uifd, EV_SYN, SYN_REPORT, 0);
                    is_touch_down = true;
                }
            }

            // 3. Emit final coordinates
            int out_x = std::max(0, std::min((int)smooth_x, SCREEN_WIDTH - 1));
            int out_y = std::max(0, std::min((int)smooth_y, SCREEN_HEIGHT - 1));
            
            emit_event(uifd, EV_ABS, ABS_X, out_x);
            emit_event(uifd, EV_ABS, ABS_Y, out_y);
            emit_event(uifd, EV_SYN, SYN_REPORT, 0);

            if (PRINT_TOUCH_COORDINATES) {
                const char* phase = packet_is_release ? "UP" : (touch_packet_count <= 1 ? "DOWN" : "MOVE");
                // std::cout << "[TOUCH] raw=(" << rx << "," << ry << ")"
                //           << " mapped=(" << target_x << "," << target_y << ")"
                //           << " out=(" << out_x << "," << out_y << ")"
                //           << " phase=" << phase
                //           << " id=" << normalized_point_id
                //           << " packets=" << touch_packet_count
                //           << std::endl;
            }

            if (packet_is_release && smooth_x >= 0) {
                if (is_touch_down) {
                    release_touch_hold(uifd);
                } else {
                    handle_tap_release(uifd, out_x, out_y, now);
                }
                reset_touch_session();
            }
            
            last_packet_time = now;
        }
    } 
    // ... rest of the keypad logic ($ part) stays the same ...
    else if (buffer[0] == '$') {
        try {
            // Clean the hex string
            std::string hex_part = buffer.substr(1);
            hex_part.erase(std::remove_if(hex_part.begin(), hex_part.end(), ::isspace), hex_part.end());
            uint32_t val = std::stoul(hex_part, nullptr, 16);

            if (key_map.count(val)) {
                const KeyInfo& ki = key_map[val];
                if (ki.index >= 0 && ki.index <= 9)
                    send_key_index(ki.index);
                else if (ki.linux_code == KEY_MENU)
                    send_key_label("MENU");
                else if (ki.linux_code == KEY_ENTER)
                    send_key_label("ENTER");
                else if (ki.linux_code == KEY_UP)
                    send_key_label("UP");
                else if (ki.linux_code == KEY_DOWN)
                    send_key_label("DOWN");
                else if (ki.linux_code == KEY_LEFT)
                    send_key_label("LEFT");
                else if (ki.linux_code == KEY_RIGHT)
                    send_key_label("RIGHT");
                // Press
                emit_event(uifd, EV_KEY, ki.linux_code, 1);
                emit_event(uifd, EV_SYN, SYN_REPORT, 0);
                
                // Small delay ensures Linux registers the change
                usleep(8000); 
                
                // Release
                emit_event(uifd, EV_KEY, ki.linux_code, 0);
                emit_event(uifd, EV_SYN, SYN_REPORT, 0);
                
                // std::cout << "[KEYPAD] Key: " << ki.name;
                // if (ki.index >= 0 && ki.index <= 9)
                //     std::cout << " (index " << ki.index << ")";
                // std::cout << " triggered." << std::endl;
            }
        } catch (...) {}
    }
    buffer.clear(); // Ensure buffer is empty for next read
}

int main() {
    int uifd = open("/dev/uinput", O_WRONLY | O_NONBLOCK);
    ioctl(uifd, UI_SET_EVBIT, EV_KEY);
    ioctl(uifd, UI_SET_KEYBIT, BTN_LEFT);
    ioctl(uifd, UI_SET_KEYBIT, BTN_TOUCH);
    for (auto const& it : key_map) ioctl(uifd, UI_SET_KEYBIT, it.second.linux_code);
    ioctl(uifd, UI_SET_EVBIT, EV_ABS);
    ioctl(uifd, UI_SET_ABSBIT, ABS_X); ioctl(uifd, UI_SET_ABSBIT, ABS_Y);
    ioctl(uifd, UI_SET_PROPBIT, INPUT_PROP_DIRECT);

    struct uinput_user_dev uidev;
    memset(&uidev, 0, sizeof(uidev));
    snprintf(uidev.name, UINPUT_MAX_NAME_SIZE, "Vicharak_Hybrid_Mouse");
    uidev.absmin[ABS_X] = 0; uidev.absmax[ABS_X] = SCREEN_WIDTH - 1;
    uidev.absmin[ABS_Y] = 0; uidev.absmax[ABS_Y] = SCREEN_HEIGHT - 1;
    write(uifd, &uidev, sizeof(uidev));
    ioctl(uifd, UI_DEV_CREATE);

    int sfd = open("/dev/ttyPERI1", O_RDWR | O_NOCTTY | O_NONBLOCK);
    struct termios tty;
    tcgetattr(sfd, &tty);
    cfsetospeed(&tty, B57600); cfsetispeed(&tty, B57600);
    tty.c_cflag |= (CLOCAL | CREAD | CS8);
    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tcsetattr(sfd, TCSANOW, &tty);

    sleep(1);
    system("DISPLAY=:0 xinput map-to-output \"Vicharak_Hybrid_Mouse\" HDMI-1 > /dev/null 2>&1");

    init_key_notify_socket();

    std::string buffer = "";
    struct pollfd fds[1] = {{sfd, POLLIN, 0}};

    while (true) {
        int ret = poll(fds, 1, SERIAL_POLL_TIMEOUT_MS);
        auto now = std::chrono::steady_clock::now();
        flush_pending_single_tap_if_due(uifd, now);
        

        if (ret > 0 && (fds[0].revents & POLLIN)) {
            char c;
            while (read(sfd, &c, 1) > 0) {
                if (c == '$') {
                    if (!buffer.empty()) process_merged_buffer(uifd, buffer);
                    buffer = "$";
                } else if (!isspace(c)) {
                    buffer += c;
                }
            }
        }

        if (smooth_x >= 0 && std::chrono::duration_cast<std::chrono::milliseconds>(now - last_packet_time).count() > TOUCH_RELEASE_TIMEOUT_MS) {
            if (is_touch_down) {
                release_touch_hold(uifd);
            } else {
                // Touch tap: delay click briefly so a second tap can become a double-click.
                int tap_x = std::max(0, std::min((int)smooth_x, SCREEN_WIDTH - 1));
                int tap_y = std::max(0, std::min((int)smooth_y, SCREEN_HEIGHT - 1));
                handle_tap_release(uifd, tap_x, tap_y, now);
            }
            reset_touch_session();
        }
    }
    return 0;
}