// MCP server for FlightGear - lets an AI model fly the plane.
//
// FlightGear sends us its state over UDP every frame (protocol/mcp.xml),
// the stick, rudder, throttle and brakes go back the same way,
// and everything else (switches, flaps, lights...) is set over the telnet.

#include "mcp_server.h"
#include "mcp_tool.h"

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>


// One frame from FlightGear = the <output> chunks in protocol/mcp.xml (the property paths are there)
struct FG_Output
{
    double t;           // sim time (sec)
    double lat;         // deg
    double lon;         // deg
    float alt;          // ft above sea level
    float agl;          // ft above ground
    float hdg;          // true heading (deg)
    float hdg_mag;      // magnetic heading (deg)
    float pitch;        // deg
    float roll;         // deg
    float p;            // roll rate (rad/s)
    float q;            // pitch rate (rad/s)
    float r;            // yaw rate (rad/s)
    float ias;          // indicated airspeed (kt)
    float gs;           // ground speed (kt)
    float vs_fps;       // vertical speed (ft/s)
    float vn;           // speed north (ft/s)
    float ve;           // speed east (ft/s)
    float alpha;        // angle of attack (deg)
    float beta;         // sideslip (deg)
    bool wow0;          // weight on wheels - nose
    bool wow1;          // weight on wheels - left main
    bool wow2;          // weight on wheels - right main
    float rpm;
    bool running;       // engine running
    float oil_psi;
    float oil_f;        // oil temp (F)
    float egt_f;        // exhaust gas temp (F)
    float ff_gph;       // fuel flow (gal/h)
    float fuel_l;       // left tank (gal)
    float fuel_r;       // right tank (gal)
    float flap;         // where the flaps really are (0..1)
    float stall;        // stall horn volume (0..1)
    float wind_dir;     // wind from (deg)
    float wind_kt;
    float magvar;       // magnetic variation (deg)
    bool crashed;
    bool paused;

    // the controls, as FlightGear has them right now
    float c_elev;       // -1..1
    float c_ail;        // -1..1
    float c_rud;        // -1..1
    float c_trim;       // -1..1
    float c_flaps;      // flap lever (0..1)
    float c_thr;        // 0..1
    float c_mix;        // 0..1
    float c_pbrake;     // parking brake (0/1)
    int mags;           // 0 off, 1 R, 2 L, 3 both
};

// What we send back = the <input> chunks in protocol/mcp.xml
struct FG_Input
{
    float elev;         // -1 (nose up) .. 1 (nose down)
    float ail;          // -1 (left) .. 1 (right)
    float rud;          // -1 (left) .. 1 (right)
    float thr;          // 0..1
    float brk_l;        // 0..1
    float brk_r;        // 0..1
};


// careful - parse_state() goes by the order here, so it has to be the same as in the xml
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(FG_Output, t, lat, lon, alt, agl, hdg, hdg_mag, pitch, roll,
    p, q, r, ias, gs, vs_fps, vn, ve, alpha, beta, wow0, wow1, wow2, rpm, running,
    oil_psi, oil_f, egt_f, ff_gph, fuel_l, fuel_r, flap, stall, wind_dir, wind_kt, magvar,
    crashed, paused, c_elev, c_ail, c_rud, c_trim, c_flaps, c_thr, c_mix, c_pbrake, mags)

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(FG_Input, elev, ail, rud, thr, brk_l, brk_r)


// FlightGear sends one line per frame, like "12.345,32.01234567,34.87654321,...,3"
// trick: an empty FG_Output as json gives me the field names in order,
// so I just fill them from the line and convert back
bool parse_state(const char* line, FG_Output& state) {
    nlohmann::ordered_json fields = FG_Output{};
    std::stringstream ss(line);
    std::string value;

    for (auto& field : fields) {
        if (!std::getline(ss, value, ','))
            return false;   // line too short

        double number = strtod(value.c_str(), nullptr);
        if (field.is_boolean())
            field = (number != 0);
        else
            field = number;
    }

    state = fields.get<FG_Output>();
    return true;
}

// port -1 = don't bind, for a socket that only sends
int createUdpSocket(uint32_t localIp, int port) {
    int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd < 0) {
        perror("socket creation failed");
        return -1;
    }

    if (port == -1)
        return sockfd;

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(localIp);
    addr.sin_port = htons(port);

    if (bind(sockfd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        perror("bind failed");
        close(sockfd);
        return -1;
    }

    return sockfd;
}


class FlightGearClient {
    private:
        FlightGearClient() = default;
        FlightGearClient(const FlightGearClient&) = delete;
        FlightGearClient& operator=(const FlightGearClient&) = delete;

        std::atomic_bool m_activated{false};
        std::thread m_thread;

        int m_rxPort = 0;
        int m_txPort = 0;
        int m_telnetPort = 0;
        uint32_t m_rx_timeout_ms = 0;

        int m_rx_fd = -1;
        int m_tx_fd = -1;

        void run() {
            m_thread = std::thread([this]() {
                thread_work();
            });
        }

        // reads the frames from FlightGear, m_state always has the last one
        void thread_work() {
            char buffer[1 << 12];
            sockaddr_in client_addr{};
            socklen_t client_len = sizeof(client_addr);
            char client_ip[INET_ADDRSTRLEN];

            while (m_activated) {
                errno = 0;
                ssize_t bytes_received = recvfrom(m_rx_fd, buffer, sizeof(buffer) - 1, 0,
                                                  reinterpret_cast<sockaddr*>(&client_addr), &client_len);
                if (errno == EAGAIN)
                    continue;   // timeout, nothing came. check m_activated and try again
                else if (bytes_received < 0) {
                    perror("recvfrom failed");
                } else {
                    buffer[bytes_received] = '\0';

                    FG_Output state;
                    if (parse_state(buffer, state)) {
                        m_state.store(state);
                    } else {
                        inet_ntop(AF_INET, &client_addr.sin_addr, client_ip, INET_ADDRSTRLEN);
                        std::cerr << "Bad line from " << client_ip << ":" << ntohs(client_addr.sin_port)
                                  << " -> " << buffer << "\n";
                    }
                }
            }
        }

    public:
        std::atomic<FG_Output> m_state;

        ~FlightGearClient() {
            m_activated = false;    // the thread notices within one rx timeout
            if (m_thread.joinable())
                m_thread.join();
        }

        static FlightGearClient& GetInstance() {
            static FlightGearClient instance;
            return instance;
        }

        FlightGearClient& setPort(int port) {
            m_rxPort = port;
            return *this;
        }

        FlightGearClient& setTxPort(int port) {
            m_txPort = port;
            return *this;
        }

        FlightGearClient& setTelnetPort(int port) {
            m_telnetPort = port;
            return *this;
        }

        template <typename Rep, typename Period>
        FlightGearClient& setRxTimeout(std::chrono::duration<Rep, Period> dur) {
            m_rx_timeout_ms = std::chrono::duration_cast<std::chrono::milliseconds>(dur).count();
            return *this;
        }

        void init() {
            m_tx_fd = createUdpSocket(INADDR_LOOPBACK, -1);   // -1: only sends, 5601 is FlightGear's port not ours
            m_rx_fd = createUdpSocket(INADDR_ANY, m_rxPort);

            if (m_tx_fd < 0 || m_rx_fd < 0) {
                shutdown();
                return;
            }

            // with no timeout recvfrom() blocks forever and the thread never stops
            timeval tv;
            tv.tv_sec = m_rx_timeout_ms / 1000;
            tv.tv_usec = (m_rx_timeout_ms % 1000) * 1000;
            if (setsockopt(m_rx_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0)
                perror("setsockopt failed");

            m_activated = true;
            run();
        }

        void shutdown() {
            if (m_tx_fd >= 0)
                close(m_tx_fd);
            if (m_rx_fd >= 0)
                close(m_rx_fd);

            m_tx_fd = m_rx_fd = -1;
            m_activated = false;
        }

        // one line back to FlightGear, same order as <input> in the xml
        bool SetUpdate(const FG_Input& input) {
            char line[256];
            snprintf(line, sizeof(line), "%f,%f,%f,%f,%f,%f\n",
                     input.elev, input.ail, input.rud, input.thr, input.brk_l, input.brk_r);

            sockaddr_in fg_addr{};
            fg_addr.sin_family = AF_INET;
            fg_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            fg_addr.sin_port = htons(m_txPort);

            ssize_t sent = sendto(m_tx_fd, line, strlen(line), 0,
                                  reinterpret_cast<sockaddr*>(&fg_addr), sizeof(fg_addr));
            return sent > 0;
        }

        // telnet is just text lines that end with \r\n
        // "data" gives plain answers, then set the property and get it back to see what it really is now
        // TODO: keep one connection open instead of connecting on every call
        std::string SetProperty(const std::string& path, const std::string& value) {
            int sockfd = socket(AF_INET, SOCK_STREAM, 0);

            timeval timeout{2, 0};   // don't wait more than 2 sec for the answer
            setsockopt(sockfd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

            sockaddr_in fg_addr{};
            fg_addr.sin_family = AF_INET;
            fg_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            fg_addr.sin_port = htons(m_telnetPort);

            if (connect(sockfd, reinterpret_cast<sockaddr*>(&fg_addr), sizeof(fg_addr)) < 0) {
                close(sockfd);
                throw std::runtime_error("FlightGear telnet is not reachable on port " + std::to_string(m_telnetPort));
            }

            std::string commands = "data\r\nset " + path + " " + value + "\r\nget " + path + "\r\n";
            send(sockfd, commands.c_str(), commands.size(), MSG_NOSIGNAL);   // MSG_NOSIGNAL so we don't crash if FlightGear closed it

            // the answer to "get" is one line
            std::string reply;
            char c;
            while (recv(sockfd, &c, 1, 0) == 1) {
                if (c == '\n') {
                    close(sockfd);
                    return reply;
                }
                if (c != '\r')
                    reply += c;
            }

            close(sockfd);
            throw std::runtime_error("No answer from FlightGear telnet");
        }
};


// TODO: tell how old the frame is. if FlightGear is closed you just get the last one (or zeros)
mcp::json get_state_handler(const mcp::json&, const std::string&) {
    return {
        {
            {"type", "text"},
            {"text", nlohmann::ordered_json(FlightGearClient::GetInstance().m_state.load()).dump()}
        }
    };
}

mcp::json set_flight_controls_handler(const mcp::json& params, const std::string&) {
    FG_Input input = params.get<FG_Input>();   // throws if one of the six is missing, the client gets the error

    bool done = FlightGearClient::GetInstance().SetUpdate(input);

    return {
        {
            {"type", "text"},
            {"text", done ? "success" : "error"}
        }
    };
}

mcp::json set_property_handler(const mcp::json& params, const std::string&) {
    std::string path = params.at("path").get<std::string>();
    std::string value = params.at("value").is_string() ? params.at("value").get<std::string>()
                                                       : params.at("value").dump();   // true, 3, 0.333

    // a line break would start another telnet command
    if ((path + value).find_first_of("\r\n") != std::string::npos)
        throw std::runtime_error("path and value must be one line");

    std::string now = FlightGearClient::GetInstance().SetProperty(path, value);

    return {
        {
            {"type", "text"},
            {"text", path + " = " + now}
        }
    };
}


int main() {
    mcp::server::configuration srv_conf;   // host and port are only for http, not used in stdio
    mcp::server server(srv_conf);
    server.set_server_info("flightgear", "0.1.0");

    mcp::json capabilities = {
        {"tools", mcp::json::object()}
    };
    server.set_capabilities(capabilities);

    mcp::tool get_state_tool = mcp::tool_builder("get_state")
        .with_description("Get parameters of airplane in flight-gear simulator.")
        .build();

    mcp::tool set_flight_controls_tool = mcp::tool_builder("set_flight_controls")
        .with_description("Set stick, rudder, throttle and toe brakes of airplane in flight-gear simulator. "
                          "Send all six; get_state shows the current ones (c_elev, c_ail, c_rud, c_thr).")
        .with_number_param("elev", "Elevator: -1 (full nose up) to 1 (full nose down)")
        .with_number_param("ail", "Aileron: -1 (roll left) to 1 (roll right)")
        .with_number_param("rud", "Rudder: -1 (yaw left) to 1 (yaw right)")
        .with_number_param("thr", "Throttle: 0 (idle) to 1 (full)")
        .with_number_param("brk_l", "Left toe brake: 0 to 1")
        .with_number_param("brk_r", "Right toe brake: 0 to 1")
        .build();

    mcp::tool set_property_tool = mcp::tool_builder("set_property")
        .with_description("Set one property of airplane in flight-gear simulator (switch, light, flaps, mixture...) "
                          "and return the value read back. Examples: /controls/switches/magnetos (0 off, 1 R, 2 L, 3 both), "
                          "/controls/flight/flaps (0, 0.333, 0.667, 1), /controls/lighting/beacon (true/false).")
        .with_string_param("path", "Property path, e.g. /controls/lighting/beacon")
        .with_string_param("value", "New value, e.g. true, 3 or 0.333")
        .build();

    server.register_tool(get_state_tool, get_state_handler);
    server.register_tool(set_flight_controls_tool, set_flight_controls_handler);
    server.register_tool(set_property_tool, set_property_handler);

    // ports must match the FlightGear options:
    //   --generic=socket,out,30,127.0.0.1,5600,udp,mcp
    //   --generic=socket,in,30,127.0.0.1,5601,udp,mcp
    //   --telnet=socket,bi,60,127.0.0.1,10500,tcp
    FlightGearClient::GetInstance()
        .setPort(5600)
        .setTxPort(5601)
        .setTelnetPort(10500)
        .setRxTimeout(std::chrono::milliseconds(500))
        .init();

    // only cerr from here! stdout is the MCP channel
    std::cerr << "FlightGear MCP server is up, waiting on stdin" << std::endl;
    server.start_stdio();

    return 0;
}
