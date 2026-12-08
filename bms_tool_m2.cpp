#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <errno.h>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

// ---------------- Register Modbus ----------------
constexpr uint16_t R_PACK     = 0x0080; // fn4: pack V (x100), term V (x100)
constexpr uint16_t R_CUR      = 0x0083; // fn4: arus baterai (signed int16, presisi 0.01 -> x10 mA)
constexpr uint16_t R_CELLS    = 0x0084; // fn4: 15 sel (mV)
constexpr uint16_t R_TEMP     = 0x0093; // fn4: suhu (x10)
constexpr uint16_t R_SOC      = 0x0098; // fn4: SOC, SOH, cycles
constexpr uint16_t R_SET      = 0x0480; // fn3: [7]=target x100V, [14]=limit A, [19]=gate x100V
constexpr uint16_t R_MODEL3   = 0x0560; // fn3: string model
constexpr uint16_t R_MODEL4   = 0x0B50; // fn4: string model
constexpr int      OFF_TARGET = 7;
constexpr int      OFF_CHGCUR = 14;
constexpr int      OFF_GATE   = 19;

// ---------------- Tipe Baterai ----------------
struct BmsType {
    const char* key;
    const char* name;
    uint16_t gateMin;
    uint16_t gateMax;
    uint16_t curMin;
    uint16_t curMax;
    bool targetWritable;
};

constexpr BmsType TYPES[] = {
    { "r321",    "ZTE R321 (BR48100S3)",    4800, 5400, 1, 100, true  },
    { "fb100b3", "ZTE FB100B3 (BR48100S2)", 5150, 5400, 1, 100, false },
};
constexpr int NTYPES = sizeof(TYPES) / sizeof(TYPES[0]);

// ---------------- Konfigurasi ----------------
struct Config {
    std::string port = "/dev/tty.usbserial-0001";
    int baud = 9600;
    char parity = 'E';
    int dataBits = 8;
    int stopBits = 1;

    uint32_t intervalMs = 10000;
    int scanMax = 20;
    int scanMs = 150;
    int scanRetry = 3;
    int autoRescanFails = 3;

    std::string typeOverride = "auto";
    uint8_t unit = 0;
};

// ---------------- State Per Baterai ----------------
struct BatteryDevice {
    uint8_t unit = 0;
    std::string typeDetected;
    bool modbusOk = false;
    int packV = 0;
    int termV = 0;
    int curMA = 0;
    int soc = 0;
    int soh = 0;
    int cycles = 0;
    int cellMin = 0;
    int cellMax = 0;
    std::vector<int> cells;
    int temps[4] = {0, 0, 0, 0};
    int chgLimA = 0;
    int gateV = 0;
    int targetV = 0;
    uint64_t okCount = 0;
    uint64_t failCount = 0;
    int failStreak = 0;
    std::string lastMsg = "siap.";
};

static int g_fd = -1;
static Config g_cfg;
static std::vector<BatteryDevice> g_devices;
static std::mutex g_stateMutex;
static int g_lastWriteExc = 0;

static uint64_t nowMs() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

static void sleepMs(uint32_t ms) {
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

static std::string trim(const std::string& s) {
    size_t a = 0;
    while (a < s.size() && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) ++a;
    size_t b = s.size();
    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) --b;
    std::string out = s.substr(a, b - a);
    if (!out.empty() && (out.front() == '"' || out.front() == '\'')) {
        char q = out.front();
        size_t endQ = out.find(q, 1);
        if (endQ != std::string::npos) return out.substr(1, endQ - 1);
    }
    size_t cPos = out.find_first_of("#;");
    if (cPos != std::string::npos) {
        out = out.substr(0, cPos);
        while (!out.empty() && (out.back() == ' ' || out.back() == '\t')) out.pop_back();
    }
    return out;
}

static std::string toLower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

bool loadConfig(const std::string& path, Config& cfg) {
    std::ifstream in(path);
    if (!in.is_open()) return false;

    std::string section, line;
    while (std::getline(in, line)) {
        std::string t = trim(line);
        if (t.empty() || t[0] == '#' || t[0] == ';') continue;
        if (t.front() == '[' && t.back() == ']') {
            section = toLower(trim(t.substr(1, t.size() - 2)));
            continue;
        }
        size_t eq = t.find('=');
        if (eq == std::string::npos) continue;
        std::string key = toLower(trim(t.substr(0, eq)));
        std::string val = trim(t.substr(eq + 1));

        if (section == "serial") {
            if (key == "port") cfg.port = val;
            else if (key == "baud") cfg.baud = std::atoi(val.c_str());
            else if (key == "parity" && !val.empty()) cfg.parity = static_cast<char>(std::toupper(val[0]));
            else if (key == "data_bits") cfg.dataBits = std::atoi(val.c_str());
            else if (key == "stop_bits") cfg.stopBits = std::atoi(val.c_str());
        } else if (section == "polling") {
            if (key == "interval_ms") cfg.intervalMs = static_cast<uint32_t>(std::max(500, std::atoi(val.c_str())));
            else if (key == "scan_max") cfg.scanMax = std::clamp(std::atoi(val.c_str()), 1, 247);
            else if (key == "scan_ms") cfg.scanMs = std::max(50, std::atoi(val.c_str()));
            else if (key == "scan_retry") cfg.scanRetry = std::clamp(std::atoi(val.c_str()), 1, 10);
            else if (key == "auto_rescan_fails") cfg.autoRescanFails = std::max(0, std::atoi(val.c_str()));
        } else if (section == "bms") {
            if (key == "type") {
                std::string lv = toLower(val);
                if (lv == "auto" || lv == "r321" || lv == "fb100b3") cfg.typeOverride = lv;
            } else if (key == "unit") {
                int u = std::atoi(val.c_str());
                if (u >= 0 && u <= 247) cfg.unit = static_cast<uint8_t>(u);
            }
        }
    }
    return true;
}

static speed_t toSpeed(int baud) {
    switch (baud) {
        case 1200:   return B1200;
        case 2400:   return B2400;
        case 4800:   return B4800;
        case 9600:   return B9600;
        case 19200:  return B19200;
        case 38400:  return B38400;
        case 57600:  return B57600;
        case 115200: return B115200;
        default:     return B9600;
    }
}

bool openSerial(const Config& cfg) {
    if (g_fd >= 0) {
        close(g_fd);
        g_fd = -1;
    }
    int fd = open(cfg.port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        std::perror(("Gagal membuka serial port " + cfg.port).c_str());
        return false;
    }

    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags & ~O_NONBLOCK);

    termios tio{};
    if (tcgetattr(fd, &tio) != 0) {
        std::perror("tcgetattr gagal");
        close(fd);
        return false;
    }

    cfmakeraw(&tio);
    speed_t spd = toSpeed(cfg.baud);
    cfsetispeed(&tio, spd);
    cfsetospeed(&tio, spd);

    tio.c_cflag &= ~CSIZE;
    if (cfg.dataBits == 7) tio.c_cflag |= CS7;
    else tio.c_cflag |= CS8;

    tio.c_cflag &= ~(PARENB | PARODD);
    if (cfg.parity == 'E') {
        tio.c_cflag |= PARENB;
    } else if (cfg.parity == 'O') {
        tio.c_cflag |= (PARENB | PARODD);
    }

    if (cfg.stopBits == 2) tio.c_cflag |= CSTOPB;
    else tio.c_cflag &= ~CSTOPB;

    tio.c_cflag |= (CLOCAL | CREAD);
#ifdef CRTSCTS
    tio.c_cflag &= ~CRTSCTS;
#endif

    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 1;

    tcflush(fd, TCIOFLUSH);
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        std::perror("tcsetattr gagal");
        close(fd);
        return false;
    }

    g_fd = fd;
    return true;
}

static void clearRx() {
    if (g_fd < 0) return;
    tcflush(g_fd, TCIFLUSH);
    uint8_t dump[64];
    while (read(g_fd, dump, sizeof(dump)) > 0) {}
}

static uint16_t crc16(const uint8_t* d, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; ++i) {
        crc ^= d[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc & 1) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001) : static_cast<uint16_t>(crc >> 1);
    }
    return crc;
}

static bool sendFrame(const uint8_t* pkt, int len) {
    if (g_fd < 0) return false;
    int sent = 0;
    while (sent < len) {
        ssize_t w = write(g_fd, pkt + sent, len - sent);
        if (w < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        sent += static_cast<int>(w);
    }
    tcdrain(g_fd);
    return true;
}

static int readUntilTimeout(uint8_t* buf, int maxLen, uint32_t timeoutMs) {
    if (g_fd < 0) return 0;
    int n = 0;
    uint64_t t0 = nowMs();
    while (n < maxLen && (nowMs() - t0) < timeoutMs) {
        ssize_t r = read(g_fd, buf + n, maxLen - n);
        if (r > 0) {
            n += static_cast<int>(r);
        } else if (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            break;
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }
    return n;
}

static int readFrameUntilComplete(uint8_t unit, uint8_t fn, uint8_t* buf, int maxLen, uint32_t timeoutMs) {
    if (g_fd < 0) return 0;
    int n = 0;
    uint64_t t0 = nowMs();

    while (n < maxLen && (nowMs() - t0) < timeoutMs) {
        ssize_t r = read(g_fd, buf + n, maxLen - n);
        if (r > 0) {
            n += static_cast<int>(r);

            for (int i = 0; i + 1 < n; ++i) {
                if (buf[i] == unit) {
                    if (buf[i + 1] == static_cast<uint8_t>(fn | 0x80) && i + 4 < n) {
                        return n;
                    }
                    if (buf[i + 1] == fn && i + 2 < n) {
                        int bc = buf[i + 2];
                        if (bc >= 0 && i + 3 + bc + 2 <= n) {
                            return n;
                        }
                    }
                }
            }
        } else if (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            break;
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    return n;
}

int modbusReadUnit(uint8_t unit, uint8_t fn, uint16_t addr, uint16_t count, uint16_t* out, int maxRegs) {
    if (unit == 0 || g_fd < 0) return -1;
    uint8_t pkt[8], resp[256];
    pkt[0] = unit;
    pkt[1] = fn;
    pkt[2] = static_cast<uint8_t>(addr >> 8);
    pkt[3] = static_cast<uint8_t>(addr & 0xFF);
    pkt[4] = static_cast<uint8_t>(count >> 8);
    pkt[5] = static_cast<uint8_t>(count & 0xFF);
    uint16_t crc = crc16(pkt, 6);
    pkt[6] = static_cast<uint8_t>(crc & 0xFF);
    pkt[7] = static_cast<uint8_t>(crc >> 8);

    for (int att = 0; att < 3; ++att) {
        clearRx();
        if (!sendFrame(pkt, 8)) return -1;
        int n = readFrameUntilComplete(unit, fn, resp, sizeof(resp), 400);
        for (int i = 0; i + 4 < n; ++i) {
            if (resp[i] == unit && resp[i + 1] == fn) {
                int bc = resp[i + 2];
                if (bc >= 0 && i + 3 + bc + 2 <= n) {
                    uint16_t c2 = crc16(resp + i, 3 + bc);
                    if (resp[i + 3 + bc] == (c2 & 0xFF) && resp[i + 3 + bc + 1] == (c2 >> 8)) {
                        int nr = bc / 2;
                        if (nr > maxRegs) nr = maxRegs;
                        for (int k = 0; k < nr; ++k) {
                            out[k] = static_cast<uint16_t>((resp[i + 3 + k * 2] << 8) | resp[i + 3 + k * 2 + 1]);
                        }
                        return nr;
                    }
                }
            }
        }
        sleepMs(120);
    }
    return -1;
}

bool modbusWriteUnit(uint8_t unit, uint16_t addr, uint16_t val) {
    if (unit == 0 || g_fd < 0) return false;
    g_lastWriteExc = 0;
    uint8_t pkt[8], resp[32];
    pkt[0] = unit;
    pkt[1] = 0x06;
    pkt[2] = static_cast<uint8_t>(addr >> 8);
    pkt[3] = static_cast<uint8_t>(addr & 0xFF);
    pkt[4] = static_cast<uint8_t>(val >> 8);
    pkt[5] = static_cast<uint8_t>(val & 0xFF);
    uint16_t crc = crc16(pkt, 6);
    pkt[6] = static_cast<uint8_t>(crc & 0xFF);
    pkt[7] = static_cast<uint8_t>(crc >> 8);

    for (int att = 0; att < 3; ++att) {
        clearRx();
        if (!sendFrame(pkt, 8)) return false;
        int n = readUntilTimeout(resp, sizeof(resp), 600);
        for (int i = 0; i + 7 < n; ++i) {
            if (resp[i] == unit && resp[i + 1] == 0x06 &&
                resp[i + 2] == pkt[2] && resp[i + 3] == pkt[3] &&
                resp[i + 4] == pkt[4] && resp[i + 5] == pkt[5]) {
                uint16_t c2 = crc16(resp + i, 6);
                if (resp[i + 6] == (c2 & 0xFF) && resp[i + 7] == (c2 >> 8)) return true;
            }
        }
        for (int i = 0; i + 2 < n; ++i) {
            if (resp[i] == unit && resp[i + 1] == 0x86) {
                g_lastWriteExc = resp[i + 2];
                return false;
            }
        }
        sleepMs(120);
    }
    return false;
}

bool probeUnit(uint8_t unit) {
    if (g_fd < 0) return false;
    uint8_t pkt[8], resp[16];
    pkt[0] = unit;
    pkt[1] = 0x04;
    pkt[2] = static_cast<uint8_t>(R_PACK >> 8);
    pkt[3] = static_cast<uint8_t>(R_PACK & 0xFF);
    pkt[4] = 0x00;
    pkt[5] = 0x01;
    uint16_t crc = crc16(pkt, 6);
    pkt[6] = static_cast<uint8_t>(crc & 0xFF);
    pkt[7] = static_cast<uint8_t>(crc >> 8);

    for (int att = 0; att < g_cfg.scanRetry; ++att) {
        clearRx();
        if (!sendFrame(pkt, 8)) return false;
        int n = readUntilTimeout(resp, sizeof(resp), static_cast<uint32_t>(g_cfg.scanMs));
        if (n >= 5 && resp[0] == unit && resp[1] == 0x04) {
            int bc = resp[2];
            if (bc >= 0 && n >= 3 + bc + 2) {
                uint16_t c2 = crc16(resp, 3 + bc);
                if (resp[3 + bc] == (c2 & 0xFF) && resp[3 + bc + 1] == (c2 >> 8)) return true;
            }
        }
        sleepMs(30);
    }
    return false;
}

static std::string regsToAscii(const uint16_t* b, int n) {
    std::string s;
    s.reserve(static_cast<size_t>(n) * 2);
    for (int i = 0; i < n; ++i) {
        char hi = static_cast<char>(b[i] >> 8);
        char lo = static_cast<char>(b[i] & 0xFF);
        s.push_back((hi >= 32 && hi <= 126) ? hi : ' ');
        s.push_back((lo >= 32 && lo <= 126) ? lo : ' ');
    }
    return s;
}

static std::string toUpper(std::string s) {
    for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

static std::string removeSpaces(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        if (c != ' ') out.push_back(c);
    }
    return out;
}

std::string detectModelForUnit(uint8_t unit) {
    uint16_t b[48];

    for (uint16_t off = 0; off < 48; off += 16) {
        int n = modbusReadUnit(unit, 3, static_cast<uint16_t>(R_MODEL3 + off), 16, b, 16);
        if (n > 0) {
            std::string raw = regsToAscii(b, n);
            std::string clean = removeSpaces(toUpper(raw));
            if (clean.find("R321") != std::string::npos) return "r321";
            if (clean.find("FB100B3") != std::string::npos || clean.find("ZXDC48") != std::string::npos) return "fb100b3";
        }
    }

    int n4 = modbusReadUnit(unit, 4, R_MODEL4, 24, b, 24);
    if (n4 > 0) {
        std::string raw = regsToAscii(b, n4);
        std::string clean = removeSpaces(toUpper(raw));
        if (clean.find("BR48100S3") != std::string::npos || clean.find("R321") != std::string::npos) return "r321";
        if (clean.find("BR48100S2") != std::string::npos || clean.find("FB100B3") != std::string::npos) return "fb100b3";
    }

    return "";
}

static BatteryDevice* findDeviceByUnit(uint8_t unit) {
    for (auto& d : g_devices) {
        if (d.unit == unit) return &d;
    }
    return nullptr;
}

void startupScanAndDetect(int maxUnit, bool verbose) {
    std::vector<BatteryDevice> found;

    if (verbose) {
        std::cout << "[STARTUP] Memindai seluruh slave unit (1.." << maxUnit << ")...\n";
    }

    for (int u = 1; u <= maxUnit; ++u) {
        if (verbose) {
            std::cout << "\r[SCAN] Unit " << u << "/" << maxUnit << "..." << std::flush;
        }
        if (probeUnit(static_cast<uint8_t>(u))) {
            BatteryDevice dev;
            dev.unit = static_cast<uint8_t>(u);
            if (g_cfg.typeOverride == "auto") {
                dev.typeDetected = detectModelForUnit(dev.unit);
            }
            dev.lastMsg = "Terdeteksi saat startup";
            found.push_back(std::move(dev));
            if (verbose) {
                std::cout << "\r[SCAN] Ditemukan unit " << u
                          << (found.back().typeDetected.empty() ? "" : (" (tipe: " + found.back().typeDetected + ")"))
                          << "          \n";
            }
        }
    }

    std::sort(found.begin(), found.end(),
              [](const BatteryDevice& a, const BatteryDevice& b) { return a.unit < b.unit; });

    {
        std::lock_guard<std::mutex> lk(g_stateMutex);
        g_devices = std::move(found);
        g_cfg.unit = g_devices.empty() ? 0 : g_devices.front().unit;
    }

    if (verbose) {
        std::cout << "\r[STARTUP] Total baterai terdeteksi: " << g_devices.size() << " unit.          \n";
    }
}

std::string activeTypeKeyForDevice(const BatteryDevice& dev) {
    if (g_cfg.typeOverride != "auto") return g_cfg.typeOverride;
    return dev.typeDetected;
}

const BmsType* bmsTypeForDevice(const BatteryDevice& dev) {
    std::string k = activeTypeKeyForDevice(dev);
    for (int i = 0; i < NTYPES; ++i) {
        if (k == TYPES[i].key) return &TYPES[i];
    }
    return nullptr;
}

static std::string fmt100(int v) {
    std::ostringstream oss;
    if (v < 0) oss << '-';
    int av = std::abs(v);
    oss << (av / 100) << '.' << std::setw(2) << std::setfill('0') << (av % 100);
    return oss.str();
}

static std::string fmt10(int v) {
    std::ostringstream oss;
    if (v < 0) oss << '-';
    int av = std::abs(v);
    oss << (av / 10) << '.' << (av % 10);
    return oss.str();
}

bool pollDevice(BatteryDevice& dev) {
    uint16_t b[40];
    dev.modbusOk = false;

    int n = modbusReadUnit(dev.unit, 4, R_PACK, 2, b, 2);
    if (n >= 2) {
        dev.packV = b[0];
        dev.termV = b[1];
        dev.modbusOk = true;
    }
    if (!dev.modbusOk) {
        dev.failCount++;
        dev.failStreak++;
        dev.lastMsg = "Polling Modbus gagal.";
        return false;
    }

    n = modbusReadUnit(dev.unit, 4, R_CUR, 1, b, 1);
    if (n >= 1) {
        int16_t rawCur = static_cast<int16_t>(b[0]);
        dev.curMA = static_cast<int>(rawCur) * 10;
    }

    n = modbusReadUnit(dev.unit, 4, R_CELLS, 15, b, 15);
    if (n >= 1) {
        dev.cells.clear();
        dev.cells.reserve(static_cast<size_t>(n));
        int cmin = 65535, cmax = 0;
        for (int i = 0; i < n; ++i) {
            int mv = static_cast<int>(b[i]);
            dev.cells.push_back(mv);
            if (mv < cmin) cmin = mv;
            if (mv > cmax) cmax = mv;
        }
        dev.cellMin = cmin;
        dev.cellMax = cmax;
    }

    n = modbusReadUnit(dev.unit, 4, R_TEMP, 4, b, 4);
    if (n >= 1) {
        for (int i = 0; i < 4 && i < n; ++i) dev.temps[i] = b[i];
    }

    n = modbusReadUnit(dev.unit, 4, R_SOC, 3, b, 3);
    if (n >= 3) {
        dev.soc = b[0];
        dev.soh = b[1];
        dev.cycles = b[2];
    }

    n = modbusReadUnit(dev.unit, 3, R_SET, 16, b, 16);
    if (n >= 15) {
        dev.targetV = b[OFF_TARGET];
        dev.chgLimA = b[OFF_CHGCUR];
    }
    n = modbusReadUnit(dev.unit, 3, R_SET + 16, 8, b, 8);
    if (n >= 4) {
        dev.gateV = b[OFF_GATE - 16];
    }

    dev.okCount++;
    dev.failStreak = 0;
    dev.lastMsg = "Polling Modbus OK.";
    return true;
}

void printDeviceSnapshot(const BatteryDevice& dev) {
    const BmsType* t = bmsTypeForDevice(dev);
    std::string typeKey = activeTypeKeyForDevice(dev);
    int cellDelta = (!dev.cells.empty()) ? (dev.cellMax - dev.cellMin) : 0;

    double avgMv = 0.0;
    if (!dev.cells.empty()) {
        long long sumMv = 0;
        for (int mv : dev.cells) sumMv += mv;
        avgMv = static_cast<double>(sumMv) / static_cast<double>(dev.cells.size());
    }

    constexpr int CELL_MIN_NORMAL_MV = 2800;
    constexpr int CELL_MAX_NORMAL_MV = 3650;
    constexpr double CELL_MAX_DEV_MV = 50.0;

    std::cout << "\n-------------------- UNIT " << (int)dev.unit << " --------------------\n";
    std::cout << "Tipe: " << (t ? t->name : (typeKey.empty() ? "auto" : typeKey))
              << " | Modbus: " << (dev.modbusOk ? "OK" : "GAGAL")
              << " | OK/Fail: " << dev.okCount << "/" << dev.failCount << "\n";
    std::cout << "Pack V: " << fmt100(dev.packV) << " V"
              << " | Term V: " << fmt100(dev.termV) << " V"
              << " | Arus: " << fmt100(dev.curMA / 10) << " A\n";
    std::cout << "SOC: " << dev.soc << "%"
              << " | SOH: " << dev.soh << "%"
              << " | Siklus: " << dev.cycles << "\n";
    std::cout << "Sel Min/Max: " << dev.cellMin << " mV / " << dev.cellMax << " mV"
              << " | Cell Delta: " << cellDelta << " mV\n"
              << "Suhu 1..4: " << fmt10(dev.temps[0]) << "C, "
              << fmt10(dev.temps[1]) << "C, "
              << fmt10(dev.temps[2]) << "C, "
              << fmt10(dev.temps[3]) << "C\n";

    if (!dev.cells.empty()) {
        std::vector<std::string> oorCells;
        std::cout << "Semua Cell (" << dev.cells.size() << " cell | rata-rata "
                  << std::fixed << std::setprecision(1) << avgMv << " mV):\n";
        for (size_t i = 0; i < dev.cells.size(); ++i) {
            int mv = dev.cells[i];
            double devMv = std::abs(static_cast<double>(mv) - avgMv);
            bool outOfRange = (mv < CELL_MIN_NORMAL_MV) || (mv > CELL_MAX_NORMAL_MV) || (devMv > CELL_MAX_DEV_MV);

            if (outOfRange) {
                oorCells.push_back("C" + std::to_string(i + 1) + " (" + std::to_string(mv) + " mV)");
                std::cout << "\033[1;31m";
            }

            std::cout << "  C" << std::setw(2) << std::setfill('0') << (i + 1)
                      << ": " << std::setw(4) << std::setfill(' ') << mv << " mV"
                      << (outOfRange ? " [!]" : "    ");

            if (outOfRange) {
                std::cout << "\033[0m";
            }

            if ((i + 1) % 3 == 0 || (i + 1) == dev.cells.size()) {
                std::cout << "\n";
            } else {
                std::cout << " | ";
            }
        }

        if (!oorCells.empty()) {
            std::cout << "\033[1;33m[OUT OF RANGE] Cell menyimpang: ";
            for (size_t i = 0; i < oorCells.size(); ++i) {
                if (i > 0) std::cout << ", ";
                std::cout << oorCells[i];
            }
            std::cout << " (Delta: " << cellDelta << " mV)\033[0m\n";
        } else {
            std::cout << "[CELL OK] Semua sel dalam rentang normal\n";
        }
    }

    std::cout << "Limit Arus: " << dev.chgLimA << " A"
              << " | Gate Volt: " << fmt100(dev.gateV) << " V"
              << " | Target Charge: " << fmt100(dev.targetV) << " V\n";
    std::cout << "Info: " << dev.lastMsg << "\n";
}

void printAllSnapshots() {
    std::lock_guard<std::mutex> lk(g_stateMutex);
    std::cout << "\n==================== LIVE MULTI-BMS STATUS ====================\n";
    std::cout << "Port: " << g_cfg.port << " (" << g_cfg.baud << " 8" << g_cfg.parity << g_cfg.stopBits << ")"
              << " | Jumlah Baterai: " << g_devices.size() << "\n";
    for (const auto& dev : g_devices) {
        printDeviceSnapshot(dev);
    }
    std::cout << "===============================================================\n";
}

bool writeParamUnit(BatteryDevice& dev, uint16_t addr, uint16_t val, const char* label, uint16_t* readback) {
    bool w = modbusWriteUnit(dev.unit, addr, val);
    *readback = 0;
    if (!w && g_lastWriteExc != 0) {
        dev.lastMsg = std::string(label) + ": DITOLAK BMS (err=" + std::to_string(g_lastWriteExc) + ")";
        return false;
    }
    if (!w) {
        dev.lastMsg = std::string(label) + ": GAGAL — tidak ada respons dari BMS";
        return false;
    }
    sleepMs(600);
    uint16_t b[1] = {0};
    int n = -1;
    for (int i = 0; i < 4; ++i) {
        n = modbusReadUnit(dev.unit, 3, addr, 1, b, 1);
        if (n == 1) break;
        sleepMs(500);
    }
    if (n == 1) *readback = b[0];
    bool ok = (n == 1) && (*readback == val);
    if (ok) {
        dev.lastMsg = std::string(label) + ": OK (" + std::to_string(*readback) + ")";
    } else if (n == 1) {
        dev.lastMsg = std::string(label) + ": tersimpan sbg " + std::to_string(*readback);
    } else {
        dev.lastMsg = std::string(label) + ": tulis diterima, verifikasi read-back gagal";
    }
    return ok;
}

void runLivePolling() {
    {
        std::lock_guard<std::mutex> lk(g_stateMutex);
        if (g_devices.empty()) {
            std::cout << "Tidak ada baterai terdeteksi untuk di-polling.\n";
            return;
        }
    }

    std::atomic<bool> stopFlag{false};
    std::thread poller([&]() {
        while (!stopFlag.load()) {
            std::vector<uint8_t> units;
            {
                std::lock_guard<std::mutex> lk(g_stateMutex);
                for (const auto& d : g_devices) units.push_back(d.unit);
            }

            for (uint8_t u : units) {
                if (stopFlag.load()) break;
                BatteryDevice snapshot;
                {
                    std::lock_guard<std::mutex> lk(g_stateMutex);
                    BatteryDevice* ptr = findDeviceByUnit(u);
                    if (!ptr) continue;
                    snapshot = *ptr;
                    if (snapshot.typeDetected.empty() && g_cfg.typeOverride == "auto") {
                        snapshot.typeDetected = detectModelForUnit(u);
                    }
                }
                pollDevice(snapshot);
                {
                    std::lock_guard<std::mutex> lk(g_stateMutex);
                    BatteryDevice* ptr = findDeviceByUnit(u);
                    if (ptr) *ptr = std::move(snapshot);
                }
            }

            printAllSnapshots();
            std::cout << "Tekan [ENTER] untuk kembali ke menu...\n";

            uint64_t startWait = nowMs();
            while (!stopFlag.load() && (nowMs() - startWait) < g_cfg.intervalMs) {
                sleepMs(100);
            }
        }
    });

    std::string dummy;
    std::getline(std::cin, dummy);
    stopFlag.store(true);
    if (poller.joinable()) poller.join();
    std::cout << "Live polling dihentikan.\n";
}

void menuMerubahRegister() {
    uint8_t targetUnit = 0;
    {
        std::lock_guard<std::mutex> lk(g_stateMutex);
        if (g_devices.empty()) {
            std::cout << "Belum ada baterai yang terdeteksi.\n";
            return;
        }
        if (g_devices.size() == 1) {
            targetUnit = g_devices.front().unit;
        } else {
            std::cout << "\nDaftar baterai terdeteksi:\n";
            for (const auto& d : g_devices) {
                std::cout << "  - Unit " << (int)d.unit
                          << " (tipe: " << (activeTypeKeyForDevice(d).empty() ? "auto" : activeTypeKeyForDevice(d)) << ")\n";
            }
            std::cout << "Pilih unit target: ";
            int u = 0;
            if (!(std::cin >> u)) {
                std::cin.clear();
                std::cin.ignore(10000, '\n');
                return;
            }
            std::cin.ignore(10000, '\n');
            if (u <= 0 || u > 247 || !findDeviceByUnit(static_cast<uint8_t>(u))) {
                std::cout << "Unit tidak ditemukan dalam daftar baterai.\n";
                return;
            }
            targetUnit = static_cast<uint8_t>(u);
        }
    }

    BatteryDevice devCopy;
    {
        std::lock_guard<std::mutex> lk(g_stateMutex);
        BatteryDevice* ptr = findDeviceByUnit(targetUnit);
        if (!ptr) return;
        devCopy = *ptr;
    }

    if (activeTypeKeyForDevice(devCopy).empty()) {
        std::string det = detectModelForUnit(devCopy.unit);
        if (!det.empty()) devCopy.typeDetected = det;
    }
    const BmsType* t = bmsTypeForDevice(devCopy);
    if (!t) {
        std::cout << "Tipe baterai untuk unit " << (int)devCopy.unit << " belum terdeteksi otomatis.\n";
        return;
    }

    pollDevice(devCopy);
    {
        std::lock_guard<std::mutex> lk(g_stateMutex);
        BatteryDevice* ptr = findDeviceByUnit(targetUnit);
        if (ptr) *ptr = devCopy;
    }

    std::cout << "\n--- Merubah Register (" << t->name << ", unit " << (int)devCopy.unit << ") ---\n";
    std::cout << "1. Limit arus charger   (reg 0x" << std::hex << (R_SET + OFF_CHGCUR) << std::dec
              << ", range " << t->curMin << "-" << t->curMax << " A | aktif: " << devCopy.chgLimA << " A)\n";
    std::cout << "2. Gate volt charge    (reg 0x" << std::hex << (R_SET + OFF_GATE) << std::dec
              << ", range " << fmt100(t->gateMin) << "-" << fmt100(t->gateMax)
              << " V | aktif: " << fmt100(devCopy.gateV) << " V)\n";
    if (t->targetWritable) {
        std::cout << "3. Target charge volt  (reg 0x" << std::hex << (R_SET + OFF_TARGET) << std::dec
                  << ", range 48.00-56.00 V | aktif: " << fmt100(devCopy.targetV) << " V)\n";
    } else {
        std::cout << "3. Target charge volt  (READ-ONLY pada " << t->name << ")\n";
    }
    std::cout << "0. Kembali\nPilih register: ";

    int ch = 0;
    if (!(std::cin >> ch)) {
        std::cin.clear();
        std::cin.ignore(10000, '\n');
        return;
    }
    std::cin.ignore(10000, '\n');
    if (ch == 0) return;

    uint16_t addr = 0;
    uint16_t rawVal = 0;
    const char* label = "";

    if (ch == 1) {
        int a = 0;
        std::cout << "Masukkan limit arus baru (A, " << t->curMin << ".." << t->curMax << "): ";
        if (!(std::cin >> a)) { std::cin.clear(); std::cin.ignore(10000, '\n'); return; }
        std::cin.ignore(10000, '\n');
        if (a < t->curMin || a > t->curMax) {
            std::cout << "Nilai di luar batas (" << t->curMin << ".." << t->curMax << " A).\n";
            return;
        }
        addr = R_SET + OFF_CHGCUR;
        rawVal = static_cast<uint16_t>(a);
        label = "Limit arus";
    } else if (ch == 2) {
        double v = 0.0;
        std::cout << "Masukkan gate volt baru (V, " << fmt100(t->gateMin) << ".." << fmt100(t->gateMax) << "): ";
        if (!(std::cin >> v)) { std::cin.clear(); std::cin.ignore(10000, '\n'); return; }
        std::cin.ignore(10000, '\n');
        int x100 = static_cast<int>(std::llround(v * 100.0));
        if (x100 < t->gateMin || x100 > t->gateMax) {
            std::cout << "Nilai di luar batas (" << fmt100(t->gateMin) << ".." << fmt100(t->gateMax) << " V).\n";
            return;
        }
        addr = R_SET + OFF_GATE;
        rawVal = static_cast<uint16_t>(x100);
        label = "Gate volt";
    } else if (ch == 3) {
        if (!t->targetWritable) {
            std::cout << "Target charge bersifat read-only untuk tipe ini.\n";
            return;
        }
        double v = 0.0;
        std::cout << "Masukkan target charge baru (V, 48.00..56.00): ";
        if (!(std::cin >> v)) { std::cin.clear(); std::cin.ignore(10000, '\n'); return; }
        std::cin.ignore(10000, '\n');
        int x100 = static_cast<int>(std::llround(v * 100.0));
        if (x100 < 4800 || x100 > 5600) {
            std::cout << "Nilai di luar batas (48.00..56.00 V).\n";
            return;
        }
        addr = R_SET + OFF_TARGET;
        rawVal = static_cast<uint16_t>(x100);
        label = "Target charge";
    } else {
        std::cout << "Pilihan tidak valid.\n";
        return;
    }

    std::cout << "Konfirmasi tulis " << label << " = " << rawVal << " ke register 0x"
              << std::hex << addr << std::dec << " [y/N]: ";
    std::string conf;
    std::getline(std::cin, conf);
    if (conf.empty() || (conf[0] != 'y' && conf[0] != 'Y')) {
        std::cout << "Dibatalkan.\n";
        return;
    }

    uint16_t rb = 0;
    bool ok = writeParamUnit(devCopy, addr, rawVal, label, &rb);
    {
        std::lock_guard<std::mutex> lk(g_stateMutex);
        BatteryDevice* ptr = findDeviceByUnit(targetUnit);
        if (ptr) *ptr = devCopy;
    }
    std::cout << (ok ? "[SUKSES] " : "[PERINGATAN] ") << devCopy.lastMsg << "\n";
}

int main(int argc, char** argv) {
    std::string cfgPath = (argc > 1) ? argv[1] : "config.ini";
    if (!loadConfig(cfgPath, g_cfg)) {
        std::cout << "File '" << cfgPath << "' tidak ditemukan — menggunakan nilai default.\n";
    }

    if (!openSerial(g_cfg)) {
        return 1;
    }

    startupScanAndDetect(g_cfg.scanMax, true);

    while (true) {
        size_t devCount = 0;
        {
            std::lock_guard<std::mutex> lk(g_stateMutex);
            devCount = g_devices.size();
        }

        std::cout << "\n=== BMS SETTING TOOL (macOS / Modbus RTU) ===\n"
                  << "Port: " << g_cfg.port
                  << " | Baterai Terdeteksi: " << devCount
                  << " | Interval: " << g_cfg.intervalMs << " ms\n"
                  << "1. Baca Live Polling\n"
                  << "2. Merubah Register BMS\n"
                  << "0. Keluar\n"
                  << "Pilih menu: ";

        int choice = -1;
        if (!(std::cin >> choice)) {
            std::cin.clear();
            std::cin.ignore(10000, '\n');
            continue;
        }
        std::cin.ignore(10000, '\n');

        switch (choice) {
            case 1:
                runLivePolling();
                break;
            case 2:
                menuMerubahRegister();
                break;
            case 0:
                if (g_fd >= 0) close(g_fd);
                std::cout << "Keluar.\n";
                return 0;
            default:
                std::cout << "Pilihan tidak dikenal.\n";
                break;
        }
    }
}
