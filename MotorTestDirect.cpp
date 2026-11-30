// 解析代码逻辑（需要处理read可能引起的多帧堆积）
// 各司其职：for 循环只管做一件事——把这次 read 到的所有原始数据，老老实实地全部 push_back 到 rev_buffer 的屁股后面。
// 全局扫描：数据塞完后，我们用一个 while 循环，从头到尾去扫描这个 rev_buffer，寻找 3C 86。
// 精准切除：一旦在中间某个位置找到了 3C 86，就把这一段切给 buffer 去解析，然后 erase 擦除掉。接着继续扫描剩下的数据，直到里面再也没有完整的帧为止。



// Test in KP_25


// ======================================
// check stm32 Yaw value to smart borad
// ======================================
#include <iostream>
#include <thread>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>
#include <termios.h>
#include <cstdlib>
#include <csignal>
#include <atomic>

#include <vector>
#include <deque>

#include <cstdio>
#include <cstdint>
#include <cstdarg>
#include <cerrno>
#include <cctype>

// ======================================
// config.ini 解析器（最小依赖，无需第三方库）
// ======================================
#include <fstream>
#include <sstream>
#include <string>
#include <map>
#include <mutex>

// -------------------------------------------------------
// 统一禁用标志：config.ini 中赋值 65535 表示该项不发送
// -------------------------------------------------------
#define PARAM_DISABLED  65535

// -------------------------------------------------------
// IniConfig: 轻量 INI 解析器
//   支持 [section] / key = value 格式
//   注释行以 # 或 ; 开头
// -------------------------------------------------------
struct IniConfig {
    // 存储结构：section -> (key -> value)
    std::map<std::string, std::map<std::string, std::string>> data;

    bool load(const std::string& path) {
        std::ifstream f(path);
        if (!f.is_open()) return false;

        std::string line, section;
        while (std::getline(f, line)) {
            // 去掉行首尾空白
            size_t s = line.find_first_not_of(" \t\r\n");
            if (s == std::string::npos) continue;
            line = line.substr(s);
            size_t e = line.find_last_not_of(" \t\r\n");
            if (e != std::string::npos) line = line.substr(0, e + 1);

            if (line.empty() || line[0] == '#' || line[0] == ';') continue;

            if (line[0] == '[') {
                size_t end = line.find(']');
                if (end != std::string::npos)
                    section = line.substr(1, end - 1);
                continue;
            }

            size_t eq = line.find('=');
            if (eq == std::string::npos) continue;

            std::string key = line.substr(0, eq);
            std::string val = line.substr(eq + 1);

            // trim key & val
            auto trim = [](std::string& str) {
                size_t a = str.find_first_not_of(" \t");
                size_t b = str.find_last_not_of(" \t");
                str = (a == std::string::npos) ? "" : str.substr(a, b - a + 1);
            };
            trim(key); trim(val);

            // 去掉行内注释（# 或 ; 之后的部分）
            for (char c : {'#', ';'}) {
                size_t pos = val.find(c);
                if (pos != std::string::npos) {
                    val = val.substr(0, pos);
                    trim(val);
                }
            }

            data[section][key] = val;
        }
        return true;
    }

    // 读取字符串，找不到返回 defaultVal
    std::string getString(const std::string& sec, const std::string& key,
                          const std::string& defaultVal = "") const {
        auto it = data.find(sec);
        if (it == data.end()) return defaultVal;
        auto it2 = it->second.find(key);
        if (it2 == it->second.end()) return defaultVal;
        return it2->second;
    }

    // 读取 int（支持十六进制 0x 前缀）
    int getInt(const std::string& sec, const std::string& key, int defaultVal = PARAM_DISABLED) const {
        std::string v = getString(sec, key, "");
        if (v.empty()) return defaultVal;
        try { return std::stoi(v, nullptr, 0); } catch (...) { return defaultVal; }
    }

    // 读取 float（float 值通过 *100 再截断存储为 int，保留精度）
    float getFloat(const std::string& sec, const std::string& key, float defaultVal = (float)PARAM_DISABLED) const {
        std::string v = getString(sec, key, "");
        if (v.empty()) return defaultVal;
        try { return std::stof(v); } catch (...) { return defaultVal; }
    }
};

// -------------------------------------------------------
// 全局配置对象（启动后所有访问均由 g_txMutex 保护）
// -------------------------------------------------------
IniConfig g_cfg;


std::deque<uint8_t> rev_buffer;   //receive buffer
std::vector<uint8_t> buffer;      //cut buffer

std::atomic<bool> running(true);
// 信号处理函数与各工作线程共享，必须保证原子操作不借助内部锁。
static_assert(ATOMIC_BOOL_LOCK_FREE == 2, "Signal stop flag requires lock-free bool atomics");
std::atomic<bool> g_signalStop(false);

bool isRunning() {
    return running.load() && !g_signalStop.load();
}
int file = -1;

#define PI 3.1415926f

unsigned char motor_buffer[] = {0x3b, 0x4f, 0x5d, 0x6e, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00};
unsigned char cmd_alarm_off[] = {0x3b, 0x4f, 0x5d, 0x6e, 0x07, 0x00, 0x04, 0x01, 0x00, 0x00, 0x00, 0x61};
unsigned char cut_height_query_buf[] = {0x3b, 0x4f, 0x5d, 0x6e, 0x07, 0x00, 0x08, 0x64};
unsigned char cut_height_set_buf[] = {0x3b, 0x4f, 0x5d, 0x6e, 0x07, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00};
unsigned char pin_code_query_buf[]   = {0x3b, 0x4f, 0x5d, 0x6e, 0x07, 0x00, 0x0B, 0x00, 0x00, 0x00, 0x00, 0x00};
unsigned char sensor_command[] = {0x3b, 0x4f, 0x5d, 0x6e, 0x04, 0x00, 0x0D, 0x00, 0x00};

unsigned char Set_THreshold[] = 
{
    0x3b, 0x4f, 0x5d, 0x6e,
    0x09,
    0x05,
    0x01,
    0x00, 0x00,   // RainTHHigh   [7][8]
    0x00, 0x00,   // TiltAngTH    [9][10]
    0x00, 0x00,   // CollisionCoef[11][12]
    0x00          // checkSum     [13]
};

unsigned char Set_recharge_voltage[] = 
{
    0x3b, 0x4f, 0x5d, 0x6e,
    0x07,
    0x05,
    0x02,
    0x00, 0x00,   // ReChargeV [7][8]
    0x00, 0x00,   // FullV     [9][10]
    0x00          // checkSum  [11]
};

// Hardware VER: 4 字节，高位在前，低位在后，最后 checkSum
// 帧格式: 3B 4F 5D 6E | 07 | 05 | 00 | VER[3] VER[2] VER[1] VER[0] | checkSum
unsigned char set_Control_Board_HD_version[] = 
{
    0x3b, 0x4f, 0x5d, 0x6e,
    0x07,
    0x05,
    0x00,
    0x00,         // VER byte3 (最高位) [7]
    0x00,         // VER byte2          [8]
    0x00,         // VER byte1          [9]
    0x00,         // VER byte0 (最低位) [10]
    0x00          // checkSum           [11]
};

unsigned char Read_EEPROM[] = 
{
    0x3b, 0x4f, 0x5d, 0x6e,
    0x03,
    0x05,
    0x03,
    0x00          // checkSum [7]
};

unsigned char MowerOn_command[]  = {0x3b, 0x4f, 0x5d, 0x6e, 0x03, 0x03, 0x01, 0x00};  // [7]=checkSum
unsigned char MowerOff_command[] = {0x3b, 0x4f, 0x5d, 0x6e, 0x03, 0x03, 0x00, 0x00};  // [7]=checkSum



// GetRTC 命令帧（共15字节）：
// [0-5]  固定包头，[6-13] 全0占位，[14] checkSum
unsigned char getrtc_command[] = {0x3b, 0x4f, 0x5d, 0x6e, 0x0a, 0x01,
                                   0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // [6-13] 占位
                                   0x00};                                             // [14] checkSum

// SetRTC 命令帧（共15字节）：
// [0-5]  固定包头
// [6]    hour, [7] min, [8] second, [9] day, [10] month, [11] weekday, [12] year(年份-2000)
// [13]   0x00 预留
// [14]   checkSum
unsigned char setrtc_command[] = {0x3b, 0x4f, 0x5d, 0x6e, 0x0a, 0x06,
                                   0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // [6-12] 运行时填入
                                   0x00,                                       // [13] 预留
                                   0x00};                                      // [14] checkSum


// sleep_command 帧格式（共 120 字节）：
// [0-6]  : 固定帧头  3B 4F 5D 6E 73 00 0F
// [7-118]: 28组 UTC 时间戳，每组4字节，小端序（低字节在前）
//          第i组 [7+i*4] ~ [7+i*4+3] = timer & 0xFF, (timer>>8)&0xFF, (timer>>16)&0xFF, (timer>>24)&0xFF
// [119]  : checkSum（前119字节累加之和的低8位）
//
// 时间戳由 config.ini [sleep_timestamps] 节的 ts_00 ~ ts_27 在运行时填充，
// 数组初始值仅保留帧头，其余字节全部清零。
unsigned char sleep_command[120] =
{
    // [0-6] 固定帧头
    0x3b, 0x4f, 0x5d, 0x6e, 0x73, 0x00, 0x0F,
    // [7-118] 28组 UTC 时间戳（运行时从 config.ini 读取后填入）
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组0  组1
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组2  组3
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组4  组5
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组6  组7
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组8  组9
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组10 组11
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组12 组13
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组14 组15
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组16 组17
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组18 组19
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组20 组21
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组22 组23
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组24 组25
    0x00, 0x00, 0x00, 0x00,  0x00, 0x00, 0x00, 0x00,  // 组26 组27
    // [119] checkSum（运行时计算填写）
    0x00
};


// -------------------------------------------------------
// 运行时可变状态（交互式命令行与工作线程共享）
// -------------------------------------------------------
std::atomic<int>  g_leftVelocity(0);          // 左轮速度（R/min）
std::atomic<int>  g_rightVelocity(0);         // 右轮速度（R/min）
std::atomic<bool> g_autoSend(false);          // 自动发送模式（config.ini 驱动）
std::atomic<bool> g_motorStream(true);        // 周期发送电机速度帧（保活）
std::atomic<bool> g_verbose(false);           // 打印原始收发数据
std::atomic<int>  g_sendIntervalUs(500000);   // 周期发送间隔（微秒）

std::mutex g_txMutex;                         // 帧构造 + 发送互斥（保证整帧原子）
std::mutex g_serialMutex;                     // 串口写入互斥
std::mutex g_printMutex;                      // 终端输出互斥

std::string g_serialPort = "/dev/ttyS6";      // 当前使用的串口
int         g_baudRate   = 115200;            // 当前波特率

// 线程安全的格式化打印（避免多线程输出交叉）
void logPrintf(const char* fmt, ...) {
    std::lock_guard<std::mutex> lk(g_printMutex);
    va_list args;
    va_start(args, fmt);
    vprintf(fmt, args);
    va_end(args);
    fflush(stdout);
}

void signalHandler(int signum) {
    (void)signum;
    // 信号上下文不能加锁或调用 stdio；正常线程负责退出与打印。
    g_signalStop = 1;
}

void SerialPort_1_Init(const char *devicePath, int baudRate) {
    file = open(devicePath, O_RDWR | O_NOCTTY | O_NDELAY);
    printf("open() returned fd = %d\n", file);
    if (file == -1) {
        perror("Failed to open serial port");
        exit(1);
    }

    fcntl(file, F_SETFL, 0);

    struct termios options;
    memset(&options, 0, sizeof(options));

    // 根据配置文件波特率选择对应的 B* 常量
    speed_t speed = B115200;
    switch (baudRate) {
        case 9600:   speed = B9600;   break;
        case 19200:  speed = B19200;  break;
        case 38400:  speed = B38400;  break;
        case 57600:  speed = B57600;  break;
        case 115200: speed = B115200; break;
        case 230400: speed = B230400; break;
        default:
            fprintf(stderr, "[WARN] Unsupported baud rate %d, fallback to 115200\n", baudRate);
            speed = B115200;
            break;
    }

    cfsetispeed(&options, speed);
    cfsetospeed(&options, speed);

    options.c_cflag = speed | CS8 | CREAD | CLOCAL;
    options.c_iflag = 0;
    options.c_oflag = 0;
    options.c_lflag = 0;

    options.c_cc[VMIN]  = 0;
    options.c_cc[VTIME] = 1;

    tcflush(file, TCIOFLUSH);
    if (tcsetattr(file, TCSANOW, &options) != 0) {
        perror("[WARN] tcsetattr failed");
    }
}


unsigned int CalBufferSum(unsigned char *buffer_, size_t len) {
    unsigned int sum = 0;
    for (size_t i = 0; i < len - 1; i++) {
        sum += buffer_[i];
    }
    return sum;
}

// -------------------------------------------------------
// 串口写入（多线程互斥，保证一帧不会被另一帧打断）
// -------------------------------------------------------
bool serialWrite(const unsigned char *data, size_t len) {
    if (file < 0) return false;

    std::lock_guard<std::mutex> lk(g_serialMutex);
    ssize_t ret = write(file, data, len);
    if (ret == -1) {
        logPrintf("[ERROR] write failed: %s\n", strerror(errno));
        return false;
    }
    if (g_verbose.load()) {
        std::string hex;
        char tmp[8];
        for (size_t i = 0; i < len; i++) {
            snprintf(tmp, sizeof(tmp), "%02X ", data[i]);
            hex += tmp;
        }
        logPrintf("[TX] %s\n", hex.c_str());
    }
    return true;
}

// 打印一串十六进制数据
void hexDump(const char *tag, const unsigned char *data, size_t len) {
    std::string hex;
    char tmp[8];
    for (size_t i = 0; i < len; i++) {
        snprintf(tmp, sizeof(tmp), "%02X ", data[i]);
        hex += tmp;
    }
    logPrintf("%s%s\n", tag, hex.c_str());
}

// 可被 quit / Ctrl+C 打断的睡眠；返回 false 表示程序正在退出
bool sleepInterruptible(int microseconds) {
    const int step = 50000;   // 50ms 一小步，保证退出响应速度
    int remain = microseconds;
    while (remain > 0 && isRunning()) {
        int s = (remain > step) ? step : remain;
        usleep(s);
        remain -= s;
    }
    return isRunning();
}

// ============================================================
// 单个命令发送函数
//   —— 交互式命令行与自动发送线程共用同一份实现，行为完全一致
//   —— 每个函数只负责构造一帧并写入串口，不做等待
// ============================================================

// 电机速度帧：3B 4F 5D 6E 09 00 | left(2B) | right(2B) | 01 01 | checkSum
void sendMotorFrame(int left, int right) {
    int l = left;
    int r = right;
    memcpy(motor_buffer + 7, &l, 2);
    memcpy(motor_buffer + 9, &r, 2);
    motor_buffer[13] = (unsigned char)(CalBufferSum(motor_buffer, sizeof(motor_buffer)) & 0xFF);
    serialWrite(motor_buffer, sizeof(motor_buffer));
}

// 查询 PIN 码
void sendPinCodeQuery() {
    pin_code_query_buf[11] = (unsigned char)(CalBufferSum(pin_code_query_buf, sizeof(pin_code_query_buf)) & 0xFF);
    serialWrite(pin_code_query_buf, sizeof(pin_code_query_buf));
}

// 查询割草高度
void sendCutHeightQuery() {
    serialWrite(cut_height_query_buf, sizeof(cut_height_query_buf));
}

// 设置割草高度：byte[7]=height，byte[11]=checkSum
void sendCutHeightSet(int height) {
    cut_height_set_buf[7]  = (unsigned char)height;
    cut_height_set_buf[11] = (unsigned char)(CalBufferSum(cut_height_set_buf, sizeof(cut_height_set_buf)) & 0xFF);
    serialWrite(cut_height_set_buf, sizeof(cut_height_set_buf));
}

// 关闭报警
void sendAlarmOff() {
    serialWrite(cmd_alarm_off, sizeof(cmd_alarm_off));
}

// 设置阈值：雨量 / 倾角 / 碰撞系数
void sendThresholds(int rainTHHigh, int tiltAngTH, int collisionCoef) {
    Set_THreshold[7]  = (unsigned char)((rainTHHigh >> 8) & 0xFF);
    Set_THreshold[8]  = (unsigned char)( rainTHHigh       & 0xFF);
    Set_THreshold[9]  = (unsigned char)((tiltAngTH >> 8)  & 0xFF);
    Set_THreshold[10] = (unsigned char)( tiltAngTH        & 0xFF);
    Set_THreshold[11] = (unsigned char)((collisionCoef >> 8) & 0xFF);
    Set_THreshold[12] = (unsigned char)( collisionCoef       & 0xFF);
    Set_THreshold[13] = (unsigned char)(CalBufferSum(Set_THreshold, sizeof(Set_THreshold)) & 0xFF);
    serialWrite(Set_THreshold, sizeof(Set_THreshold));
}

// 设置回充 / 满电电压
void sendRechargeVoltage(int reChargeV, int fullV) {
    Set_recharge_voltage[7]  = (unsigned char)((reChargeV >> 8) & 0xFF);
    Set_recharge_voltage[8]  = (unsigned char)( reChargeV       & 0xFF);
    Set_recharge_voltage[9]  = (unsigned char)((fullV     >> 8) & 0xFF);
    Set_recharge_voltage[10] = (unsigned char)( fullV           & 0xFF);
    Set_recharge_voltage[11] = (unsigned char)(CalBufferSum(Set_recharge_voltage, sizeof(Set_recharge_voltage)) & 0xFF);
    serialWrite(Set_recharge_voltage, sizeof(Set_recharge_voltage));
}

// 设置控制板硬件版本（4 字节，高字节在前）
void sendHdVersion(unsigned int ver) {
    set_Control_Board_HD_version[7]  = (unsigned char)((ver >> 24) & 0xFF);
    set_Control_Board_HD_version[8]  = (unsigned char)((ver >> 16) & 0xFF);
    set_Control_Board_HD_version[9]  = (unsigned char)((ver >>  8) & 0xFF);
    set_Control_Board_HD_version[10] = (unsigned char)( ver        & 0xFF);
    set_Control_Board_HD_version[11] =
        (unsigned char)(CalBufferSum(set_Control_Board_HD_version, sizeof(set_Control_Board_HD_version)) & 0xFF);
    serialWrite(set_Control_Board_HD_version, sizeof(set_Control_Board_HD_version));
}

// 割草电机开 / 关
void sendMowerOn() {
    MowerOn_command[7] = (unsigned char)(CalBufferSum(MowerOn_command, sizeof(MowerOn_command)) & 0xFF);
    serialWrite(MowerOn_command, sizeof(MowerOn_command));
}

void sendMowerOff() {
    MowerOff_command[7] = (unsigned char)(CalBufferSum(MowerOff_command, sizeof(MowerOff_command)) & 0xFF);
    serialWrite(MowerOff_command, sizeof(MowerOff_command));
}

// 读取 RTC
void sendGetRtc() {
    getrtc_command[14] = (unsigned char)(CalBufferSum(getrtc_command, sizeof(getrtc_command)) & 0xFF);
    serialWrite(getrtc_command, sizeof(getrtc_command));
}

// 用本机本地时间设置 RTC
void sendSetRtc() {
    time_t now = time(nullptr);
    struct tm *lt = localtime(&now);

    setrtc_command[6]  = (unsigned char)lt->tm_hour;
    setrtc_command[7]  = (unsigned char)lt->tm_min;
    setrtc_command[8]  = (unsigned char)lt->tm_sec;
    setrtc_command[9]  = (unsigned char)lt->tm_mday;
    setrtc_command[10] = (unsigned char)(lt->tm_mon + 1);            // tm_mon: 0-11
    setrtc_command[11] = (unsigned char)lt->tm_wday;                 // 0=Sunday
    setrtc_command[12] = (unsigned char)(lt->tm_year + 1900 - 2000); // 年份-2000
    setrtc_command[14] = (unsigned char)(CalBufferSum(setrtc_command, sizeof(setrtc_command)) & 0xFF);
    serialWrite(setrtc_command, sizeof(setrtc_command));

    logPrintf("[SET RTC] %04d-%02d-%02d %02d:%02d:%02d weekday=%d year_field=%d\n",
              lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday,
              lt->tm_hour, lt->tm_min, lt->tm_sec, lt->tm_wday, setrtc_command[12]);
}

// 读取 EEPROM
void sendReadEeprom() {
    Read_EEPROM[7] = (unsigned char)(CalBufferSum(Read_EEPROM, sizeof(Read_EEPROM)) & 0xFF);
    serialWrite(Read_EEPROM, sizeof(Read_EEPROM));
}

// 传感器开关：byte[7] bit3=lift、bit2=rain、bit1=flip、bit0=tilt
// 与其他发送函数相同，由调用方持有 g_txMutex。
void sendSensorCommand(int lift, int rain, int flip, int tilt) {
    sensor_command[7] = (unsigned char)((lift << 3) | (rain << 2) | (flip << 1) | tilt);
    sensor_command[8] = (unsigned char)(CalBufferSum(sensor_command, sizeof(sensor_command)) & 0xFF);
    serialWrite(sensor_command, sizeof(sensor_command));
}

// 休眠时间表：28 组 UTC 时间戳取自 config.ini [sleep_timestamps] ts_00 ~ ts_27
void sendSleepCommand() {
    static const char *ts_keys[28] = {
        "ts_00","ts_01","ts_02","ts_03","ts_04","ts_05","ts_06","ts_07",
        "ts_08","ts_09","ts_10","ts_11","ts_12","ts_13","ts_14","ts_15",
        "ts_16","ts_17","ts_18","ts_19","ts_20","ts_21","ts_22","ts_23",
        "ts_24","ts_25","ts_26","ts_27"
    };
    for (int n = 0; n < 28; n++) {
        uint32_t timer = (uint32_t)g_cfg.getInt("sleep_timestamps", ts_keys[n], 0);
        int base = 7 + n * 4;
        sleep_command[base]     = (uint8_t)( timer        & 0xFF);
        sleep_command[base + 1] = (uint8_t)((timer >> 8)  & 0xFF);
        sleep_command[base + 2] = (uint8_t)((timer >> 16) & 0xFF);
        sleep_command[base + 3] = (uint8_t)((timer >> 24) & 0xFF);
    }
    sleep_command[119] = (uint8_t)(CalBufferSum(sleep_command, sizeof(sleep_command)) & 0xFF);
    serialWrite(sleep_command, sizeof(sleep_command));
}

// 发送任意原始字节
void sendRawBytes(const std::vector<unsigned char> &bytes) {
    if (bytes.empty()) return;
    serialWrite(bytes.data(), bytes.size());
}

// ---------------------------------------------------------
// 电机保活线程：周期性发送当前速度帧（stream off 时停止）
// ---------------------------------------------------------
void motor_loop() {
    while (isRunning()) {
        const int interval = g_sendIntervalUs.load();
        if (g_motorStream.load()) {
            std::lock_guard<std::mutex> lk(g_txMutex);
            // 自动模式由自动线程在加载最新配置后发送轮速。
            if (!g_autoSend.load() && isRunning()) {
                sendMotorFrame(g_leftVelocity.load(), g_rightVelocity.load());
            }
        }
        if (!sleepInterruptible(interval)) break;
    }
}

// ---------------------------------------------------------
// 自动发送线程：按 config.ini 内容周期发送（auto on 时生效）
//
// 统一规则：
//   值 == 65535 (PARAM_DISABLED) → 不发送该命令
//   值 != 65535                  → 发送
// ---------------------------------------------------------
void auto_send_loop() {
    while (isRunning()) {

        if (!g_autoSend.load()) {
            sleepInterruptible(50000);   // 空闲等待 50ms，等待 "auto on"
            continue;
        }

        const int sendInterval = g_sendIntervalUs.load();

        // 配置加载、读取、轮速更新与发送共用一把锁，避免交互线程并发访问。
        std::unique_lock<std::mutex> txLock(g_txMutex);
        if (!isRunning()) break;
        if (!g_autoSend.load()) continue;

        // 每个发送周期重新读取 config.ini，运行期间改配置即可生效
        g_cfg.load("config.ini");
        g_leftVelocity  = g_cfg.getInt("motor", "left_velocity", 0);
        g_rightVelocity = g_cfg.getInt("motor", "right_velocity", 0);
        // 本周期立即发送新轮速，避免等待保活线程的下一个周期。
        if (g_motorStream.load()) {
            sendMotorFrame(g_leftVelocity.load(), g_rightVelocity.load());
        }

        // [commands] — 纯命令型
        const int pin_code_query     = g_cfg.getInt("commands", "pin_code_query",     PARAM_DISABLED);
        const int cut_height_query   = g_cfg.getInt("commands", "cut_height_query",   PARAM_DISABLED);
        const int cut_height_set     = g_cfg.getInt("commands", "cut_height_set",     PARAM_DISABLED);
        const int alarm_off          = g_cfg.getInt("commands", "alarm_off",          PARAM_DISABLED);
        const int read_eeprom        = g_cfg.getInt("commands", "read_eeprom",        PARAM_DISABLED);
        const int mower_on           = g_cfg.getInt("commands", "mower_on",           PARAM_DISABLED);
        const int mower_off          = g_cfg.getInt("commands", "mower_off",          PARAM_DISABLED);
        const int get_rtc            = g_cfg.getInt("commands", "get_rtc",            PARAM_DISABLED);
        const int set_rtc            = g_cfg.getInt("commands", "set_rtc",            PARAM_DISABLED);
        const int send_sleep_command = g_cfg.getInt("commands", "sleep_command",      PARAM_DISABLED);

        // [sensor]
        const int sensor_lift = g_cfg.getInt("sensor", "lift", 0);
        const int sensor_rain = g_cfg.getInt("sensor", "rain", 0);
        const int sensor_flip = g_cfg.getInt("sensor", "flip", 0);
        const int sensor_tilt = g_cfg.getInt("sensor", "tilt", 0);


        // [thresholds] — 带值型，int: 65535=不发送, 0~65534=发送
        const int RainTHHigh    = (int)g_cfg.getFloat("thresholds", "RainTHHigh",    (float)PARAM_DISABLED);
        const int TiltAngTH     = (int)g_cfg.getFloat("thresholds", "TiltAngTH",     (float)PARAM_DISABLED);
        const int CollisionCoef = (int)g_cfg.getFloat("thresholds", "CollisionCoef", (float)PARAM_DISABLED);
        const int ReChargeV     = g_cfg.getInt("voltage", "ReChargeV", PARAM_DISABLED);
        const int FullV         = g_cfg.getInt("voltage", "FullV",     PARAM_DISABLED);

        const int Hardware_VER_raw = g_cfg.getInt("version", "Hardware_VER", PARAM_DISABLED);
        const unsigned int Hardware_VER = (unsigned int)Hardware_VER_raw;

        // 推导各组命令的发送开关
        const int doSetTH      = (RainTHHigh != PARAM_DISABLED || TiltAngTH != PARAM_DISABLED ||
                                  CollisionCoef != PARAM_DISABLED) ? 1 : 0;
        const int doSetVoltage = (ReChargeV != PARAM_DISABLED || FullV != PARAM_DISABLED) ? 1 : 0;
        const int doSetHdVer   = (Hardware_VER_raw != PARAM_DISABLED) ? 1 : 0;

        if (g_verbose.load()) {
            logPrintf("\n========== AUTO CYCLE ==========\n");
            logPrintf("  [motor]     left=%d  right=%d\n", g_leftVelocity.load(), g_rightVelocity.load());
            logPrintf("  [commands]  pin=%d  cut_query=%d  cut_set=%d  alarm_off=%d  eeprom=%d\n",
                      pin_code_query, cut_height_query, cut_height_set, alarm_off, read_eeprom);
            logPrintf("  [thresholds] RainTHHigh=%d  TiltAngTH=%d  CollisionCoef=%d -> send=%d\n",
                      RainTHHigh, TiltAngTH, CollisionCoef, doSetTH);
            logPrintf("  [voltage]   ReChargeV=%d  FullV=%d -> send=%d\n", ReChargeV, FullV, doSetVoltage);
            logPrintf("  [version]   Hardware_VER=0x%08X -> send=%d\n", Hardware_VER, doSetHdVer);
            logPrintf("================================\n\n");
        }

        // 本轮配置与所有发送都在同一临界区内。

        if (pin_code_query   != PARAM_DISABLED) sendPinCodeQuery();
        if (cut_height_query != PARAM_DISABLED) sendCutHeightQuery();
        if (cut_height_set   != PARAM_DISABLED) sendCutHeightSet(cut_height_set);
        if (alarm_off        != PARAM_DISABLED) sendAlarmOff();
        if (read_eeprom      != PARAM_DISABLED) sendReadEeprom();
        if (mower_on         != PARAM_DISABLED) sendMowerOn();
        if (mower_off        != PARAM_DISABLED) sendMowerOff();
        if (get_rtc          != PARAM_DISABLED) sendGetRtc();
        if (set_rtc          != PARAM_DISABLED) sendSetRtc();

        if (doSetTH) {
            sendThresholds((RainTHHigh    != PARAM_DISABLED) ? RainTHHigh    : 0,
                           (TiltAngTH     != PARAM_DISABLED) ? TiltAngTH     : 0,
                           (CollisionCoef != PARAM_DISABLED) ? CollisionCoef : 0);
        }
        if (doSetVoltage) {
            sendRechargeVoltage((ReChargeV != PARAM_DISABLED) ? ReChargeV : 0,
                                (FullV     != PARAM_DISABLED) ? FullV     : 0);
        }
        if (doSetHdVer)   sendHdVersion(Hardware_VER);
        sendSensorCommand(sensor_lift, sensor_rain, sensor_flip, sensor_tilt);
        if (send_sleep_command != PARAM_DISABLED) sendSleepCommand();

        txLock.unlock();   // 发送完成即可释放，睡眠期间不占用发送锁

        if (!sleepInterruptible(sendInterval)) break;
    }
}


// ---------------------------------------------------------
// 接收线程：基于滑窗扫描与擦除，寻找 3C 86 帧尾
// ---------------------------------------------------------
void receive_loop() {
    unsigned char responseBuffer[1024];

    while (isRunning()) {
        // 用 poll 带超时等待数据：即使串口处于阻塞模式，quit 也能及时退出
        struct pollfd pfd;
        pfd.fd     = file;
        pfd.events = POLLIN;
        int pr = poll(&pfd, 1, 100);      // 100ms 超时

        if (pr < 0) {
            if (errno == EINTR) continue;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        if (pr == 0) continue;            // 超时无数据，回到循环检查 running

        int bytesRead = read(file, responseBuffer, sizeof(responseBuffer));

        if (bytesRead <= 0) {
            if (bytesRead < 0 && (errno == EAGAIN || errno == EINTR)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            continue;
        }

        if (g_verbose.load()) {
            logPrintf("read ret=%d\n", bytesRead);
            hexDump("[RAW RECEIVE] ", responseBuffer, (size_t)bytesRead);
        }

        // 1. 将本次读取到的所有数据推入队列尾部
        for (int k = 0; k < bytesRead; k++) {
            rev_buffer.push_back(responseBuffer[k]);
        }

        // 2. 滑动窗口扫描：寻找 0x3C 0x86
        size_t i = 0;
        while (rev_buffer.size() >= 2 && i < (rev_buffer.size() - 1)) {

            if (rev_buffer[i] == 0x3c && rev_buffer[i + 1] == 0x86) {

                size_t frame_len = i + 2;

                buffer.clear();
                buffer.reserve(i);
                for (size_t j = 0; j < i; j++) {
                    buffer.push_back(rev_buffer[j]);
                }

                {
                    std::string hex;
                    char tmp[8];
                    for (size_t j = 0; j < buffer.size(); j++) {
                        snprintf(tmp, sizeof(tmp), "%02X ", buffer[j]);
                        hex += tmp;
                    }
                    logPrintf("[VALID PACKET] size=%zu | Content: %s3C 86\n", buffer.size() + 2, hex.c_str());
                }

                // ===== 数据解析阶段 =====
                if (buffer.size() >= 4) {

                    // datatype = 0x03 speed/imu/yaw
                    if (buffer[1] == 0x03) {
                        if (buffer.size() >= 32) {
                            int32_t left_rpm_raw =
                                (int32_t)buffer[2] | ((int32_t)buffer[3] << 8) |
                                ((int32_t)buffer[4] << 16) | ((int32_t)buffer[5] << 24);

                            int32_t right_rpm_raw =
                                (int32_t)buffer[6] | ((int32_t)buffer[7] << 8) |
                                ((int32_t)buffer[8] << 16) | ((int32_t)buffer[9] << 24);

                            logPrintf("Left RPM: %d  Right RPM: %d\n", left_rpm_raw, right_rpm_raw);

                            uint32_t raw_bits =
                                (uint32_t)buffer[27] | ((uint32_t)buffer[28] << 8) |
                                ((uint32_t)buffer[29] << 16) | ((uint32_t)buffer[30] << 24);

                            float f_yaw;
                            std::memcpy(&f_yaw, &raw_bits, sizeof(float));
                            logPrintf("Yaw: %.4f\n", f_yaw);
                        }
                    }
                    // datatype = 0x07 cut height
                    else if (buffer[1] == 0x07) {
                        // cut height logic
                    }
                    // datatype = 0x05 pin code
                    else if (buffer[1] == 0x05) {
                        // pin code logic
                    }
                    // datatype = 0x06 version
                    else if (buffer[1] == 0x06) {
                        logPrintf("Version\n");
                    }
                    // datatype = 0x08 System Thresholds
                    else if (buffer[1] == 0x08) {
                        if (buffer.size() >= 16) {
                            int RainTHHigh_r    = ((int)buffer[2] << 8) | (int)buffer[3];
                            int TiltAngTH_r     = ((int)buffer[4] << 8) | (int)buffer[5];
                            int CollisionCoef_r = ((int)buffer[6] << 8) | (int)buffer[7];
                            int ReChargeV_r     = ((int)buffer[8] << 8) | (int)buffer[9];
                            int FullV_r         = ((int)buffer[10] << 8) | (int)buffer[11];
                            unsigned int Hardware_VER_r =
                                ((unsigned int)buffer[12] << 24) | ((unsigned int)buffer[13] << 16) |
                                ((unsigned int)buffer[14] <<  8) |  (unsigned int)buffer[15];

                            logPrintf("RainTHHigh: %d  TiltAngTH: %d  CollisionCoef: %d\n",
                                      RainTHHigh_r, TiltAngTH_r, CollisionCoef_r);
                            logPrintf("ReChargeV: %d  FullV: %d\n", ReChargeV_r, FullV_r);
                            logPrintf("Hardware_VER: 0x%08X\n", Hardware_VER_r);
                        }
                    } else {
                        logPrintf("[UNKNOWN DATATYPE]: 0x%02X\n", buffer[1]);
                    }
                }

                // ===== 核心修改：安全擦除 =====
                rev_buffer.erase(rev_buffer.begin(), rev_buffer.begin() + frame_len);
                i = 0;
                continue;
            }

            i++;
        }

        // 3. 异常兜底保护
        while (rev_buffer.size() >= 256) {
            rev_buffer.pop_front();
        }
    }
}


// ==========================================================
//                    交互式命令行
// ==========================================================

std::string toLowerStr(std::string s) {
    for (size_t i = 0; i < s.size(); i++) {
        s[i] = (char)tolower((unsigned char)s[i]);
    }
    return s;
}

// "on"/"1"/"yes"/"true" 视为开
bool isOn(const std::string &v) {
    std::string s = toLowerStr(v);
    return (s == "on" || s == "1" || s == "yes" || s == "true");
}

void printHelp() {
    std::lock_guard<std::mutex> lk(g_printMutex);
    printf(
        "\n===================== 可用命令 =====================\n"
        "  [电机速度]\n"
        "    motor <left> <right>     设置左右轮速度并立即发送，例: motor 100 -100\n"
        "    stop                     左右轮速度清零（停止）\n"
        "  [下位机控制命令]\n"
        "    mower_on / mower_off     割草电机开 / 关\n"
        "    alarm_off                关闭报警\n"
        "    cut_height_query         查询割草高度\n"
        "    cut_height_set <n>       设置割草高度，例: cut_height_set 40\n"
        "    pin_code_query           查询 PIN 码\n"
        "    read_eeprom              读取 EEPROM\n"
        "    threshold <rain> <tilt> <coef>   设置雨量/倾角/碰撞阈值\n"
        "    voltage <recharge> <full>        设置回充电压/满电电压\n"
        "    hdver <hex>              设置控制板硬件版本，例: hdver 0x01020304\n"
        "    get_rtc / set_rtc        读取 RTC / 用本机时间设置 RTC\n"
        "    sleep                    发送休眠时间表（时间戳取自 config.ini）\n"
        "    raw <hex bytes>          发送任意原始字节，例: raw 3B 4F 5D 6E 03 03 01 00\n"
        "  [运行控制]\n"
        "    show | status            显示当前运行状态\n"
        "    reload                   重新读取 config.ini\n"
        "    auto on|off              定时自动发送（config.ini 驱动）开关\n"
        "    stream on|off            周期发送电机速度帧开关（默认 on）\n"
        "    verbose on|off           打印原始收发数据开关\n"
        "    interval <us>            设置周期发送间隔（微秒）\n"
        "    help | ?                 显示本帮助\n"
        "    quit | exit | q          退出程序\n"
        "===================================================\n\n");
    fflush(stdout);
}

void printStatus() {
    std::lock_guard<std::mutex> lk(g_printMutex);
    printf("\n--------------------- 运行状态 ---------------------\n");
    printf("  串口              : %s @ %d bps\n", g_serialPort.c_str(), g_baudRate);
    printf("  左右轮速度        : %d / %d (R/min)\n", g_leftVelocity.load(), g_rightVelocity.load());
    printf("  周期发送间隔      : %d us\n", g_sendIntervalUs.load());
    printf("  auto  自动发送    : %s\n", g_autoSend.load() ? "on" : "off");
    printf("  stream 电机帧周期 : %s\n", g_motorStream.load() ? "on" : "off");
    printf("  verbose 原始打印  : %s\n", g_verbose.load() ? "on" : "off");
    printf("  config.ini        : serial_port=%s baud_rate=%d send_interval_us=%d\n",
           g_cfg.getString("system", "serial_port", "-").c_str(),
           g_cfg.getInt("system", "baud_rate", 0),
           g_cfg.getInt("system", "send_interval_us", 0));
    printf("---------------------------------------------------\n\n");
    fflush(stdout);
}

// 解析十六进制字节串（支持 "3B 4F" / "3B4F" / "0x3B,0x4F" 等写法）
bool parseHexBytes(std::istringstream &iss, std::vector<unsigned char> &out) {
    std::string tok;
    while (iss >> tok) {
        if (tok.size() > 2 && tok[0] == '0' && (tok[1] == 'x' || tok[1] == 'X')) {
            tok = tok.substr(2);
        }

        std::string h;
        for (size_t i = 0; i < tok.size(); i++) {
            char c = tok[i];
            if (isxdigit((unsigned char)c))                        h.push_back(c);
            else if (c == ',' || c == ':' || c == '-')             continue;
            else                                                   return false;
        }
        if (h.empty() || (h.size() % 2) != 0) return false;

        for (size_t i = 0; i + 1 < h.size(); i += 2) {
            out.push_back((unsigned char)strtol(h.substr(i, 2).c_str(), nullptr, 16));
        }
    }
    return !out.empty();
}

// 直接读取 stdin，避免 getline 阻塞或 iostream 预读导致 poll 漏掉管道命令。
// 即使 SIGINT 被工作线程接收，也能在 100ms 内停止等待输入。
bool readCommandLine(std::string &line) {
    line.clear();
    while (isRunning()) {
        struct pollfd pfd;
        pfd.fd = STDIN_FILENO;
        pfd.events = POLLIN;
        int result = poll(&pfd, 1, 100);
        if (result < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (result == 0) continue;
        if (pfd.revents & (POLLERR | POLLNVAL)) return false;
        if (!(pfd.revents & (POLLIN | POLLHUP))) continue;
        if (!isRunning()) return false;
        char ch;
        ssize_t count = read(STDIN_FILENO, &ch, 1);
        if (count == 0) return !line.empty();
        if (count < 0) {
            if (errno == EINTR || errno == EAGAIN) continue;
            return false;
        }
        if (ch == '\n') return true;
        line.push_back(ch);
    }
    return false;
}

void command_loop() {
    logPrintf("[INFO] 交互模式已启动：输入 help 查看命令列表，输入 quit 退出程序。\n");

    std::string line;
    while (isRunning()) {

        {
            std::lock_guard<std::mutex> lk(g_printMutex);
            printf("> ");
            fflush(stdout);
        }

        if (!readCommandLine(line)) {
            if (g_signalStop) {
                logPrintf("\n[Signal] Ctrl+C detected, stopping...\n");
            } else {
                logPrintf("\n[INFO] 输入已结束或读取失败，退出程序。\n");
            }
            running = false;
            break;
        }

        std::istringstream iss(line);
        std::string cmd;
        if (!(iss >> cmd)) continue;          // 空行
        cmd = toLowerStr(cmd);

        // 命令执行期间持有发送锁：保证整帧构造 + 发送原子，且不与自动发送交叉
        std::lock_guard<std::mutex> txLock(g_txMutex);
        if (!isRunning()) break;

        // ---------------- 退出 ----------------
        if (cmd == "quit" || cmd == "exit" || cmd == "q") {
            logPrintf("[INFO] 收到 quit，正在退出...\n");
            running = false;
            break;
        }
        // ---------------- 帮助 / 状态 ----------------
        else if (cmd == "help" || cmd == "h" || cmd == "?") {
            printHelp();
        }
        else if (cmd == "show" || cmd == "status") {
            printStatus();
        }
        // ---------------- 电机速度 ----------------
        else if (cmd == "motor" || cmd == "speed") {
            int l = 0, r = 0;
            if (iss >> l >> r) {
                g_leftVelocity  = l;
                g_rightVelocity = r;
                sendMotorFrame(l, r);
                hexDump("[TX] motor: ", motor_buffer, sizeof(motor_buffer));
                logPrintf("[OK] 左轮=%d 右轮=%d (R/min)\n", l, r);
            } else {
                logPrintf("[ERR] 用法: motor <left> <right>   例: motor 100 -100\n");
            }
        }
        else if (cmd == "stop") {
            g_leftVelocity  = 0;
            g_rightVelocity = 0;
            sendMotorFrame(0, 0);
            hexDump("[TX] motor: ", motor_buffer, sizeof(motor_buffer));
            logPrintf("[OK] 电机已停止\n");
        }
        // ---------------- 下位机命令 ----------------
        else if (cmd == "mower_on") {
            sendMowerOn();
            hexDump("[TX] mower_on: ", MowerOn_command, sizeof(MowerOn_command));
            logPrintf("[OK] 割草电机开启命令已发送\n");
        }
        else if (cmd == "mower_off") {
            sendMowerOff();
            hexDump("[TX] mower_off: ", MowerOff_command, sizeof(MowerOff_command));
            logPrintf("[OK] 割草电机关闭命令已发送\n");
        }
        else if (cmd == "alarm_off") {
            sendAlarmOff();
            hexDump("[TX] alarm_off: ", cmd_alarm_off, sizeof(cmd_alarm_off));
            logPrintf("[OK] 关闭报警命令已发送\n");
        }
        else if (cmd == "cut_height_query") {
            sendCutHeightQuery();
            hexDump("[TX] cut_height_query: ", cut_height_query_buf, sizeof(cut_height_query_buf));
            logPrintf("[OK] 割草高度查询已发送\n");
        }
        else if (cmd == "cut_height_set") {
            int h = 0;
            if (iss >> h) {
                if (h < 0 || h > 255) {
                    logPrintf("[ERR] 割草高度范围 0~255\n");
                } else {
                    sendCutHeightSet(h);
                    hexDump("[TX] cut_height_set: ", cut_height_set_buf, sizeof(cut_height_set_buf));
                    logPrintf("[OK] 割草高度设置为 %d\n", h);
                }
            } else {
                logPrintf("[ERR] 用法: cut_height_set <n>\n");
            }
        }
        else if (cmd == "pin_code_query" || cmd == "pin_code") {
            sendPinCodeQuery();
            hexDump("[TX] pin_code_query: ", pin_code_query_buf, sizeof(pin_code_query_buf));
            logPrintf("[OK] PIN 码查询已发送\n");
        }
        else if (cmd == "read_eeprom" || cmd == "eeprom") {
            sendReadEeprom();
            hexDump("[TX] read_eeprom: ", Read_EEPROM, sizeof(Read_EEPROM));
            logPrintf("[OK] 读取 EEPROM 命令已发送\n");
        }
        else if (cmd == "threshold") {
            int rain = 0, tilt = 0, coef = 0;
            if (iss >> rain >> tilt >> coef) {
                sendThresholds(rain, tilt, coef);
                hexDump("[TX] threshold: ", Set_THreshold, sizeof(Set_THreshold));
                logPrintf("[OK] 阈值: RainTHHigh=%d TiltAngTH=%d CollisionCoef=%d\n", rain, tilt, coef);
            } else {
                logPrintf("[ERR] 用法: threshold <rain> <tilt> <coef>\n");
            }
        }
        else if (cmd == "voltage") {
            int rcv = 0, fv = 0;
            if (iss >> rcv >> fv) {
                sendRechargeVoltage(rcv, fv);
                hexDump("[TX] voltage: ", Set_recharge_voltage, sizeof(Set_recharge_voltage));
                logPrintf("[OK] 电压: ReChargeV=%d FullV=%d\n", rcv, fv);
            } else {
                logPrintf("[ERR] 用法: voltage <recharge> <full>\n");
            }
        }
        else if (cmd == "hdver") {
            std::string tok;
            if (iss >> tok) {
                unsigned int ver = (unsigned int)strtoul(tok.c_str(), nullptr, 0);
                sendHdVersion(ver);
                hexDump("[TX] hdver: ", set_Control_Board_HD_version, sizeof(set_Control_Board_HD_version));
                logPrintf("[OK] Hardware_VER = 0x%08X\n", ver);
            } else {
                logPrintf("[ERR] 用法: hdver <hex>   例: hdver 0x01020304\n");
            }
        }
        else if (cmd == "get_rtc") {
            sendGetRtc();
            hexDump("[TX] get_rtc: ", getrtc_command, sizeof(getrtc_command));
            logPrintf("[OK] RTC 读取命令已发送\n");
        }
        else if (cmd == "set_rtc") {
            sendSetRtc();
            hexDump("[TX] set_rtc: ", setrtc_command, sizeof(setrtc_command));
            logPrintf("[OK] RTC 设置命令已发送\n");
        }
        else if (cmd == "sleep") {
            sendSleepCommand();
            hexDump("[TX] sleep: ", sleep_command, sizeof(sleep_command));
            logPrintf("[OK] 休眠时间表已发送\n");
        }
        else if (cmd == "raw") {
            std::vector<unsigned char> bytes;
            if (parseHexBytes(iss, bytes)) {
                sendRawBytes(bytes);
                hexDump("[TX] raw: ", bytes.data(), bytes.size());
                logPrintf("[OK] 已发送 %zu 字节\n", bytes.size());
            } else {
                logPrintf("[ERR] 用法: raw <hex bytes>   例: raw 3B 4F 5D 6E 03 03 01 00\n");
            }
        }
        // ---------------- 运行控制 ----------------
        else if (cmd == "auto") {
            std::string v;
            if (iss >> v) {
                g_autoSend = isOn(v);
                logPrintf("[OK] 自动发送 auto = %s\n", g_autoSend.load() ? "on" : "off");
            } else {
                logPrintf("[ERR] 用法: auto on|off\n");
            }
        }
        else if (cmd == "stream") {
            std::string v;
            if (iss >> v) {
                g_motorStream = isOn(v);
                logPrintf("[OK] 电机帧周期发送 stream = %s\n", g_motorStream.load() ? "on" : "off");
            } else {
                logPrintf("[ERR] 用法: stream on|off\n");
            }
        }
        else if (cmd == "verbose") {
            std::string v;
            if (iss >> v) {
                g_verbose = isOn(v);
                logPrintf("[OK] 原始数据打印 verbose = %s\n", g_verbose.load() ? "on" : "off");
            } else {
                logPrintf("[ERR] 用法: verbose on|off\n");
            }
        }
        else if (cmd == "interval") {
            int us = 0;
            if ((iss >> us) && us > 0) {
                g_sendIntervalUs = us;
                logPrintf("[OK] 周期发送间隔 = %d us\n", us);
            } else {
                logPrintf("[ERR] 用法: interval <us>   例: interval 500000\n");
            }
        }
        else if (cmd == "reload") {
            if (g_cfg.load("config.ini")) {
                g_sendIntervalUs = g_cfg.getInt("system", "send_interval_us", g_sendIntervalUs.load());
                g_leftVelocity   = g_cfg.getInt("motor", "left_velocity",  0);
                g_rightVelocity  = g_cfg.getInt("motor", "right_velocity", 0);
                logPrintf("[OK] config.ini 已重新加载: interval=%dus left=%d right=%d\n",
                          g_sendIntervalUs.load(), g_leftVelocity.load(), g_rightVelocity.load());
            } else {
                logPrintf("[ERR] 无法打开 config.ini\n");
            }
        }
        else {
            logPrintf("[ERR] 未知命令: %s（输入 help 查看命令列表）\n", cmd.c_str());
        }
    }
}


int main(int argc, char *argv[]) {

    // ----------------------------------------------------------
    // 1. 加载 config.ini（与可执行文件同目录）
    // ----------------------------------------------------------
    const std::string cfgPath = "config.ini";
    if (!g_cfg.load(cfgPath)) {
        fprintf(stderr, "[ERROR] Cannot open config.ini at '%s'\n", cfgPath.c_str());
        fprintf(stderr, "        Please put config.ini in the same directory as the executable.\n");
        return 1;
    }
    printf("[INFO] Loaded config: %s\n", cfgPath.c_str());

    // ----------------------------------------------------------
    // 2. 从 config.ini 读取系统参数
    // ----------------------------------------------------------
    g_serialPort     = g_cfg.getString("system", "serial_port", "/dev/ttyS6");
    g_baudRate       = g_cfg.getInt   ("system", "baud_rate",    115200);
    g_sendIntervalUs = g_cfg.getInt   ("system", "send_interval_us", 500000);
    g_autoSend       = (g_cfg.getInt  ("system", "auto_send", 0) != 0);
    g_verbose        = (g_cfg.getInt  ("system", "verbose",   0) != 0);
    g_leftVelocity   = g_cfg.getInt   ("motor",  "left_velocity",  0);
    g_rightVelocity  = g_cfg.getInt   ("motor",  "right_velocity", 0);

    // ----------------------------------------------------------
    // 3. 命令行覆盖（兼容旧用法）
    //    ./TEST_COMMUNICATION [串口] [波特率] [发送间隔us]
    // ----------------------------------------------------------
    if (argc >= 2) g_serialPort     = argv[1];
    if (argc >= 3) g_baudRate       = atoi(argv[2]);
    if (argc >= 4) g_sendIntervalUs = atoi(argv[3]);

    logPrintf("[INFO] 串口=%s 波特率=%d 间隔=%dus auto=%s verbose=%s\n",
              g_serialPort.c_str(), g_baudRate, g_sendIntervalUs.load(),
              g_autoSend.load() ? "on" : "off", g_verbose.load() ? "on" : "off");

    signal(SIGINT, signalHandler);

    SerialPort_1_Init(g_serialPort.c_str(), g_baudRate);

    std::thread receiver(receive_loop);
    std::thread motor(motor_loop);
    std::thread autoSender(auto_send_loop);

    // ----------------------------------------------------------
    // 4. 主线程：交互式命令行（输入 quit 退出）
    // ----------------------------------------------------------
    command_loop();

    running = false;
    receiver.join();
    motor.join();
    autoSender.join();

    if (file >= 0) close(file);

    logPrintf("[INFO] 串口已关闭，程序退出。\n");

    return 0;
}


// ./TEST_COMMUNICATION    ← 交互式运行，输入 help 查看命令，quit 退出
// ./TEST_COMMUNICATION /dev/ttyS6 115200 500000   ← 命令行覆盖串口/波特率/间隔

// 时间同步
// sudo systemctl restart systemd-timesyncd
// sudo systemctl stop systemd-timesyncd
// sudo systemctl start systemd-timesyncd

// sudo systemctl stop xiaoyu.service
// sudo systemctl disable xiaoyu.service

// scp -r /home/linaro/TestCommunication/TEST_COMMUNICATION linaro@10.31.244.6:/home/linaro/TestCommunication/
// scp -r /home/linaro/TestCommunication linaro@10.31.244.11:/home/linaro/

// git add *
// git commit -m
// git push
