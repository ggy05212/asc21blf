#include <cstdint>
#include <fstream>
#include <vector>
#include <string>
#include <sstream>
#include <QDebug>
#include <iostream>
#include <cstring>
#ifdef _WIN32
#include <windows.h> // 用于设置控制台编码
#endif

// BLF结构体定义（小端序）
#pragma pack(push, 1)
struct BLF_FileHeader {
    uint32_t signature;       // 固定为0x424C4630 ("BLF0")
    uint32_t headerSize;      // 头大小（64）
    uint32_t headerVersion;   // 版本（1）
    uint32_t fileSize;        // 文件总大小
    uint64_t startTime;       // 起始时间戳（微秒）
    uint64_t stopTime;        // 结束时间戳（微秒）
    uint32_t objectCount;     // 对象数量
    uint32_t uncompressedSize;// 未压缩大小（等于fileSize）
    uint8_t  comment[32];     // 注释
};

struct BLF_ObjectHeader {
    uint32_t objectType;      // 对象类型（CAN_FRAME=0x1）
    uint32_t objectSize;      // 对象总大小（CAN帧为48）
    uint64_t timestamp;       // 时间戳（微秒）
    uint32_t flags;           // 标志位
    uint32_t clientIndex;     // 客户端索引（0）
};

struct BLF_CANFrame {
    uint32_t channel;         // 通道号（1）
    uint32_t flags;           // 帧标志（0=标准帧，1=扩展帧）
    uint32_t canId;           // CAN ID（扩展帧需左移1位）
    uint8_t  dlc;             // 数据长度
    uint8_t  data[8];         // 数据字节
    uint16_t reserved;        // 保留（0）
};
#pragma pack(pop)

// CAN帧结构体（解析ASC用）
struct CANFrame {
    double timestamp;         // 时间戳（秒）
    uint32_t id;              // CAN ID
    bool isExtended;          // 是否扩展帧
    uint8_t dlc;              // 数据长度
    uint8_t data[8] = {0};    // 数据字节
};

// 小端序写入函数
template <typename T>
void writeLittleEndian(std::ofstream& file, const T& value) {
    uint8_t buffer[sizeof(T)];
    memcpy(buffer, &value, sizeof(T));
    for (size_t i = 0; i < sizeof(T); ++i) {
        file.put(buffer[i]);
    }
}

// 解析自定义ASC格式（适配你提供的内容）
std::vector<CANFrame> parseASC(const std::string& ascPath) {
    std::vector<CANFrame> frames;
    std::ifstream ascFile(ascPath);

    if (!ascFile.is_open()) {
        std::cerr << "无法打开ASC文件: " << ascPath << std::endl;
        return frames;
    }

    std::string line;
    while (std::getline(ascFile, line)) {
        // 跳过注释、日期行和格式行
        if (line.empty() || line.find("date") != std::string::npos ||
            line.find("base") != std::string::npos ||
            line.find(":") != std::string::npos) {
            continue;
        }

        std::istringstream iss(line);
        std::vector<std::string> parts;
        std::string token;

        while (iss >> token) {
            parts.push_back(token);
        }

        // 有效数据行格式：时间戳 通道 CANID Rx d DLC 数据...
        if (parts.size() < 8 || parts[4] != "d") {
            continue;
        }

        CANFrame frame;
        try {
            // 解析时间戳（秒）
            frame.timestamp = std::stod(parts[0]);

            // 解析CAN ID（十进制）
            frame.id = static_cast<uint32_t>(std::stoul(parts[2]));
            frame.isExtended = (frame.id > 0x7FF); // 扩展帧判断

            // 解析DLC
            frame.dlc = static_cast<uint8_t>(std::stoi(parts[5]));

            // 解析数据字节（从第6个字段开始）- 修复无符号比较警告
            const size_t dataStart = 6;
            const size_t maxDataBytes = static_cast<size_t>(frame.dlc);
            for (size_t i = 0; i < maxDataBytes && (dataStart + i) < parts.size(); ++i) {
                frame.data[i] = static_cast<uint8_t>(std::stoul(parts[dataStart + i], nullptr, 16));
            }

            frames.push_back(frame);
        } catch (...) {
            std::cerr << "解析行失败: " << line << std::endl;
            continue;
        }
    }

    ascFile.close();
    return frames;
}

// 将CAN帧写入BLF文件
bool writeBLF(const std::string& blfPath, const std::vector<CANFrame>& frames) {
    if (frames.empty()) {
        std::cerr << "没有可转换的CAN帧" << std::endl;
        return false;
    }

    std::ofstream blfFile(blfPath, std::ios::binary);
    if (!blfFile.is_open()) {
        std::cerr << "无法创建BLF文件: " << blfPath << std::endl;
        return false;
    }

    // 初始化BLF文件头（完整初始化，消除警告）
    BLF_FileHeader fileHeader;
    memset(&fileHeader, 0, sizeof(BLF_FileHeader));
    fileHeader.signature = 0x30464C42;  // "BLF0"小端序
    fileHeader.headerSize = 64;
    fileHeader.headerVersion = 1;
    fileHeader.objectCount = static_cast<uint32_t>(frames.size());
    fileHeader.startTime = static_cast<uint64_t>(frames[0].timestamp * 1e6);
    fileHeader.stopTime = static_cast<uint64_t>(frames.back().timestamp * 1e6);
    fileHeader.uncompressedSize = 0;  // 后续更新

    // 先写入文件头占位
    blfFile.write(reinterpret_cast<char*>(&fileHeader), sizeof(BLF_FileHeader));

    // 写入所有CAN帧
    for (const auto& frame : frames) {
        // 构造对象头（完整初始化）
        BLF_ObjectHeader objHeader;
        memset(&objHeader, 0, sizeof(BLF_ObjectHeader));
        objHeader.objectType = 0x1;  // CAN_FRAME类型
        objHeader.objectSize = 48;   // 对象头(24) + CAN帧(24)
        objHeader.timestamp = static_cast<uint64_t>(frame.timestamp * 1e6);
        objHeader.flags = 0;
        objHeader.clientIndex = 0;

        // 构造CAN帧数据（完整初始化）
        BLF_CANFrame canFrame;
        memset(&canFrame, 0, sizeof(BLF_CANFrame));
        canFrame.channel = 1; // 固定通道1
        canFrame.flags = frame.isExtended ? 1 : 0;
        canFrame.canId = frame.isExtended ? (frame.id << 1) : frame.id;
        canFrame.dlc = frame.dlc;
        memcpy(canFrame.data, frame.data, sizeof(canFrame.data));
        canFrame.reserved = 0;

        // 写入对象头（小端序）
        writeLittleEndian(blfFile, objHeader.objectType);
        writeLittleEndian(blfFile, objHeader.objectSize);
        writeLittleEndian(blfFile, objHeader.timestamp);
        writeLittleEndian(blfFile, objHeader.flags);
        writeLittleEndian(blfFile, objHeader.clientIndex);

        // 写入CAN帧数据（小端序）
        writeLittleEndian(blfFile, canFrame.channel);
        writeLittleEndian(blfFile, canFrame.flags);
        writeLittleEndian(blfFile, canFrame.canId);
        blfFile.put(canFrame.dlc);
        blfFile.write(reinterpret_cast<char*>(canFrame.data), 8);
        writeLittleEndian(blfFile, canFrame.reserved);
    }

    // 更新文件头的文件大小和未压缩大小
    const uint32_t fileSize = static_cast<uint32_t>(blfFile.tellp());
    fileHeader.fileSize = fileSize;
    fileHeader.uncompressedSize = fileSize;
    blfFile.seekp(0);
    blfFile.write(reinterpret_cast<char*>(&fileHeader), sizeof(BLF_FileHeader));

    blfFile.close();
    return true;
}

// 主转换函数
bool convertAscToBlf(const std::string& ascPath, const std::string& blfPath) {
    std::cout << "正在解析ASC文件: " << ascPath << std::endl;
    std::vector<CANFrame> frames = parseASC(ascPath);

    if (frames.empty()) {
        std::cerr << "ASC文件解析失败或无有效数据" << std::endl;
        return false;
    }

    std::cout << "解析到 " << frames.size() << " 个CAN帧" << std::endl;
    std::cout << "正在生成BLF文件: " << blfPath << std::endl;

    if (writeBLF(blfPath, frames)) {
        std::cout << "转换成功！" << std::endl;
        return true;
    } else {
        std::cerr << "BLF文件生成失败" << std::endl;
        return false;
    }
}

// 程序入口
int main() { // 移除命令行参数
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8); // 修复中文乱码
#endif



    // 直接指定输入输出文件路径
    // 示例：debug目录的绝对路径（根据你的实际路径修改）
    std::string ascPath = "D:\\qt5project\\build-asc2blf-Desktop_Qt_5_12_2_MinGW_64_bit-Debug\\debug\\input.asc";
    std::string blfPath = "D:\\qt5project\\build-asc2blf-Desktop_Qt_5_12_2_MinGW_64_bit-Debug\\debug\\output.blf";

//    // 如果需要绝对路径，示例：
//     std::string ascPath = "D:/data/input.asc";
//     std::string blfPath = "D:/data/output.blf";

    return convertAscToBlf(ascPath, blfPath) ? 0 : 1;
}
