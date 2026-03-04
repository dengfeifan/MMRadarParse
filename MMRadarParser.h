#ifndef MMRADARPARSER_H
#define MMRADARPARSER_H

#include <cstring>
#include <iostream>
#include <vector>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <string>
#include <fstream>
#include <map>
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>

#define K_RAD2ANGLE (180.0/3.141592653)
#define K_ANGLE2RAD (3.141592653/180.0)

// 雷达目标数据结构
struct RadarTarget {
    int radarID;        // 雷达编号 (0, 1, 2)
    int frameID;        // 帧号
    int objectID;       // 目标ID
    double x;           // 横向距离 (m)
    double y;           // 纵向距离 (m)
    double distance;    // 距离 (m)
    double angle;       // 角度 (度)
    double velocity;    // 速度 (m/s)
    double rcs;         // 雷达截面积
    uint8_t dynProp;    // 运动属性
    long long timestamp;// 时间戳
};

// CAN帧目标数据位域结构
typedef struct {
    uint8_t Index:8;          // 雷达ID
    uint8_t DistLongH:8;      // 纵向距离高8位
    uint8_t DistLatH:3;       // 横向距离高3位
    uint8_t DistLongL:5;      // 纵向距离低5位
    uint8_t DistLatL:8;       // 横向距离低8位
    uint8_t VrelLongH:8;      // 纵向速度高8位
    uint8_t VrelLatH:6;       // 横向速度高6位
    uint8_t VrelLongL:2;      // 纵向速度低2位
    uint8_t DynProp:3;        // 目标运动属性
    uint8_t undefined:2;      // 未定义
    uint8_t VrelLatL:3;       // 横向速度低3位
    uint8_t RCS:8;            // 雷达截面积
} TargetDataBits;

typedef union {
    uint64_t All;
    uint8_t Byte[8];
    TargetDataBits Bit;
} TargetData_T;

// CAN帧头数据位域结构
typedef struct {
    uint8_t ObjNum:8;         // 目标个数
    uint8_t FrameNumH:8;      // 帧号高8位
    uint8_t FrameNumL:8;      // 帧号低8位
    uint8_t undefined:4;      // 未定义
    uint8_t Version:4;        // 版本号
} FrameDataBits;

typedef union {
    uint32_t All;
    uint8_t Byte[4];
    FrameDataBits Bit;
} FrameData_T;

// 毫米波雷达解析器类
class MMRadarParser {
public:
    MMRadarParser(std::string cfg_path, const char* canInterface = "can0");
    ~MMRadarParser();
    
    // 设置雷达坐标变换参数
    void setRadarTransform(int radarID, double theta, double tx, double ty);
    
    // 启动解析
    void start();
    
    // 停止解析
    void stop();
    
    // 获取所有雷达拼接后的数据
    std::vector<RadarTarget> getFusedTargets();
    
    // 获取单个雷达的数据
    std::vector<RadarTarget> getRadarTargets(int radarID);
    
private:
    int sockfd;
    bool running;
    std::mutex dataMutex;
    std::string m_cfg_path;
    
    // 三个雷达的数据缓存
    std::vector<RadarTarget> radarData[3];
    
    // 坐标变换参数
    struct TransformParams {
        double theta;  // 旋转角度(度)
        double tx;     // x平移
        double ty;     // y平移
    } transforms[3];
    
    // 从配置文件加载参数
    bool loadConfig();
    
    // 解析CAN帧头
    void parseFrameHeader(const FrameData_T& frameData, int radarID);
    
    // 解析CAN目标数据
    RadarTarget parseTargetData(const TargetData_T& targetData, int radarID);
    
    // 坐标变换
    void transformCoordinates(RadarTarget& target, const TransformParams& params);
    
    // 初始化CAN套接字
    bool initCANSocket(const char* canInterface);
};

#endif // MMRADARPARSER_H
