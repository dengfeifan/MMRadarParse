#include "MMRadarParser.h"
#include <chrono>

MMRadarParser::MMRadarParser(std::string cfg_path, const char* canInterface) 
    : sockfd(-1), running(false), m_cfg_path(cfg_path) {
    
    // 初始化变换参数为默认值
    for (int i = 0; i < 3; i++) {
        transforms[i].theta = 0.0;
        transforms[i].tx = 0.0;
        transforms[i].ty = 0.0;
    }
    
    // 从配置文件加载参数
    if (!loadConfig()) {
        std::cerr << "Warning: Failed to load config file, using default values" << std::endl;
    }
    
    // 初始化CAN套接字
    if (!initCANSocket(canInterface)) {
        std::cerr << "Failed to initialize CAN socket" << std::endl;
    }
}

MMRadarParser::~MMRadarParser() {
    stop();
    if (sockfd >= 0) {
        close(sockfd);
    }
}

bool MMRadarParser::initCANSocket(const char* canInterface) {
    // 创建CAN套接字
    sockfd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sockfd < 0) {
        std::cerr << "Error opening CAN socket" << std::endl;
        return false;
    }
    
    // 获取接口索引
    struct ifreq ifr;
    strcpy(ifr.ifr_name, canInterface);
    if (ioctl(sockfd, SIOCGIFINDEX, &ifr) < 0) {
        std::cerr << "Error getting interface index" << std::endl;
        close(sockfd);
        sockfd = -1;
        return false;
    }
    
    // 绑定套接字到CAN接口
    struct sockaddr_can addr;
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(sockfd, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        std::cerr << "Error binding CAN socket" << std::endl;
        close(sockfd);
        sockfd = -1;
        return false;
    }
    
    return true;
}

void MMRadarParser::setRadarTransform(int radarID, double theta, double tx, double ty) {
    if (radarID >= 0 && radarID < 3) {
        transforms[radarID].theta = theta;
        transforms[radarID].tx = tx;
        transforms[radarID].ty = ty;
    }
}

void MMRadarParser::start() {
    if (sockfd < 0) {
        std::cerr << "CAN socket not initialized" << std::endl;
        return;
    }
    
    running = true;
    struct can_frame frame;
    
    // 临时存储当前帧的目标
    std::vector<RadarTarget> tempTargets[3];
    
    while (running) {
        int nbytes = read(sockfd, &frame, sizeof(struct can_frame));
        if (nbytes <= 0) {
            continue;
        }
        
        // 获取CAN ID的最后一位和倒数第二位
        uint8_t lastDigit = frame.can_id & 0xF;
        uint8_t radarID = (frame.can_id >> 4) & 0xF;
        
        if (radarID > 2) continue; // 只处理雷达0, 1, 2
        
        // 0xA: 帧头信息
        if (lastDigit == 0xA) {
            FrameData_T frameData;
            std::memcpy(frameData.Byte, frame.data, 4);
            parseFrameHeader(frameData, radarID);
            
            // 帧结束，更新数据
            std::lock_guard<std::mutex> lock(dataMutex);
            radarData[radarID] = tempTargets[radarID];
            tempTargets[radarID].clear();
        }
        // 0xB: 目标数据
        else if (lastDigit == 0xB) {
            TargetData_T targetData;
            std::memcpy(targetData.Byte, frame.data, 8);
            
            RadarTarget target = parseTargetData(targetData, radarID);
            
            // 应用坐标变换
            if (radarID == 1 || radarID == 2) {
                transformCoordinates(target, transforms[radarID]);
            }
            
            tempTargets[radarID].push_back(target);
        }
    }
}

void MMRadarParser::stop() {
    running = false;
}

void MMRadarParser::parseFrameHeader(const FrameData_T& frameData, int radarID) {
    uint16_t frameNum = (frameData.Bit.FrameNumH << 8) | frameData.Bit.FrameNumL;
    uint8_t objNum = frameData.Bit.ObjNum;
    
    // 可以在这里记录帧信息
    // std::cout << "Radar " << radarID << " Frame: " << frameNum 
    //           << " Objects: " << (int)objNum << std::endl;
}

RadarTarget MMRadarParser::parseTargetData(const TargetData_T& targetData, int radarID) {
    RadarTarget target;
    
    target.radarID = radarID;
    target.objectID = targetData.Bit.Index;
    
    // 解析距离
    double distLong = (((targetData.Bit.DistLongH << 5) | targetData.Bit.DistLongL) * 0.2) - 500.0;
    double distLat = (((targetData.Bit.DistLatH << 8) | targetData.Bit.DistLatL) * 0.2) - 204.6;
    
    target.x = distLat;
    target.y = distLong;
    target.distance = sqrt(distLat * distLat + distLong * distLong);
    
    // 解析速度
    double vrelLong = (((targetData.Bit.VrelLongH << 2) | targetData.Bit.VrelLongL) * 0.25) - 128.0;
    double vrelLat = (((targetData.Bit.VrelLatH << 3) | targetData.Bit.VrelLatL) * 0.25) - 64.0;
    
    double azimuth = atan2(distLat, distLong);
    target.angle = azimuth * K_RAD2ANGLE;
    target.velocity = vrelLong * cos(azimuth) + vrelLat * sin(azimuth);
    
    // 解析其他属性
    target.dynProp = targetData.Bit.DynProp;
    target.rcs = targetData.Bit.RCS * 0.5 - 64.0;
    
    // 时间戳
    target.timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    
    return target;
}

void MMRadarParser::transformCoordinates(RadarTarget& target, const TransformParams& params) {
    double x = target.x;
    double y = target.y;
    
    // 旋转角度转弧度
    double thetaRad = params.theta * K_ANGLE2RAD;
    
    // 按照原代码的方式进行坐标变换
    // 旋转和平移: newX = x*cos(theta) - y*sin(-theta) - Tx
    //            newY = x*sin(-theta) + y*cos(theta) - Ty
    target.x = x * cos(thetaRad) - y * sin(-thetaRad) - params.tx;
    target.y = x * sin(-thetaRad) + y * cos(thetaRad) - params.ty;
    
    // 更新角度（先更新角度，按照原代码的方式）
    target.angle = fmod(target.angle + params.theta, 360.0);
    
    // 更新距离
    target.distance = sqrt(target.x * target.x + target.y * target.y);
}

std::vector<RadarTarget> MMRadarParser::getFusedTargets() {
    std::lock_guard<std::mutex> lock(dataMutex);
    
    std::vector<RadarTarget> fusedData;
    for (int i = 0; i < 3; i++) {
        fusedData.insert(fusedData.end(), radarData[i].begin(), radarData[i].end());
    }
    
    return fusedData;
}

std::vector<RadarTarget> MMRadarParser::getRadarTargets(int radarID) {
    if (radarID < 0 || radarID > 2) {
        return std::vector<RadarTarget>();
    }
    
    std::lock_guard<std::mutex> lock(dataMutex);
    return radarData[radarID];
}

bool MMRadarParser::loadConfig() {
    std::ifstream file(m_cfg_path);
    if (!file.is_open()) {
        std::cerr << "Could not open config file: " << m_cfg_path << std::endl;
        return false;
    }
    
    std::map<std::string, std::string> config;
    std::string line;
    std::string current_section;
    
    while (std::getline(file, line)) {
        // 去除空格
        line.erase(0, line.find_first_not_of(" \t\r\n"));
        line.erase(line.find_last_not_of(" \t\r\n") + 1);
        
        if (line.empty() || line[0] == ';' || line[0] == '#') {
            continue; // 跳过空行和注释
        }
        
        if (line[0] == '[') {
            size_t end = line.find(']');
            if (end != std::string::npos) {
                current_section = line.substr(1, end - 1);
            }
        } else {
            size_t eq_pos = line.find('=');
            if (eq_pos != std::string::npos) {
                std::string key = line.substr(0, eq_pos);
                std::string value = line.substr(eq_pos + 1);
                key.erase(key.find_last_not_of(" \t") + 1);
                value.erase(0, value.find_first_not_of(" \t"));
                config[current_section + "." + key] = value;
            }
        }
    }
    
    file.close();
    
    // 读取CAN配置
    auto it_theta = config.find("CAN.theta");
    auto it_tx = config.find("CAN.Tx");
    auto it_ty = config.find("CAN.Ty");
    
    if (it_theta != config.end() && it_tx != config.end() && it_ty != config.end()) {
        double theta = std::stod(it_theta->second);
        double tx = std::stod(it_tx->second);
        double ty = std::stod(it_ty->second);
        
        std::cout << "Load CAN config - theta: " << theta 
                  << ", Tx: " << tx << ", Ty: " << ty << std::endl;
        
        // 按照原代码的方式设置雷达1和雷达2的变换参数
        // 雷达1: 使用theta, -Tx, Ty
        transforms[1].theta = theta;
        transforms[1].tx = -tx;
        transforms[1].ty = ty;
        
        // 雷达2: 使用-theta, Tx, Ty
        transforms[2].theta = -theta;
        transforms[2].tx = tx;
        transforms[2].ty = ty;
        
        return true;
    } else {
        std::cerr << "Missing CAN configuration parameters" << std::endl;
        return false;
    }
}
