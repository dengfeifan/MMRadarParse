# 毫米波雷达解析器

一个独立的毫米波雷达数据读取、解析和拼接程序。

## 功能特性

- **CAN总线数据读取**: 从can0接口读取毫米波雷达CAN数据
- **多雷达支持**: 同时支持3个毫米波雷达(ID: 0, 1, 2)
- **数据解析**: 解析目标的位置、速度、角度、RCS等信息
- **坐标变换**: 支持雷达坐标系的旋转和平移变换
- **数据拼接**: 将多个雷达的数据拼接到统一坐标系

## 编译

```bash
mkdir build
cd build
cmake ..
make
```

## 配置文件

在 `cfg/cfg_all.ini` 中配置雷达参数：

```ini
[CAN]
theta=60
Tx=0.42
Ty=0.08
```

参数说明：
- `theta`: 雷达旋转角度（度）
- `Tx`: X方向平移（米）
- `Ty`: Y方向平移（米）

雷达1使用: `theta`, `-Tx`, `Ty`  
雷达2使用: `-theta`, `Tx`, `Ty`

## 使用

### 基本使用

```bash
# 使用默认配置文件 ../cfg/cfg_all.ini
./mmradar_parser

# 指定配置文件
./mmradar_parser /path/to/config.ini
```

### 在代码中使用

```cpp
#include "MMRadarParser.h"

// 创建解析器（从配置文件加载参数）
MMRadarParser parser("../cfg/cfg_all.ini", "can0");

// 启动解析 (在单独线程中)
std::thread t([&parser]() { parser.start(); });

// 获取拼接后的数据
auto targets = parser.getFusedTargets();

// 获取单个雷达数据
auto radar0_targets = parser.getRadarTargets(0);

// 停止解析
parser.stop();
t.join();
```

## 数据结构

### RadarTarget

```cpp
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
```

## CAN接口配置

确保CAN接口已正确配置:

```bash
# 设置CAN接口
sudo ip link set can0 type can bitrate 500000
sudo ip link set up can0

# 查看CAN数据
candump can0
```

## 注意事项

- 需要Linux系统和SocketCAN支持
- 坐标变换参数需根据实际雷达安装位置调整
