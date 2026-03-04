#include "MMRadarParser.h"
#include <thread>
#include <signal.h>

bool g_running = true;

void signalHandler(int signum) {
    std::cout << "\n接收到停止信号，正在退出..." << std::endl;
    g_running = false;
}

int main(int argc, char* argv[]) {
    // 注册信号处理
    signal(SIGINT, signalHandler);
    
    std::cout << "毫米波雷达解析器启动..." << std::endl;
    
    // 配置文件路径
    std::string cfg_path = "../cfg/cfg_all.ini";
    if (argc > 1) {
        cfg_path = argv[1];
    }
    
    // 创建解析器实例（从配置文件加载参数）
    MMRadarParser parser(cfg_path, "can0");
    
    // 在单独的线程中启动解析
    std::thread parserThread([&parser]() {
        parser.start();
    });
    
    // 主循环：定期输出数据
    while (g_running) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        
        // 获取拼接后的所有雷达数据
        auto targets = parser.getFusedTargets();
        
        if (!targets.empty()) {
            std::cout << "\n========== 检测到 " << targets.size() << " 个目标 ==========" << std::endl;
            
            for (const auto& target : targets) {
                std::cout << "雷达" << target.radarID 
                          << " | ID:" << target.objectID
                          << " | X:" << target.x << "m"
                          << " | Y:" << target.y << "m"
                          << " | 距离:" << target.distance << "m"
                          << " | 角度:" << target.angle << "°"
                          << " | 速度:" << target.velocity << "m/s"
                          << std::endl;
            }
        }
    }
    
    // 停止解析器
    parser.stop();
    parserThread.join();
    
    std::cout << "程序已退出" << std::endl;
    return 0;
}
