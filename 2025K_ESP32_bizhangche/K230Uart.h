#ifndef K230_UART_H
#define K230_UART_H

#include "Arduino.h"
#include "PinDefinitions.h" // 引用Pose结构体和MAX_WAYPOINTS
#include "Odometry.h"



class K230Uart {
public:
    // 构造函数
    K230Uart(int rx_pin, int tx_pin, long baud_rate = 115200);

    // 初始化串口
    void begin();

    /**
     * @brief 阻塞式获取路径函数 (核心功能)
     * @param pathArray 主程序中定义的、用于存储路径点的空数组
     * @param pathSize  一个整型变量的引用，函数成功后将被填充为接收到的路径点数量
     * @param maxSize   传入的数组的最大容量，防止溢出
     * @param timeout_ms 等待K230发送数据的最长超时时间(毫秒)
     * @return bool - true代表成功获取完整路径，false代表超时或失败
     */
    bool getPathBlocking(Pose* pathArray, int& pathSize, int maxSize, unsigned long timeout_ms = 10000);

private:
    int _rx_pin;
    int _tx_pin;
    long _baud_rate;
};

#endif // K230_UART_H