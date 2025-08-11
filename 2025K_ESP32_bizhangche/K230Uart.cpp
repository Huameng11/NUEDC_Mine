#include "K230Uart.h"

K230Uart::K230Uart(int rx_pin, int tx_pin, long baud_rate)
    : _rx_pin(rx_pin), _tx_pin(tx_pin), _baud_rate(baud_rate) {
}

void K230Uart::begin() {
    Serial1.begin(_baud_rate, SERIAL_8N1, _rx_pin, _tx_pin);
}

bool K230Uart::getPathBlocking(Pose* pathArray, int& pathSize, int maxSize, unsigned long timeout_ms) {
    unsigned long startTime = millis();
    pathSize = 0; // 开始前总是清空计数

    Serial.println("K230Uart: Waiting for path data in (x,y) format... (Timeout: " + String(timeout_ms / 1000) + "s)");

    while (millis() - startTime < timeout_ms) {
        if (Serial1.available() > 0) {
            String line = Serial1.readStringUntil('\n');
            line.trim();

            if (line.equalsIgnoreCase("END")) {
                if (pathSize > 0) {
                    Serial.println("K230Uart: Successfully received the complete path!");
                    return true;
                } else {
                    Serial.println("K230Uart: Received 'END' but no waypoints were parsed.");
                    return false;
                }
            }

            if (line.length() > 0 && pathSize < maxSize) {
                double x, y;
                
                // 使用 sscanf 从 "(x,y)" 格式的字符串中直接解析出两个浮点数
                // "%lf" 用于匹配 double 类型的浮点数
                // 格式字符串中的括号和逗号会匹配输入字符串中对应的字符
                int parsed_items = sscanf(line.c_str(), "(%lf,%lf)", &x, &y);

                if (parsed_items == 2) {
                    // 成功解析出 x 和 y
                    pathArray[pathSize].x = x;
                    pathArray[pathSize].y = y;
                    pathArray[pathSize].theta = 0.0; // 按要求将 theta 设置为 0
                    pathSize++;
                    Serial.println("K230Uart: Received waypoint #" + String(pathSize) + " -> X=" + String(x) + ", Y=" + String(y));
                } else {
                    Serial.println("K230Uart: Warning - Could not parse line: \"" + line + "\"");
                }
            }
            
            // 收到任何有效或无效的数据都重置超时计时器
            startTime = millis();
        }
    }

    Serial.println("K230Uart: Path receiving timed out!");
    return false; // 超时
}