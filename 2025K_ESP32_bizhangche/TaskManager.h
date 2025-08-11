#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "PinDefinitions.h"


// --- 任务枚举 ---
enum class Task {
    NO_TASK,
    FIRST,
    SNAKE_PATH,
    CIRCLE_AROUND,
    TASK_4,
    TASK_5,
    TASK_6,
    NONE
};

class TaskManager {
public:
    TaskManager();
    void begin();
    void update();
    Task getConfirmedTask();
    bool isStartPressed();
    bool isTaskConfirmed(); // 检查任务是否已被确认
    void displayMessage(const char* line1, const char* line2, const char* line3, const char* line4);
    bool isShortPressTriggered(); // 判断是否为短按触发
    int getLongPressSelection();  // 获取长按选择的路径编号 (1, 2, or 3)

private:
    void displayMenu();
    void handleInput();
    bool buttonPressed(int pin, unsigned long& lastDebounceTime);

    Adafruit_SSD1306 m_display;
    
    int m_selectedMenuItem = 1;
    Task m_selectedTask = Task::NONE; // 仅仅是光标选中的任务
    Task m_confirmedTask = Task::NO_TASK; // 已被确认键锁定的任务
    bool m_start_pressed = false;

    const char* m_taskNames[7] = {
        "--- SELECT TASK ---", 
        "1. First Path", 
        "2. Snake Path",
        "3. Circle Around",
        "4. Avoid",
        "5. PathPlan"
        "6. Multi-Path" 
    };
    
    // 为每个按钮独立的消抖计时器
    unsigned long m_debounceTime_cycle = 0;
    unsigned long m_debounceTime_confirm = 0;
    unsigned long m_debounceTime_start = 0;

    // --- 变量用于处理长按 ---
    bool m_start_button_is_pressing = false; // 标记启动键是否正被按住
    unsigned long m_start_press_time = 0;    // 记录启动键被按下的起始时间
    int m_long_press_selection = 0;          // 记录长按选择的路径 (0:未选择, 1, 2, 3)
    bool m_short_press_triggered = false;    // 标记是否为短按触发
};

#endif