#include "TaskManager.h"

TaskManager::TaskManager() : m_display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET) {}

void TaskManager::begin() {
    pinMode(BUTTON_CYCLE_PIN, INPUT_PULLUP);
    pinMode(BUTTON_CONFIRM_PIN, INPUT_PULLUP);
    pinMode(BUTTON_START_PIN, INPUT_PULLUP);

    if(!m_display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
        Serial.println(F("SSD1306 allocation failed"));
        for(;;);
    }
    displayMenu();
}


void TaskManager::update() {
    handleInput();
    displayMenu();
}

Task TaskManager::getConfirmedTask() { return m_confirmedTask; }
bool TaskManager::isStartPressed() { return m_start_pressed; }
bool TaskManager::isTaskConfirmed() { return m_confirmedTask != Task::NO_TASK; }

bool TaskManager::isShortPressTriggered() { return m_short_press_triggered; }
int TaskManager::getLongPressSelection() { return m_long_press_selection; }

// 用于在OLED上显示自定义信息
void TaskManager::displayMessage(const char* line1, const char* line2, const char* line3, const char* line4) {
    m_display.clearDisplay();
    m_display.setTextSize(1);
    m_display.setTextColor(SSD1306_WHITE);
    m_display.setCursor(0, 0);
    if (line1) m_display.println(line1);
    if (line2) m_display.println(line2);
    if (line3) m_display.println(line3);
    if (line4) m_display.println(line4);
    m_display.display();
}
void TaskManager::handleInput() {
    // 阶段1: 如果任务尚未确认，则允许循环和确认
    if (!isTaskConfirmed()) {
        // 处理“循环”按钮
        if (buttonPressed(BUTTON_CYCLE_PIN, m_debounceTime_cycle)) {
            m_selectedMenuItem++;
            if (m_selectedMenuItem > 6) m_selectedMenuItem = 1;
        }

        // 处理“确认”按钮
        if (buttonPressed(BUTTON_CONFIRM_PIN, m_debounceTime_confirm)) {
            switch(m_selectedMenuItem) {
                case 1: m_confirmedTask = Task::FIRST; break;
                case 2: m_confirmedTask = Task::SNAKE_PATH; break;
                case 3: m_confirmedTask = Task::CIRCLE_AROUND; break;
                case 4: m_confirmedTask = Task::TASK_4; break;
                case 5: m_confirmedTask = Task::TASK_5; break;
                case 6: m_confirmedTask = Task::TASK_6; break; 
            }
        }
        return; // 完成阶段1后直接返回
    } 
    // 阶段2: 任务已确认，等待启动
    if (!m_start_pressed) {
        // --- TASK 6 的特殊长短按逻辑 ---
        if (m_confirmedTask == Task::TASK_6) {
            bool is_low = (digitalRead(BUTTON_START_PIN) == LOW);

            // 当按钮刚被按下时
            if (is_low && !m_start_button_is_pressing) {
                m_start_button_is_pressing = true;
                m_start_press_time = millis();
                m_long_press_selection = 0;
            }
            // 当按钮被释放时
            else if (!is_low && m_start_button_is_pressing) {
                m_start_button_is_pressing = false;
                unsigned long press_duration = millis() - m_start_press_time;

                if (press_duration < SHORT_PRESS_MS) { // 短按
                    m_short_press_triggered = true;
                } else { // 长按
                    // m_long_press_selection 在按住时已经更新，这里无需再设置
                }
                m_start_pressed = true; // 无论长短按，都标记为启动
            }
            // 当按钮持续被按住时
            if (m_start_button_is_pressing) {
                unsigned long press_duration = millis() - m_start_press_time;
                if (press_duration > LONG_PRESS_3_MS) m_long_press_selection = 3;
                else if (press_duration > LONG_PRESS_2_MS) m_long_press_selection = 2;
                else if (press_duration > LONG_PRESS_1_MS) m_long_press_selection = 1;
                else m_long_press_selection = 0;
            }
        }
        // --- 其他任务的普通启动逻辑 ---
        else {
            if (buttonPressed(BUTTON_START_PIN, m_debounceTime_start)) {
                m_start_pressed = true;
            }
        }
    }
}

void TaskManager::displayMenu() {
    m_display.clearDisplay();
    m_display.setTextSize(1);
    m_display.setTextColor(SSD1306_WHITE);
    m_display.setCursor(0, 0);
// 如果任务已确认，显示待机信息
    if (isTaskConfirmed()) {
      if (m_confirmedTask == Task::TASK_5) { return; } 
      m_display.println("Task Confirmed:");
      m_display.println(m_taskNames[m_selectedMenuItem]);
      m_display.println("---------------------");
      m_display.setTextSize(2);
      m_display.setCursor(10, 30);
      if (m_start_pressed) {
            m_display.println("Starting!");
        } else {
            // Task 6 的特殊显示
            if (m_confirmedTask == Task::TASK_6 && m_long_press_selection > 0) {
                m_display.print("Ready... ");
                m_display.print(m_long_press_selection);
            } else {
                m_display.println("Ready...");
            }
        }
    } 
    // 否则，显示任务选择菜单
    else {
      m_display.println(m_taskNames[0]);
      m_display.println("---------------------");
      for (int i = 1; i <= 6; i++) {
        if (i == m_selectedMenuItem) m_display.print("> ");
        else m_display.print("  ");
        m_display.println(m_taskNames[i]);
      }
    }
    m_display.display();
}

bool TaskManager::buttonPressed(int pin, unsigned long& lastDebounceTime) {
    if (digitalRead(pin) == LOW && (millis() - lastDebounceTime) > 100) { // 增加消抖时间
         lastDebounceTime = millis();
         return true;
    }
    return false;
}