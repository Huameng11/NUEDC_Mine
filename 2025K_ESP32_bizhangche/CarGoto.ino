#include "PinDefinitions.h"
#include "CarControl.h"
#include "Encoder.h"
#include "AnglePIDController.h"
#include "Odometry.h"
#include "Navigator.h"
#include "MPU6050_tockn.h"
#include "TaskManager.h"
#include "K230Uart.h" 

//定时器
hw_timer_t *timer0=NULL;
hw_timer_t *timer_H=NULL;
// FreeRTOS & 中断相关
TaskHandle_t MPU_Task;
// 标志位
bool isCarRunning = false; // 最终运行状态
volatile bool isUpdate = false;
volatile bool isDebug = false;
bool isPathReceivedForTask5 = false; // 新增：标记Task5的路径是否已接收

// 为TASK 6预设的三个路径 ---
Pose path_set_1[] = {{0.75, 0, 0}, {0.75, 0.6, 0}, {1.25, 0.6, 0}, {1.25, 1, 0.0},{2.25,1,0},{2.25,0.5,0},{3.0,0.5,0}  };
Pose path_set_2[] = {{1.25, 0, 0}, {1.25, -0.5, 0}, {2.25, -0.5, 0}, {2.25, 0.5, 0.0},{3.0,0.5,0}};
Pose path_set_3[] = {{0.75, 0, 0}, {0.65, -0.5, 0}, {1.75, -0.5, 0}, {1.75, 0, 0.0},{2.25,0,0},{2.25,0.5,0},{3.0,0.5,0}};

// 硬件对象
CarControl car(PWMA, AIN1, AIN2, PWMB, BIN1, BIN2, E1_A,E1_B,E2_A,E2_B, ENCODER_COUNTS_PER_REVOLUTION, TIME_INTERVAL);
MPU6050 mpu6050(Wire);
//任务选择
TaskManager taskManager;
// 核心应用对象
Odometry odometry(car, mpu6050);
Navigator navigator(car, odometry);
K230Uart k230(K230_RX_PIN, K230_TX_PIN);

// 用于存储从K230接收的路径
Pose k230Path[MAX_WAYPOINTS];
int k230PathSize = 0;
// MPU后台更新任务
void MPU_Update_Task(void *pvParameters) {
    for (;;) {
        mpu6050.update();
        vTaskDelay(5);
    }
}

// 定时器中断
void IRAM_ATTR timer0_IRQ() {
    static uint8_t cnt20 = 0, cnt100 = 0;
    if (++cnt20 >= 20) { isUpdate = true; cnt20 = 0; }
    if (++cnt100 >= 100) { isDebug = true; cnt100 = 0; }
}
//初始化
void initializeCarSystems() {
    Serial.println("Starting full system initialization..."); 
    //mpu6050.calcGyroOffsets(true, 2000, 2000);
    car.begin();
   // xTaskCreatePinnedToCore(MPU_Update_Task, "MPU_Task", 10000, NULL, 1, &MPU_Task, 0);
    timer0 = timerBegin(0, 80, true);
    timerAttachInterrupt(timer0, timer0_IRQ, true);
    timerAlarmWrite(timer0, 1000, true);
    timerAlarmEnable(timer0);
    timer_H = timerBegin(1, 8, true);
    timerAlarmEnable(timer_H); 
    car.setTimerHandle(timer_H);
    odometry.reset();
    navigator.init();
    Serial.println("Initialization complete. Car is ready to run.");
    delay(200);
}




// ==================== 测试函数结束 =======================
void setup() {
  Serial.begin(115200);
  
    // --- “开机自检重启”核心逻辑 ---
    // 初始化硬件
    Wire.begin(MPU_SDA, MPU_SCL);
    mpu6050.begin();
    k230.begin(); // 初始化K230串口
    delay(2000);
    taskManager.begin();
    xTaskCreatePinnedToCore(MPU_Update_Task, "MPU_Task", 10000, NULL, 1, &MPU_Task, 0);
    delay(100); // 给任务一点启动时间
}
void loop() {
    // 只要小车没在最终运行，就一直更新任务管理器
    if (!isCarRunning) {
      taskManager.update();
      Task currentTask = taskManager.getConfirmedTask();
      // --- TASK 5 特殊处理逻辑 ---
        if (currentTask == Task::TASK_5 && !isPathReceivedForTask5) {
            // 步骤1: 在OLED上显示等待信息
            taskManager.displayMessage(
                "Task 5: Dynamic Path", 
                "--------------------",
                "Waiting for K230 to",
                "send path data..."
            );
            
            // 步骤2: 阻塞式等待路径数据
            bool success = k230.getPathBlocking(k230Path, k230PathSize, MAX_WAYPOINTS, 30000); // 30秒超时

            if (success) {
                // 步骤3: 接收成功，更新标志位和OLED显示
                isPathReceivedForTask5 = true;
                // 1. 先创建一个String对象
                String waypoints_line = "Waypoints: " + String(k230PathSize);
                // 2. 将String对象转换为const char*再传入函数
                taskManager.displayMessage(
                    "Path Received!",
                    waypoints_line.c_str(), // 使用 .c_str() 方法
                    "--------------------",
                    "Press START to run."
                );
            } else {
                // 步骤4: 接收失败/超时，提示用户并卡住，等待复位
                taskManager.displayMessage(
                    "Path Receive Failed!",
                    "Timeout or error.",
                    "--------------------",
                    "Please reset."
                );
                while(true); // 程序停止
            }
        }
      // 检查是否已按下启动键 (这只会在任务被确认后才可能发生)
      if (taskManager.isStartPressed()) {
        // 对于Task 5，必须先接收到路径才能启动
        if (currentTask == Task::TASK_5 && !isPathReceivedForTask5) {
              // 如果还没收到路径就按了启动，需要重置启动状态，防止逻辑错误
              // (虽然理论上用户看不到启动按钮，但以防万一)
              // 这里简单处理，实际上更好的做法是让taskManager提供一个重置start的方法
        } else {
          // 步骤1: 执行一次完整的硬件初始化和校准
          initializeCarSystems();
          // 步骤2: 根据已确认的任务，启动导航
          Task confirmedTask = taskManager.getConfirmedTask();
          // --- TASK 6 启动逻辑 ---
          if (confirmedTask == Task::TASK_6) {
              if (taskManager.isShortPressTriggered()) {
                  // 短按执行 Task 4 的路径
                  Pose task4Path[] = {{0.75, 0,0}, {0.75, 1.0, 0}, {1.75, 1.0, 0.0}, {1.75, 0.5, 0.0} , {3.0, 0.5, 0.0}};
                  navigator.startPathNavigation(task4Path, sizeof(task4Path) / sizeof(Pose));
              } else {
                  // 长按根据选择执行对应路径
                  int selection = taskManager.getLongPressSelection();
                  switch(selection) {
                      case 1:
                          navigator.startPathNavigation(path_set_1, sizeof(path_set_1) / sizeof(Pose));
                          break;
                      case 2:
                          navigator.startPathNavigation(path_set_2, sizeof(path_set_2) / sizeof(Pose));
                          break;
                      case 3:
                          navigator.startPathNavigation(path_set_3, sizeof(path_set_3) / sizeof(Pose));
                          break;
                      default:
                          // 如果长按时间不够或有意外，可以不执行或执行默认任务
                          Pose task4Path[] = {{0.75, 0,0}, {0.75, 1.0, 0}, {1.75, 1.0, 0.0}, {1.75, 0.5, 0.0} , {3.0, 0.5, 0.0}};
                          navigator.startPathNavigation(task4Path, sizeof(task4Path) / sizeof(Pose));
                          break; 
                  }
              }
          }
          else if (confirmedTask == Task::FIRST) {
              Pose firstPath[] =  {{0.75, 0,0}, {2.25, 0, 0}, {2.25, 0.5, 0}, {3.0, 0.5, 0.0} };
              navigator.startPathNavigation(firstPath, sizeof(firstPath) / sizeof(Pose));
          } else if (confirmedTask == Task::SNAKE_PATH) {
              Pose snakePath[] ={ {0.75, 0.0, 0.0}, {1.0, 0.6, 0.0}, {1.5, 0, 0.0}, {1.75, 0.5, 0.0}, {3.0, 0.5, 0.0}};
              navigator.startPathNavigation(snakePath, sizeof(snakePath) / sizeof(Pose));
          }else if (confirmedTask == Task::CIRCLE_AROUND) {
              Pose circlePath[] = { {1.0, 0, 1}, {2.0, 0, 1}, {2.4, 0.4, 0}, {3.0, 0.4, 0.0} };
              navigator.startPathNavigation(circlePath, sizeof(circlePath) / sizeof(Pose));
          }else if (confirmedTask == Task::TASK_4) {
              Pose task4Path[] = {{0.75, 0,0}, {0.75, 1.0, 0}, {1.75, 1.0, 0.0}, {1.75, 0.5, 0.0} , {3.0, 0.5, 0.0}};
              navigator.startPathNavigation(task4Path, sizeof(task4Path) / sizeof(Pose));
          }else if (confirmedTask == Task::TASK_5) {
              // 使用从K230接收到的路径
              navigator.startPathNavigation(k230Path, k230PathSize);
          }
          // ... 可在此处为其他任务添加 else if ...
          // 步骤3: 标记小车为最终运行状态，此后不再进入该逻辑
          isCarRunning = true;
        }
      }
    } 
    else{
      if (isUpdate) {
      navigator.update();
      isUpdate = false;
    }
    }
    // 如果小车已在运行状态，则只执行导航更新
    
    // if (isDebug) {
    //     Pose currentPose = odometry.getPose();
    //     String stateStr;
    //     switch(navigator.getState()){
    //          case IDLE: stateStr="IDLE"; break;
    //          case DRIVING_TO_X: stateStr="DRIVING_X"; break;
    //          case STOPPING_BEFORE_TURN: stateStr="STOP_1"; break;
    //          case TURNING_90_DEGREES: stateStr="TURNING"; break;
    //          case STOPPING_AFTER_TURN: stateStr="STOP_2"; break;
    //          case DRIVING_TO_Y: stateStr="DRIVING_Y"; break;
    //          case MISSION_COMPLETE: stateStr="REACHED"; break;
    //     }
    //     String msg = "State:" + stateStr +
    //                  " | X:" + String(currentPose.x, 2) +
    //                  " Y:" + String(currentPose.y, 2) +
    //                  " | Th:" + String(currentPose.theta * 180.0 / PI, 1);
    //     Serial.println(msg);
    //     isDebug = false;
    // }
}
