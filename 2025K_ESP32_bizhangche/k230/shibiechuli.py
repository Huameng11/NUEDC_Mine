# -*- coding: utf-8 -*-
'''
脚本说明：
    本脚本在嵌入式设备上运行实时目标检测应用。它通过捕获视频帧，使用预训练的 Kmodel 进行推理，并在屏幕上显示检测结果（边界框、类别标签）。

    模型配置文件通过 Canaan 在线训练平台从 JSON 文件加载。
'''


import os, gc
from libs.PlatTasks import DetectionApp
from libs.PipeLine import PipeLine
from libs.Utils import *
from ybUtils.YbUart import YbUart

from auto_planner import AutoPlanner


uart = YbUart(baudrate=115200)
display_mode = "lcd"


rgb888p_size = [1280, 720]
root_path = "/sdcard/mp_deployment_source/"

# Load deployment configuration
deploy_conf = read_json(root_path + "/deploy_config.json")
kmodel_path = root_path + deploy_conf["kmodel_path"]
labels = deploy_conf["categories"]
confidence_threshold = deploy_conf["confidence_threshold"]
nms_threshold = deploy_conf["nms_threshold"]
model_input_size = deploy_conf["img_size"]
nms_option = deploy_conf["nms_option"]
model_type = deploy_conf["model_type"]
anchors = []
if model_type == "AnchorBaseDet":
    anchors = deploy_conf["anchors"][0] + deploy_conf["anchors"][1] + deploy_conf["anchors"][2]

inference_mode = "video"
debug_mode = 0

planner = AutoPlanner(start_pos=(-1, 0.5), end_pos=(3, 1.5))
pl = PipeLine(rgb888p_size=rgb888p_size, display_mode=display_mode)
pl.create()
display_size = pl.get_display_size()


det_app = DetectionApp(inference_mode,kmodel_path,labels,model_input_size,anchors,model_type,confidence_threshold,nms_threshold,rgb888p_size,display_size,debug_mode=debug_mode)


det_app.config_preprocess()
# 参数配置
STABLE_THRESHOLD = 20  # 连续N帧检测到5个目标才算稳定
stable_count = 0
last_sent_time =0
MIN_INTERVAL = 2000 # 最小发送间隔(秒)
# 用于确保路径规划和发送只执行一次
path_planned_and_sent = False


while True:
    with ScopedTiming("total", 1):
        img = pl.get_frame()
        res = det_app.run(img)
        det_app.draw_result(pl.osd_img, res)
        pl.show_image()
        current_time = time.ticks_ms() # 获取当前时间
        #print(current_time)
        target_count = len(res["idx"])

        # 检测条件处理
        if target_count < 5:
            stable_count = 0  # 目标不足时重置计数器
        elif target_count==5:
            stable_count = min(stable_count + 1, STABLE_THRESHOLD)  # 限制上限
            # 稳定检测且超过最小间隔时间

            if stable_count >= STABLE_THRESHOLD and \
               (current_time - last_sent_time) > MIN_INTERVAL:
                # 执行路径规划

                final_physical_path = planner.run(res)
                print(final_physical_path)
                # 串口发送逻辑
                # 1. 遍历路径中的每一个坐标点
                if(final_physical_path!=None):
                    for point in final_physical_path:
                        # 将坐标点格式化为字符串 "(x,y)\n"
                        point_str = f"({point[0]},{point[1]})\n"
                        # 通过串口发送该字符串
                        uart.send(point_str) # 假设uart.send可以发送字符串
                        time.sleep(0.01) # 短暂延时，防止ESP32处理不过来

                # 2. 所有坐标发送完毕后，发送结束标记
                uart.send("END\n")
                last_sent_time = current_time  # 更新最后发送时间
                stable_count = 0  # 重置计数器准备下一周期
        # 定期垃圾回收
        if target_count < 5:
            gc.collect()

det_app.deinit()
pl.destroy()



