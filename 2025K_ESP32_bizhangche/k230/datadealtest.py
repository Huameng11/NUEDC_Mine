
# 转换函数
def convert_format(data):
    # 假设idx=1对应'黑柱'标签
    label_map = {0:'白柱',1: '黑柱'}
    
    return {
        'box': data['boxes'][0].tolist(),  # 将numpy数组转换为列表
        'label': label_map.get(data['idx'][0], '未知'),  # 根据idx获取标签
        'score': float(data['scores'][0])  # 将numpy float32转换为Python float
    }
def get_grid_labels_with_coords(detections):
    """
    处理目标检测结果，并根据镜像物理坐标系，直接输出"标签(坐标)"格式的字符串列表。
    - 图像Y轴 (cy) -> 实际X轴 (方向相反)
    - 图像X轴 (cx) -> 实际Y轴 (方向相反)
    假设场地内总是存在3x3=9个圆柱。
    Args:
        detections (list): 目标检测模型的原始输出列表。
    Returns:
        list: 一个字符串列表，每个元素的格式为 "标签(x, y)"，例如: ['白柱(0, 0)', '黑柱(0, 1)', ...]。
              如果检测到的目标不等于9，则返回空列表。
    """
  
    if len(detections) != 9:
        print(f"错误: 检测到的目标数量为 {len(detections)}，不等于9。无法进行行列定位。")
        return []

    # 1. 计算每个box的中心点坐标(cx, cy)
    processed_dets = []
    for det in detections:
        box = det['box']
        cx = (box[0] + box[2]) / 2
        cy = (box[1] + box[3]) / 2
        processed_dets.append({
            'label': det['label'], # 我们只需要标签和中心点
            'cx': cx,
            'cy': cy
        })
    # 2. 按Y坐标降序排序，确定实际的X轴
    processed_dets.sort(key=lambda x: x['cy'], reverse=True)
    # 3. 按X坐标降序排序，确定实际的Y轴，并保存中间结果
    temp_grid_map = []
    for i in range(3):
        row_items = processed_dets[i*3 : i*3 + 3]
        row_items.sort(key=lambda x: x['cx'], reverse=True)
        for j in range(3):
            item = row_items[j]
            item['actual_x'] = i
            item['actual_y'] = j
            temp_grid_map.append(item)
    # 4. 按实际坐标排序，以确保输出顺序固定
    temp_grid_map.sort(key=lambda x: (x['actual_x'], x['actual_y']))    
    # 5. 生成最终的 "标签(坐标)" 字符串列表
    final_output = []
    for item in temp_grid_map:
        formatted_string = f"{item['label']},({item['actual_x']}, {item['actual_y']})"
        final_output.append(formatted_string)
    return final_output

# 1. 模拟一个检测结果
mock_detections = [
    {'box': [158, 564, 208, 764], 'label': '白', 'score': 0.9},
    {'box': [406, 311, 456, 511], 'label': '黑', 'score': 0.88},
    {'box': [164, 305, 214, 505], 'label': '黑', 'score': 0.93},
    {'box': [669, 14, 719, 214], 'label': '黑', 'score': 0.86},
    {'box': [663, 563, 713, 763], 'label': '黑', 'score': 0.94},
    {'box': [412, 10, 462, 210], 'label': '白', 'score': 0.95},
    {'box': [672, 313, 722, 513], 'label': '白', 'score': 0.92},
    {'box': [165, 5, 215, 205], 'label': '黑', 'score': 0.97},
    {'box': [424, 565, 474, 765], 'label': '白', 'score': 0.9}
]

# 2. 调用函数获取结果
final_list = get_grid_labels_with_coords(mock_detections)

# 3. 打印最终结果
if final_list:
    print("--- 定位结果 (标签+坐标) ---")
    print(final_list)