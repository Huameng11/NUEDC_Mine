import math

def _find_cluster_centers(coords, n_clusters=3):
    """
    一个简单的聚类函数，用于从一组坐标中找到n个聚类的中心。
    """
    # 对坐标进行排序
    sorted_coords = sorted(coords)

    # 如果坐标点太少，无法形成足够的聚类，则直接返回，避免错误
    if len(sorted_coords) < n_clusters:
        return []

    # 找到坐标之间的间隙（差值）
    gaps = [sorted_coords[i+1] - sorted_coords[i] for i in range(len(sorted_coords)-1)]
    
    # 找到最大的 n-1 个间隙，它们是不同聚类之间的分界线
    gap_indices = sorted(range(len(gaps)), key=lambda i: gaps[i], reverse=True)[:n_clusters-1]
    
    # 根据间隙位置进行切片，形成聚类
    clusters = []
    start_index = 0
    for index in sorted(gap_indices):
        clusters.append(sorted_coords[start_index : index+1])
        start_index = index + 1
    clusters.append(sorted_coords[start_index:])
    
    # 计算每个聚类的平均值作为其中心点
    centers = [sum(cluster) / len(cluster) for cluster in clusters]
    
    return sorted(centers)

def reconstruct_map_from_5_black_pillars(black_pillar_detections):
    """
    接收5个黑柱的检测结果，重建完整的3x3场地地图，并格式化输出。

    Args:
        black_pillar_detections (list): 包含5个黑柱信息的字典列表，
                                     格式为 {'box': ..., 'label': '黑', 'score': ...}。

    Returns:
        list: 包含9个 "标签,(行, 列)" 字符串的列表，或在出错时返回None。
    """
    # 步骤一：确认输入是否为5个黑柱
    if not isinstance(black_pillar_detections, list) or len(black_pillar_detections) != 5:
        print(f"错误：输入必须是包含5个黑柱检测结果的列表，当前数量为 {len(black_pillar_detections)}。")
        return None

    # 从检测结果中提取中心点 (cx, cy) 像素坐标
    black_pillar_coords = []
    for det in black_pillar_detections:
        box = det['box']
        cx = (box[0] + box[2]) / 2
        cy = (box[1] + box[3]) / 2
        black_pillar_coords.append((cx, cy))
    
    # 步骤二：从5个点的像素坐标推断整个网格的结构
    x_coords = [p[0] for p in black_pillar_coords]
    y_coords = [p[1] for p in black_pillar_coords]
    
    col_centers = _find_cluster_centers(x_coords, n_clusters=3)
    row_centers = _find_cluster_centers(y_coords, n_clusters=3)

    if len(col_centers) != 3 or len(row_centers) != 3:
        print("错误：无法从5个黑柱中准确推断出3x3网格。请检查柱子分布是否过于集中。")
        return None
        
    # 步骤三：定位黑柱
    reconstructed_map = [[None for _ in range(3)] for _ in range(3)]
    for px, py in black_pillar_coords:
        col_index = min(range(3), key=lambda i: abs(px - col_centers[i]))
        row_index = min(range(3), key=lambda i: abs(py - row_centers[i]))
        reconstructed_map[row_index][col_index] = '黑'

    # 步骤四：推断白柱并格式化输出最终列表
    final_output_list = []
    for r in range(3):
        for c in range(3):
            if reconstructed_map[r][c] is None:
                label = '白'
            else:
                label = '黑'
            
            formatted_string = f"{label},({r}, {c})"
            final_output_list.append(formatted_string)
            
    return final_output_list

# --- 主程序 ---
if __name__ == "__main__":
    # 模拟一次只检测到5个黑柱的结果
    mock_black_pillar_detections = [
        {'box': [155, 680, 205, 880], 'label': '黑', 'score': 0.95},
        {'box': [402, 685, 452, 885], 'label': '黑', 'score': 0.93},
        {'box': [400, 310, 450, 510], 'label': '黑', 'score': 0.88},
        {'box': [650, 223, 700, 423], 'label': '黑', 'score': 0.99},
        {'box': [405, 5, 455, 205],   'label': '黑', 'score': 0.91}
    ]
    
    # 调用函数，传入5个黑柱的数据
    final_map_list = reconstruct_map_from_5_black_pillars(sorted(mock_black_pillar_detections))

    # 打印最终推断出的完整地图信息
    if final_map_list:
        print("\n--- 根据5个黑柱推断出的完整地图信息 ---")
        print(final_map_list)