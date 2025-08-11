import heapq

# 节点类和启发函数保持不变
class Node:
    """A*算法的节点类, 使用 (x,y) 笛卡尔坐标"""
    def __init__(self, position, parent=None, g=0, h=0, corner_turns=0):
        self.position = position; self.parent = parent; self.g = g; self.h = h; self.f = g + h; self.corner_turns = corner_turns
    def __lt__(self, other):
        return (self.f, self.h) < (self.f, other.h)

def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def is_move_blocked(pos, neighbor, pillar_map):
    """检查移动是否被双黑柱阻挡"""
    ix, iy = pos; nx, ny = neighbor
    if ix == nx: # 垂直移动
        if ix % 2 == 0: return False
        py = (iy + ny) // 2 // 2; px_left = (ix - 1) // 2; px_right = (ix + 1) // 2
        if pillar_map.get((px_left, py)) == '黑柱' and pillar_map.get((px_right, py)) == '黑柱': return True
    elif iy == ny: # 水平移动
        if iy % 2 == 0: return False
        px = (ix + nx) // 2 // 2; py_bottom = (iy - 1) // 2; py_top = (iy + 1) // 2
        if pillar_map.get((px, py_bottom)) == '黑柱' and pillar_map.get((px, py_top)) == '黑柱': return True
    return False

def is_a_corner_turn_final(turn_pos, prev_pos, next_pos):
    """最终版墙角转弯检查，只检查四个精确的角点"""
    # 首先必须是转弯
    if (turn_pos[0] - prev_pos[0], turn_pos[1] - prev_pos[1]) == (next_pos[0] - turn_pos[0], next_pos[1] - turn_pos[1]):
        return False

    # ★★★ 核心修正: 定义四个精确的墙角路径点 (整数坐标) ★★★
    # (-0.5, 2.5) -> (-1, 5) | (2.5, 2.5) -> (5, 5)
    # (-0.5,-0.5) -> (-1,-1) | (2.5,-0.5) -> (5,-1)
    corner_waypoints_int = {(-1, 5), (5, 5), (-1, -1), (5, -1)}

    # 检查转弯是否恰好发生在这四个点上
    if turn_pos in corner_waypoints_int:
        return True
            
    return False

def find_path_with_final_rules(pillar_data, start_pos, end_pos):
    """应用了所有最终澄清规则的A*算法"""
    
    pillar_map = {}
    for item in pillar_data:
        x, y = map(int, item.split(',(')[1][:-1].split(', '))
        pillar_map[(x, y)] = item.split(',(')[0]

    start_int = (int(start_pos[0] * 2), int(start_pos[1] * 2))
    end_int = (int(end_pos[0] * 2), int(end_pos[1] * 2))

    open_list = []
    g_scores = {start_int: 0}
    
    start_node = Node(start_int, g=0, h=heuristic(start_int, end_int), corner_turns=0)
    heapq.heappush(open_list, start_node)
    
    while open_list:
        current_node = heapq.heappop(open_list)

        if current_node.position == end_int:
            path_int = []; curr = current_node
            while curr is not None: path_int.append(curr.position); curr = curr.parent
            return [(x / 2.0, y / 2.0) for x, y in path_int[::-1]]

        for move in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
            neighbor_pos = (current_node.position[0] + move[0], current_node.position[1] + move[1])
            
            if not (-2 <= neighbor_pos[0] <= 6 and -2 <= neighbor_pos[1] <= 6): continue
            if neighbor_pos[0] % 2 == 0 and neighbor_pos[1] % 2 == 0: continue
            
            if is_move_blocked(current_node.position, neighbor_pos, pillar_map): continue

            corner_turns_new = current_node.corner_turns
            if current_node.parent is not None:
                if is_a_corner_turn_final(current_node.position, current_node.parent.position, neighbor_pos):
                    corner_turns_new += 1
            if corner_turns_new > 1: continue

            g_new = current_node.g + 1
            if g_new < g_scores.get((neighbor_pos, corner_turns_new), float('inf')):
                g_scores[(neighbor_pos, corner_turns_new)] = g_new
                h_new = heuristic(neighbor_pos, end_int)
                neighbor_node = Node(neighbor_pos, current_node, g=g_new, h=h_new, corner_turns=corner_turns_new)
                heapq.heappush(open_list, neighbor_node)
    return None
# ★★★ 新增的路径简化函数 ★★★
def simplify_path(path):
    """
    简化路径，移除直线上的中间点，只保留起点、终点和拐点。
    """
    if len(path) < 3:
        return path
    
    simplified = [[path[0][0]-1.0,path[0][1]]]
    for i in range(1, len(path) - 1):
        # 计算前后两个方向向量
        v1 = (path[i][0] - path[i-1][0], path[i][1] - path[i-1][1])
        v2 = (path[i+1][0] - path[i][0], path[i+1][1] - path[i][1])
        
        # 向量归一化，使其只表示方向
        # (避免因步长不同导致误判，尽管在此项目中步长固定)
        norm_v1 = (v1[0] / max(abs(v1[0]), 1e-9), v1[1] / max(abs(v1[1]), 1e-9))
        norm_v2 = (v2[0] / max(abs(v2[0]), 1e-9), v2[1] / max(abs(v2[1]), 1e-9))

        # 如果方向改变，则当前点是拐点，需要保留
        if round(norm_v1[0], 5) != round(norm_v2[0], 5) or round(norm_v1[1], 5) != round(norm_v2[1], 5):
            simplified.append(path[i])
            
    simplified.append([path[-1][0]+1.0,path[-1][1]])
    return simplified
# --- 主程序 ---
if __name__ == "__main__":
    pillar_locations = [
        '白柱,(0, 0)', '黑柱,(0, 1)', '黑柱,(0, 2)', 
        '黑柱,(1, 0)', '黑柱,(1, 1)', '白柱,(1, 2)', 
        '白柱,(2, 0)', '白柱,(2, 1)', '黑柱,(2, 2)'
    ]
    # 修正起点到与图示一致的 y=1.5 通道
    start = (-1, 0.5)
    end = (3, 1.5)

    print(f"正在从 {start} 规划到 {end} 的路径...")
    detailed_path = find_path_with_final_rules(pillar_locations, start, end)

    if detailed_path:
        print("\n1. 算法生成的详细路径点如下:")
        path_str = " -> ".join([f"({x:.1f}, {y:.1f})" for x, y in detailed_path])
        print(path_str)

        # ★★★ 对详细路径进行简化 ★★★
        simplified = simplify_path(detailed_path)
        
        print("\n2. 简化后的关键路径点如下:")
        simplified_path_str = " -> ".join([f"({x:.1f}, {y:.1f})" for x, y in simplified])
        print(simplified_path_str)

    else:
        print("\n未能找到符合所有约束的路径。")