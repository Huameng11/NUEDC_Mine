# auto_planner.py (已实现统一坐标系计算，并整合最终版寻路和简化算法)
# 新规则: 路径必须至少有一次从两根黑柱之间穿过

import heapq
import math

class AutoPlanner:
    """
    一个完全集成的自动避障小车路径规划库。
    功能：输入模型原始检测数据，输出最终的物理世界坐标路径。
    """

    def __init__(self, start_pos=(-2, 0.5), end_pos=(3, 1.5)):
        """
        初始化规划器。
        :param start_pos: 算法坐标系下的起点。
        :param end_pos: 算法坐标系下的终点。
        """
        self.start_pos = start_pos
        self.end_pos = end_pos
        self.pillar_map = {}

        # 核心标定数据：将算法坐标(c,r)映射到摄像头像素坐标，用于视觉建图
        self.GRID_MAP_PIXELS = {
            (0, 0): (363.5, 189.0), (0, 1): (568, 198.0), (0, 2): (764, 195.0),
            (1, 0): (284, 216.0),   (1, 1): (529.5, 199.0), (1, 2): (796.5, 191.0),
            (2, 0): (89, 226.0),    (2, 1): (465.5, 216.0), (2, 2): (870, 235.5),
        }

    def _preprocess_raw_data(self, raw_result_dict):
        """从视觉模型的原始输出中提取黑柱的中心像素坐标。"""
        print("1. 正在预处理模型原始数据...")
        if not isinstance(raw_result_dict, dict) or not all(k in raw_result_dict for k in ['scores', 'idx', 'boxes']):
            print("   错误: 输入的原始数据格式不正确。")
            return None
        label_map = {0: '0', 1: '1'} # 假设 '0' 代表黑柱
        black_pillar_detections = []
        for i in range(len(raw_result_dict.get('scores', []))):
            try:
                if label_map.get(raw_result_dict['idx'][i]) == '0':
                    box = raw_result_dict['boxes'][i]
                    cx = (box[0] + box[2]) / 2
                    cy = (box[1] + box[3]) / 2
                    black_pillar_detections.append({'center': (cx, cy)})
            except (KeyError, IndexError):
                continue
        # 竞赛要求场地内有5个黑柱
        if len(black_pillar_detections) != 5:
            print(f"   错误: 需要5个黑柱才能建图，但检测到 {len(black_pillar_detections)} 个。")
            return None
        print("   成功筛选出5个黑柱进行建图。")
        return black_pillar_detections

    def _build_map_from_black_pillars(self, black_pillar_detections):
        """使用黑柱像素坐标和标定数据，构建算法坐标系下的地图。"""
        print("2. 正在使用全局最优匹配算法重建地图...")
        self.pillar_map = {(c, r): '白柱' for r in range(3) for c in range(3)}
        
        def distance_sq(p1, p2):
            return (p1[0] - p2[0])**2 + (p1[1] - p2[1])**2

        all_matches = []
        for i, det in enumerate(black_pillar_detections):
            for grid_pos, calib_point in self.GRID_MAP_PIXELS.items():
                dist = distance_sq(det['center'], calib_point)
                all_matches.append((dist, i, grid_pos))
        
        all_matches.sort()
        used_detection_indices = set()
        used_grid_positions = set()
        match_count = 0
        for _, det_idx, grid_pos in all_matches:
            if det_idx not in used_detection_indices and grid_pos not in used_grid_positions:
                self.pillar_map[grid_pos] = '黑柱'
                used_detection_indices.add(det_idx)
                used_grid_positions.add(grid_pos)
                match_count += 1
                if match_count == 5:
                    break
        
        if match_count != 5:
            print("   严重错误: 未能从5个检测点中成功匹配出5个位置！")
            return False
        
        print("   成功构建地图 (物理视角，上为后，下为前):")
        for r in range(2, -1, -1):
            row_list = [self.pillar_map.get((c, r), 'N/A') for c in range(3)]
            row_str = "  ".join(row_list)
            print(f"   r_phy={2-r}: [{row_str}]")
        return True

    def _is_passing_between_pillars(self, pos, neighbor):
        """(新辅助函数) 检查移动是否正好穿过两根相邻的黑柱之间。"""
        ix, iy = pos; nx, ny = neighbor
        # 垂直移动
        if ix == nx and ix % 2 != 0:
            py = (iy + ny) // 4
            px_left = (ix - 1) // 2
            px_right = (ix + 1) // 2
            if self.pillar_map.get((px_left, py)) == '黑柱' and self.pillar_map.get((px_right, py)) == '黑柱':
                return True
        # 水平移动
        elif iy == ny and iy % 2 != 0:
            px = (ix + nx) // 4
            py_bottom = (iy - 1) // 2
            py_top = (iy + 1) // 2
            if self.pillar_map.get((px, py_bottom)) == '黑柱' and self.pillar_map.get((px, py_top)) == '黑柱':
                return True
        return False

    def _is_a_corner_turn(self, turn_pos, prev_pos, next_pos):
        """(辅助函数) 检查是否在四个精确的墙角点上发生了转弯。"""
        if (turn_pos[0] - prev_pos[0], turn_pos[1] - prev_pos[1]) == (next_pos[0] - turn_pos[0], next_pos[1] - turn_pos[1]):
            return False
        corner_waypoints_int = {(-1, 5), (5, 5), (-1, -1), (5, -1)}
        return turn_pos in corner_waypoints_int

    def _plan_path(self):
        """核心功能：带双重约束(穿过黑柱/墙角转弯)的A*寻路算法。"""
        print("3. 正在规划详细路径 (新规则: 必须穿过一次双黑柱)...")
        
        class Node:
            def __init__(self, position, parent=None, g=0, h=0, corner_turns=0, passed_between_pillars=False):
                self.position = position
                self.parent = parent
                self.g = g
                self.h = h
                self.f = g + h
                self.corner_turns = corner_turns
                self.passed_between_pillars = passed_between_pillars # 新增状态
            def __lt__(self, other):
                # 优先探索已满足穿柱条件的路径
                if self.f == other.f and self.h == other.h:
                    return self.passed_between_pillars > other.passed_between_pillars
                return (self.f, self.h) < (other.f, other.h)

        def heuristic(a, b):
            return abs(a[0] - b[0]) + abs(a[1] - b[1])

        start_int = (int(self.start_pos[0] * 2), int(self.start_pos[1] * 2))
        end_int = (int(self.end_pos[0] * 2), int(self.end_pos[1] * 2))

        open_list = []
        # g_scores的键现在包含passed_between_pillars状态
        g_scores = {} 
        
        start_node = Node(start_int, g=0, h=heuristic(start_int, end_int), corner_turns=0, passed_between_pillars=False)
        # 更新g_scores的键
        g_scores[(start_int, 0, False)] = 0
        heapq.heappush(open_list, start_node)
        
        while open_list:
            current_node = heapq.heappop(open_list)

            # 更新目标条件：必须到达终点且已穿过黑柱
            if current_node.position == end_int and current_node.passed_between_pillars:
                print("   成功找到满足所有约束的路径！")
                path_int = []; curr = current_node
                while curr is not None: path_int.append(curr.position); curr = curr.parent
                return [(x / 2.0, y / 2.0) for x, y in path_int[::-1]]

            for move in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
                neighbor_pos = (current_node.position[0] + move[0], current_node.position[1] + move[1])
                
                if not (-2 <= neighbor_pos[0] <= 6 and -2 <= neighbor_pos[1] <= 6): continue
                if neighbor_pos[0] % 2 == 0 and neighbor_pos[1] % 2 == 0: continue
                
                # --- 新规则逻辑 ---
                # 检查此移动是否穿过黑柱，并更新状态
                move_passes = self._is_passing_between_pillars(current_node.position, neighbor_pos)
                passed_new = current_node.passed_between_pillars or move_passes

                # 墙角转弯约束逻辑 (保持不变)
                corner_turns_new = current_node.corner_turns
                if current_node.parent is not None:
                    if self._is_a_corner_turn(current_node.position, current_node.parent.position, neighbor_pos):
                        corner_turns_new += 1
                if corner_turns_new > 1: continue

                # 更新 G 值和 Open List
                g_new = current_node.g + 1
                # 使用包含 passed_new 的新状态作为键
                if g_new < g_scores.get((neighbor_pos, corner_turns_new, passed_new), float('inf')):
                    g_scores[(neighbor_pos, corner_turns_new, passed_new)] = g_new
                    h_new = heuristic(neighbor_pos, end_int)
                    neighbor_node = Node(neighbor_pos, current_node, g=g_new, h=h_new, 
                                         corner_turns=corner_turns_new, 
                                         passed_between_pillars=passed_new) # 传递新状态
                    heapq.heappush(open_list, neighbor_node)
        
        print("   未能找到满足“必须穿过黑柱”条件的路径。")
        return None

    def _simplify_path(self, path):
        """将A*生成的详细路径简化为只包含起点、终点和拐点的关键路径点。"""
        print("4. 正在简化路径...")
        if not path or len(path) < 3: return path
        
        simplified = [[path[0][0] - 1.0, path[0][1]]]
        for i in range(1, len(path) - 1):
            v1 = (path[i][0] - path[i-1][0], path[i][1] - path[i-1][1])
            v2 = (path[i+1][0] - path[i][0], path[i+1][1] - path[i][1])
            if v1 != v2:
                simplified.append(path[i])
                
        simplified.append([path[-1][0] + 1.0, path[-1][1]])
        return simplified

    def _map_to_physical(self, logical_path):
        """将算法坐标系下的逻辑路径转换为小车可以执行的物理坐标。"""
        print("5. 正在映射为物理坐标...")
        if not logical_path: return None
        physical_path = []
        for lx, ly in logical_path:
            # 注意：这里的变换公式需要根据您小车的实际电机控制方式进行调整
            # 默认：px控制横向，py控制纵向
            px = 0.5 * lx + 1.0
            py = 0.5 * ly - 0.25
            physical_path.append((round(px, 3), round(py, 3)))
        return physical_path

    def run(self, raw_results=None, pillar_map=None):
        """
        执行完整的路径规划流程。
        可以从视觉原始数据(raw_results)或一个预设的地图(pillar_map)开始。
        """
        print("--- 开始完整规划流程 ---")
        if raw_results:
            black_pillar_detections = self._preprocess_raw_data(raw_results)
            if black_pillar_detections is None: return None
            if not self._build_map_from_black_pillars(black_pillar_detections): return None
        elif pillar_map:
            print("2. 使用预设地图进行规划...")
            self.pillar_map = pillar_map
        else:
            print("错误：必须提供视觉数据或预设地图。")
            return None
            
        detailed_path = self._plan_path()
        if not detailed_path:
            print("错误: 未能找到符合所有约束的路径。")
            return None
            
        simplified_path = self._simplify_path(detailed_path)
        physical_path = self._map_to_physical(simplified_path)
        
        print("\n--- 规划流程结束 ---")
        return physical_path