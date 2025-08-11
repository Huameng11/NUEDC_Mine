# auto_planner.py (已修改为标定法)

import heapq
import math

class AutoPlanner:
    """
    一个完全集成的自动避障小车路径规划库。
    功能：输入模型原始检测数据，输出最终的物理世界坐标路径。
    """

    def __init__(self, start_pos=(-1, 1.5), end_pos=(3, 1.5)):
        """
        初始化规划器。
        """
        self.start_pos = start_pos
        self.end_pos = end_pos
        self.pillar_map = {}

        # ====================================================================
        # === 步骤 1: 在这里手动标定9个柱子在图像中的像素坐标 (x, y) ===
        # ====================================================================
        # - 请根据您自己的摄像头画面，用画图工具获取并修改这些值
        # - 顺序为从左到右，从上到下（即从远到近）
        # - (逻辑坐标_x, 逻辑坐标_y): (像素坐标_x, 像素坐标_y)
        self.GRID_MAP_PIXELS = {
            # --- 后排 (离摄像头最远) ---
            (0, 0):(197,174) ,  # 左后
            (1, 0): (293,174),  # 中后
            (2, 0): (392,172),  # 右后
            # --- 中排 ---
            (0, 1): (153,187),  # 左中
            (1, 1): (277,181),  # 中中
            (2, 1): (408,177),  # 右中
            # --- 前排 (离摄像头最近) ---
            (0, 2): (62,202),  # 左前
            (1, 2): (242,195),  # 中前
            (2, 2): (438,197),  # 右前
        }
        # ======================= 标定结束 ===========================

    def _preprocess_raw_data(self, raw_result_dict):
        print("1. 正在预处理模型原始数据...")
        if not isinstance(raw_result_dict, dict) or not all(k in raw_result_dict for k in ['scores', 'idx', 'boxes']):
            print("  错误: 输入的原始数据格式不正确。")
            return None

        label_map = {0: '0', 1: '1'} # 假设 '0' 是黑柱
        num_detections = len(raw_result_dict['scores'])
        
        clean_detections = []
        for i in range(num_detections):
            try:
                clean_dict = {
                    'box': list(raw_result_dict['boxes'][i]),
                    'label': label_map.get(raw_result_dict['idx'][i], 'none'),
                    'score': float(raw_result_dict['scores'][i])
                }
                clean_detections.append(clean_dict)
            except (KeyError, IndexError) as e:
                print(f"  警告: 解析第 {i} 个检测结果时出错: {e}")
                continue
        
        black_pillar_detections = [d for d in clean_detections if d['label'] == '0']
        
        if len(black_pillar_detections) < 1: # 只要有黑柱就尝试建图
            print(f"  信息: 未检测到黑柱，无法规划路径。")
            return None
        
        print(f"  成功筛选出 {len(black_pillar_detections)} 个黑柱进行建图。")
        return black_pillar_detections

    # ====================================================================
    # === 步骤 2: 重写建图函数，使用标定法替代聚类法 ===
    # ====================================================================
    def _build_map_from_black_pillars(self, black_pillar_detections):
        """根据检测到的黑柱，使用预先标定的坐标来重建地图。"""
        print("2. 正在根据标定点重建地图...")

        # 初始化一个全为白柱的3x3地图
        self.pillar_map = {(c, r): '白柱' for r in range(3) for c in range(3)}

        # 计算两个点之间的距离平方
        def distance_sq(p1, p2):
            return (p1[0] - p2[0])**2 + (p1[1] - p2[1])**2

        # 遍历所有检测到的黑柱
        for det in black_pillar_detections:
            box = det['box']
            # 计算黑柱的中心点像素坐标
            cx = (box[0] + box[2]) / 2
            cy = (box[1] + box[3]) / 2
            detected_point = (cx, cy)

            # 寻找离这个黑柱最近的标定点
            closest_grid_pos = None
            min_dist = float('inf')

            for grid_pos, calib_point in self.GRID_MAP_PIXELS.items():
                dist = distance_sq(detected_point, calib_point)
                if dist < min_dist:
                    min_dist = dist
                    closest_grid_pos = grid_pos
            
            # 如果找到了最近的标定点，就在逻辑地图中将其标记为黑柱
            if closest_grid_pos:
                print(f"  -> 检测点({int(cx)}, {int(cy)}) 匹配到逻辑坐标 {closest_grid_pos}")
                self.pillar_map[closest_grid_pos] = '黑柱'
        
        print("  成功构建地图。")
        # 打印最终地图以供调试
        for r in range(3):
            # 构建一个简单的字符串列表，不进行复杂的对齐
            row_list = [self.pillar_map.get((c, r), 'N/A') for c in range(3)]
            # 将列表拼接成字符串
            row_str = "  ".join(row_list)
            # 使用 format 方法来兼容不同版本的 Python/MicroPython
            print("  [{}]".format(row_str))

        return True

    # --- 路径规划、简化、映射部分保持不变 ---
    def _plan_path(self):
        # ... (此函数无需修改) ...
        print("3. 正在规划详细路径...")
        class Node:
            def __init__(self,pos,parent=None,g=0,h=0,ct=0): self.pos,self.parent,self.g,self.h,self.ct=pos,parent,g,h,ct; self.f=g+h
            def __lt__(self,o): return (self.f,self.h)<(o.f,o.h)
        def h(a,b): return abs(a[0]-b[0])+abs(a[1]-b[1])
        start_int,end_int=(int(self.start_pos[0]*2),int(self.start_pos[1]*2)),(int(self.end_pos[0]*2),int(self.end_pos[1]*2))
        open_list,g_scores,pillar_map,ct_limit=[],{start_int:0},self.pillar_map,1
        heapq.heappush(open_list,Node(start_int,g=0,h=h(start_int,end_int)))
        while open_list:
            curr=heapq.heappop(open_list)
            if curr.pos==end_int:
                path=[]
                while curr is not None: path.append(curr.pos); curr=curr.parent
                return [(x/2.0,y/2.0) for x,y in path[::-1]]
            for move in [(1,0),(-1,0),(0,1),(0,-1)]:
                neighbor=(curr.pos[0]+move[0],curr.pos[1]+move[1])
                if not(-1<=neighbor[0]<=5 and -1<=neighbor[1]<=5):
                    if neighbor!=end_int: continue
                if neighbor[0]%2==0 and neighbor[1]%2==0: continue
                ix,iy=curr.pos; nx,ny=neighbor; is_blocked=False
                if 1<=ix<=3 and 1<=iy<=3 and 1<=nx<=3 and 1<=ny<=3:
                    if ix==nx:
                        py=(iy+ny)//2//2;px_l=(ix-1)//2;px_r=(ix+1)//2
                        if pillar_map.get((px_l,py))=='黑柱' and pillar_map.get((px_r,py))=='黑柱': is_blocked=True
                    elif iy==ny:
                        px=(ix+nx)//2//2;py_b=(iy-1)//2;py_t=(iy+1)//2
                        if pillar_map.get((px,py_b))=='黑柱' and pillar_map.get((px,py_t))=='黑柱': is_blocked=True
                if is_blocked: continue
                ct_new=curr.ct
                if curr.parent:
                    if(curr.pos[0]-curr.parent.pos[0],curr.pos[1]-curr.parent.pos[1])!=(neighbor[0]-curr.pos[0],neighbor[1]-curr.pos[1]):
                        if curr.pos in {(-1,5),(5,5),(-1,-1),(5,-1)}: ct_new+=1
                if ct_new>ct_limit: continue
                g_new=curr.g+1
                if g_new<g_scores.get((neighbor,ct_new),float('inf')):
                    g_scores[(neighbor,ct_new)]=g_new
                    heapq.heappush(open_list,Node(neighbor,curr,g=g_new,h=h(neighbor,end_int),ct=ct_new))
        return None


    def _simplify_path(self, path):
        # ... (此函数无需修改) ...
        print("4. 正在简化路径...")
        if len(path)<3: return path
        simplified = [[path[0][0]-1.1,path[0][1]]]
        for i in range(1,len(path)-1):
            v1=(path[i][0]-path[i-1][0],path[i][1]-path[i-1][1])
            v2=(path[i+1][0]-path[i][0],path[i+1][1]-path[i][1])
            norm_v1=(v1[0]/max(abs(v1[0]),1e-9),v1[1]/max(abs(v1[1]),1e-9))
            norm_v2=(v2[0]/max(abs(v2[0]),1e-9),v2[1]/max(abs(v2[1]),1e-9))
            if round(norm_v1[0],5)!=round(norm_v2[0],5) or round(norm_v1[1],5)!=round(norm_v2[1],5):
                simplified.append(path[i])
        simplified.append([path[-1][0]+1.0,path[-1][1]])
        return simplified

    def _map_to_physical(self, logical_path):
        # ... (此函数无需修改) ...
        print("5. 正在映射为物理坐标...")
        physical_path=[]
        for lx,ly in logical_path:
            px=0.5*lx+1.1; py=0.5*ly-0.25
            physical_path.append((round(px,3),round(py,3)))
        return physical_path

    def run(self, raw_results):
        print("--- 开始完整规划流程 (从原始数据) ---")
        black_pillar_detections = self._preprocess_raw_data(raw_results)
        if black_pillar_detections is None:
            return None
        if not self._build_map_from_black_pillars(black_pillar_detections):
            return None
        detailed_path = self._plan_path()
        if not detailed_path:
            print("错误: 未能找到符合所有约束的路径。")
            return None
        simplified_path = self._simplify_path(detailed_path)
        physical_path = self._map_to_physical(simplified_path)
        print("--- 规划流程结束 ---")
        return physical_path