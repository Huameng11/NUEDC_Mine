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

        Args:
            start_pos (tuple): 车辆的逻辑起点 (x, y)。
            end_pos (tuple): 车辆的逻辑终点 (x, y)。
        """
        self.start_pos = start_pos
        self.end_pos = end_pos
        self.pillar_map = {}

    def _preprocess_raw_data(self, raw_result_dict):
       
        print("1. 正在预处理模型原始数据...")
        
        if not isinstance(raw_result_dict, dict) or not all(k in raw_result_dict for k in ['scores', 'idx', 'boxes']):
            print("  错误: 输入的原始数据格式不正确，应为包含 'scores', 'idx', 'boxes' 的字典。")
            return None

        label_map = {0: '0', 1: '1'}
        num_detections = len(raw_result_dict['scores'])
        
        clean_detections = []
        for i in range(num_detections):
            try:
                clean_dict = {
                    'box': list(raw_result_dict['boxes'][i]), # 直接用索引i
                    'label': label_map.get(raw_result_dict['idx'][i], 'none'),
                    'score': float(raw_result_dict['scores'][i])
                }
                clean_detections.append(clean_dict)
            except (KeyError, IndexError) as e:
                print(f"  警告: 解析第 {i} 个检测结果时出错: {e}")
                continue
        
        black_pillar_detections = [d for d in clean_detections if d['label'] == '0']
        
        # ★★★ Bug修复点：现在我们检查的是检测到的黑柱数量 ★★★
        if len(black_pillar_detections) < 5:
            # 这个不再是致命错误，只是信息不足，所以返回None让主循环继续
            print(f"  信息: 检测到的黑柱数量为 {len(black_pillar_detections)}，不足5个，无法规划路径。")
            return None
        
        # 如果黑柱多于5个，可能是误识别，只取分数最高的5个
        if len(black_pillar_detections) > 5:
            print(f"  警告: 检测到 {len(black_pillar_detections)} 个黑柱，超过5个。将只使用分数最高的5个。")
            black_pillar_detections.sort(key=lambda x: x['score'], reverse=True)
            black_pillar_detections = black_pillar_detections[:5]

        print(f"  成功筛选出 {len(black_pillar_detections)} 个黑柱进行建图。")
        return black_pillar_detections

    @staticmethod
    def _find_cluster_centers(coords, n_clusters=3):
        """简单的聚类函数，用于从一组坐标中找到n个聚类的中心。"""
        sorted_coords = sorted(list(set(coords)))
        if len(sorted_coords) < n_clusters: return []
        gaps = [sorted_coords[i+1] - sorted_coords[i] for i in range(len(sorted_coords)-1)]
        gap_indices = sorted(range(len(gaps)), key=lambda i: gaps[i], reverse=True)[:n_clusters-1]
        clusters, start_index = [], 0
        for index in sorted(gap_indices):
            clusters.append(sorted_coords[start_index : index+1])
            start_index = index + 1
        clusters.append(sorted_coords[start_index:])
        centers = [sum(cluster) / len(cluster) for cluster in clusters]
        return sorted(centers)

    def _build_map_from_black_pillars(self, black_pillar_detections):
        """根据5个黑柱的像素坐标，重建完整的3x3场地地图。"""
        print("2. 正在根据黑柱位置重建地图...")

        black_pillar_coords = []
        for det in black_pillar_detections:
            box = det['box']
            cx = (box[0] + box[2]) / 2
            cy = (box[1] + box[3]) / 2
            black_pillar_coords.append((cx, cy))
            
        print(black_pillar_coords)
        x_coords = [p[0] for p in black_pillar_coords]
        y_coords = [p[1] for p in black_pillar_coords]

        col_centers = self._find_cluster_centers(x_coords, n_clusters=3)
        row_centers = self._find_cluster_centers(y_coords, n_clusters=3)

        if len(col_centers) != 3 or len(row_centers) != 3:
            print("  错误：无法从5个黑柱中准确推断出3x3网格。")
            return False

        reconstructed_map_rc = [[None for _ in range(3)] for _ in range(3)]
        for px, py in black_pillar_coords:
            col_index = min(range(3), key=lambda i: abs(px - col_centers[i]))
            row_index = min(range(3), key=lambda i: abs(py - row_centers[i]))
            reconstructed_map_rc[row_index][col_index] = '黑柱'

        self.pillar_map = {}
        for r in range(3):
            for c in range(3):
                if reconstructed_map_rc[r][c] is None:
                    reconstructed_map_rc[r][c] = '白柱'
                self.pillar_map[(c, r)] = reconstructed_map_rc[r][c]
        print("  成功构建地图。")
        return True

    # 路径规划、简化、映射部分保持不变 (为简洁省略其内部代码)
    def _plan_path(self):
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
        print("4. 正在简化路径...")
        if len(path)<3: return path
        simplified = [[path[0][0]-1.0,path[0][1]]]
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
        print("5. 正在映射为物理坐标...")
        physical_path=[]
        for lx,ly in logical_path:
            px=0.5*lx+1.0; py=0.5*ly-0.25
            physical_path.append((round(px,3),round(py,3)))
        return physical_path

    def run(self, raw_results):
        """
        【已更新】执行完整的规划流程，接收模型原始数据。

        Args:
            raw_results (list): 来自目标检测模型的原始输出列表。

        Returns:
            list or None: 最终的物理世界坐标路径点列表。
        """
        print("--- 开始完整规划流程 (从原始数据) ---")
        # 1. 预处理原始数据，并筛选出5个黑柱
        black_pillar_detections = self._preprocess_raw_data(raw_results)
        if black_pillar_detections is None:
            return None # 如果预处理失败（例如黑柱数量不对），则终止

        # 2. 根据5个黑柱重建地图
        if not self._build_map_from_black_pillars(black_pillar_detections):
            return None

        # 3. 规划详细路径
        detailed_path = self._plan_path()
        if not detailed_path:
            print("错误: 未能找到符合所有约束的路径。")
            return None

        # --- 使用 .format() 方法进行打印，以保证兼容性 ---

        # 打印详细路径
        detailed_path_str = " -> ".join(["({:.1f}, {:.1f})".format(x, y) for x, y in detailed_path])
        print("  -> 详细路径: {}".format(detailed_path_str))

        # 4. 简化路径
        simplified_path = self._simplify_path(detailed_path)
        # 打印简化路径
        simplified_path_str = " -> ".join(["({:.1f}, {:.1f})".format(x, y) for x, y in simplified_path])
        print("  -> 简化路径: {}".format(simplified_path_str))

        # 5. 映射为物理坐标
        physical_path = self._map_to_physical(simplified_path)
        # 打印物理路径
        physical_path_str = " -> ".join([str(p) for p in physical_path])
        print("  -> 物理路径: {}".format(physical_path_str))

        print("--- 规划流程结束 ---")
        return physical_path

# ============================================================================
# ======================== 如何在您的主程序中使用这个库 ========================
# ============================================================================

if __name__ == '__main__':
    # 1. (在您的主程序中) 从AI模型获得原始检测数据 (raw_results)
    #    这里我们使用Numpy来模拟真实的模型输出
    mock_raw_results = {
            'boxes': [[155, 680, 205, 880],[402, 685, 452, 885],[400, 310, 450, 510],[650, 223, 700, 423],[405, 5, 455, 205]], 
            'idx': [0,0,0,0,0], 
            'scores': [0.95,0.99,0.88,0.98,0.95], # 黑
           
    }

    # 2. (在您的主程序中) 创建一个 AutoPlanner 实例
    planner = AutoPlanner(start_pos=(-1, 1.5), end_pos=(3, 1.5))

    # 3. (在您的主程序中) 只需一步调用，传入原始数据
    final_physical_path = planner.run(mock_raw_results)

    # 4. (在您的主程序中) 使用最终结果
    if final_physical_path:
        print("\n=============== 最终输出的物理坐标路径点 ===============")
        print(final_physical_path)
        print("=" * 55)
    else:
        print("\n=============== 规划失败 ===============")
