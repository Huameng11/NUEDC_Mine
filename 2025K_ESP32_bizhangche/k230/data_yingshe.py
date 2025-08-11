def map_logical_to_physical_final(logical_path):
   
    physical_path = []
    for lx, ly in logical_path:
        # 应用最终的转换公式
        px = 0.5 * lx +1
        py = 0.5 * ly - 0.25
        physical_path.append((round(px, 3), round(py, 3)))
    return physical_path

# --- 主程序 ---
if __name__ == "__main__":
    # 使用我们之前得到的简化逻辑路径作为输入
    simplified_logical_path = [
        (-2.0, 0.5), (0.5, 0.5) ,(0.5, -0.5) , (2.5, -0.5), (2.5, 1.5) ,(3.5, 1.5)
    ]

    # 执行最终的坐标映射
    physical_waypoints = map_logical_to_physical_final(simplified_logical_path)

    # --- 打印结果 ---
    print("--- 逻辑路径点 -> 最终物理坐标（单位：米）---")
    print(f"{'逻辑坐标 (lx, ly)':<20} -> {'物理坐标 (px, py)':<20}")
    print("-" * 45)
    for i in range(len(simplified_logical_path)):
        logical_point = simplified_logical_path[i]
        physical_point = physical_waypoints[i]
        print(f"{str(logical_point):<20} -> {str(physical_point):<20}")