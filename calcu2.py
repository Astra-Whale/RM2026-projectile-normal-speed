import math
from typing import Tuple

def calculate_ballistic_distance(
    v0: float,           # 初始速度 (m/s)
    angle_deg: float,  # 发射角度 (度)
    target_height: float, # 目标高度 (m)，相对于发射点
    drag_param: float,   # 阻力参数 c = (rho * A * Cd) / (2 * m)  (单位: 1/m)
    g: float = 9.81      # 重力加速度 (m/s^2)
) -> Tuple[float, float, float]:
    """
    使用欧拉法数值模拟计算带空气阻力的弹道。
    ... (函数文档说明同前) ...
    """

    # --- 1. 初始化状态 ---
    angle_rad = math.radians(angle_deg)
    
    x = 0.0
    y = 0.0
    vx = v0 * math.cos(angle_rad)
    vy = v0 * math.sin(angle_rad)
    
    dt = 0.001 
    t = 0.0
    
    # 记录上一步的状态，用于插值
    x_prev, y_prev = 0.0, 0.0
    vx_prev, vy_prev = vx, vy
    
    has_passed_apex = False
    max_steps = 5000  

    apex_height = 0.0

    # --- 2. 模拟循环 ---
    for _ in range(max_steps):
        
        # 存储上一步的状态，用于插值
        x_prev, y_prev = x, y
        vx_prev, vy_prev = vx, vy
        
        # --- 计算当前速度和加速度 ---
        v = math.sqrt(vx**2 + vy**2) 
        
        ax_drag = -drag_param * v * vx if drag_param > 0 else 0
        ay_drag = -drag_param * v * vy if drag_param > 0 else 0
        
        ax = ax_drag
        ay = -g + ay_drag
        
        # --- 欧拉法更新状态 ---
        vx += ax * dt
        vy += ay * dt
        x += vx * dt 
        y += vy * dt
        t += dt

        if y > apex_height:
            apex_height = y
        
        if vy < 0:
            has_passed_apex = True

        # --- 3. 检查命中条件 ---
        hit_condition = False
        if target_height >= 0:
            # 目标在上方或同一高度：必须越过最高点才算
            if has_passed_apex and y <= target_height and y_prev > target_height:
                hit_condition = True
        else:
            # 目标在下方：只要穿过就算
            if y <= target_height and y_prev > target_height:
                hit_condition = True

        if hit_condition:
            # 弹丸在 y_prev 和 y 之间穿过了 target_height
            if (y_prev - y) == 0: # 避免除以零 (虽然在模拟中极不可能)
                fraction = 0
            else:
                fraction = (y_prev - target_height) / (y_prev - y)
            
            # 插值计算击中时的 x 坐标 (距离)
            impact_x = x_prev + (x - x_prev) * fraction
            
            # 插值计算击中时的速度分量
            impact_vx = vx_prev + (vx - vx_prev) * fraction
            impact_vy = vy_prev + (vy - vy_prev) * fraction
            
            # 计算着速和角度
            impact_speed = math.sqrt(impact_vx**2 + impact_vy**2)
            impact_angle_rad = math.atan2(impact_vy, impact_vx) # atan2 确保角度正确
            impact_angle_deg = math.degrees(impact_angle_rad)
            
            return (impact_x, impact_speed, impact_angle_deg, apex_height)
            

    # 如果循环结束仍未击中
    # (在循环中打印警告不是一个好主意，移到循环外)
    # print(f"警告：角度 {angle_deg}° 模拟超时。")
    return (-1.0, -1.0, -1.0, -1.0)  # 表示未命中


# --- 如何使用这个计算器 ---
if __name__ == "__main__":
    
    # --- 输入参数 ---
    initial_velocity = 12.0
    target_height_diff = 0.4
    
    # --- 计算 c 值 (drag_param) ---
    Cd = 0.5
    rho_air = 1.225
    mass_kg = 0.045
    radius_m = 0.021
    Area = math.pi * (radius_m ** 2)

    drag_c_realistic = (rho_air * Area * Cd) / (2 * mass_kg)

    # 将所有输出写入文件
    with open("弹道计算结果.txt", "w", encoding="utf-8") as f:
        f.write("--- 模拟参数 ---\n")
        f.write(f"初速度: {initial_velocity} m/s\n")
        f.write(f"目标高度: {target_height_diff} m\n")
        f.write(f"物体质量: {mass_kg} kg\n")
        f.write(f"阻力系数 c: {drag_c_realistic:.6f} (1/m)\n\n")
        f.write("--- 开始扫描角度 ---\n")

        # --- 修正：循环范围 ---
        # 
        for launch_angle in [i * 3 for i in range(1, 31)]: 
            
            # --- 修正：解包元组 ---
            # 函数返回 (dist, speed, angle) 三个值
            dist, speed, angle, apex = calculate_ballistic_distance(
                initial_velocity, launch_angle, target_height_diff, drag_c_realistic
            )
            
            # --- 修正：写入文件 ---
            # 写入循环中的关键信息
            if dist != -1:
                normal_speed = speed * math.cos(math.radians(angle+67.5))
                # 使用 {:.1f} 格式化角度，使其更整洁
                if normal_speed > 10:
                    # 绿勾表示符合要求
                    f.write(f"✓，符合要求。 角度: {launch_angle:.1f}° -> 距离: {dist:.3f} m ,弹道高点{apex:.2f} m (着速: {speed:.2f} m/s, 角度: {angle:.1f}°)，法向速度分量: {normal_speed:.2f} m/s\n")
                else:
                    # 红叉表示不符合要求
                    f.write(f"✗，不符要求。 角度: {launch_angle:.1f}° -> 距离: {dist:.3f} m ,弹道高点{apex:.2f} m (着速: {speed:.2f} m/s, 角度: {angle:.1f}°)，法向速度分量: {normal_speed:.2f} m/s\n")
            else:
                # 红叉表示未能击中目标
                f.write(f"✗ 角度: {launch_angle:.1f}° -> 未能击中目标。\n")
    
    print("计算完成，结果已保存到 弹道计算结果.txt 文件中。")