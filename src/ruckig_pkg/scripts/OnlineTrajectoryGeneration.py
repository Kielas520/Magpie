from copy import copy
 
from ruckig import InputParameter, OutputParameter, Result, Ruckig
 
 
if __name__ == '__main__':
    # Create instances: the Ruckig OTG as well as input and output parameters
    otg = Ruckig(3, 0.01)  # DoFs, control cycle
    inp = InputParameter(3)
    out = OutputParameter(3)
 
    # Set input parameters
    inp.current_position = [0.0, 0.0, 0.5]
    inp.current_velocity = [0.0, -2.2, -0.5]
    inp.current_acceleration = [0.0, 2.5, -0.5]
 
    inp.target_position = [5.0, -2.0, -3.5]
    inp.target_velocity = [0.0, -0.5, -.0]
    inp.target_acceleration = [0.0, 0.0, 0.5]
 
    inp.max_velocity = [1.0, 1.0, 2.0]
    inp.max_acceleration = [1.0, 1.0, 1.0]
    inp.max_jerk = [1.0, 1.0, 1.0]
    
    # 打印表头：时间、位置(x,y,z)、速度(v_x,v_y,v_z)、加速度(a_x,a_y,a_z)
    axis_names = ['x', 'y', 'z'] if otg.degrees_of_freedom == 3 else [f'_{i}' for i in range(otg.degrees_of_freedom)]
    header = ['t'] + \
             [f'{axis_names[i]}' for i in range(otg.degrees_of_freedom)] + \
             [f'v_{axis_names[i]}' for i in range(otg.degrees_of_freedom)] + \
             [f'a_{axis_names[i]}' for i in range(otg.degrees_of_freedom)]
    print('\t'.join(header))
 
    # Generate the trajectory within the control loop
    first_output, out_list = None, []
    res = Result.Working
    while res == Result.Working:
        res = otg.update(inp, out)

        # 输出：时间、位置、速度、加速度
        values = [f'{out.time:0.3f}'] + \
                 [f'{p:0.3f}' for p in out.new_position] + \
                 [f'{v:0.3f}' for v in out.new_velocity] + \
                 [f'{a:0.3f}' for a in out.new_acceleration]
        print('\t'.join(values))
        out_list.append(copy(out))

        out.pass_to_input(inp)

        if not first_output:
            first_output = copy(out)
 
    print(f'Calculation duration: {first_output.calculation_duration:0.1f} [µs]')
    print(f'Trajectory duration: {first_output.trajectory.duration:0.4f} [s]')
  
    # # Plot the trajectory using matplotlib
    # try:
    #     import matplotlib.pyplot as plt
    #     import numpy as np
    #     from pathlib import Path
        
    #     # 提取数据
    #     times = [out.time for out in out_list]
    #     positions = np.array([[out.new_position[i] for out in out_list] for i in range(otg.degrees_of_freedom)])
    #     velocities = np.array([[out.new_velocity[i] for out in out_list] for i in range(otg.degrees_of_freedom)])
    #     accelerations = np.array([[out.new_acceleration[i] for out in out_list] for i in range(otg.degrees_of_freedom)])
        
    #     # 创建图表
    #     fig, axes = plt.subplots(3, otg.degrees_of_freedom, figsize=(5*otg.degrees_of_freedom, 13))
    #     if otg.degrees_of_freedom == 1:
    #         axes = axes.reshape(-1, 1)
        
    #     axis_names = ['x', 'y', 'z'] if otg.degrees_of_freedom == 3 else [f'Axis {i}' for i in range(otg.degrees_of_freedom)]
        
    #     # 在图表上方添加限制参数信息
    #     max_vel_str = ', '.join([f'{axis_names[i]}={v:.2f}' for i, v in enumerate(inp.max_velocity)])
    #     max_acc_str = ', '.join([f'{axis_names[i]}={a:.2f}' for i, a in enumerate(inp.max_acceleration)])
    #     max_jerk_str = ', '.join([f'{axis_names[i]}={j:.2f}' for i, j in enumerate(inp.max_jerk)])
    #     limitation_text = f'Limitations: Max Velocity [{max_vel_str}], Max Acceleration [{max_acc_str}], Max Jerk [{max_jerk_str}]'
    #     fig.suptitle(limitation_text, fontsize=10, y=0.995)
        
    #     for i in range(otg.degrees_of_freedom):
    #         # 位置图
    #         axes[0, i].plot(times, positions[i], 'b-', linewidth=2)
    #         axes[0, i].set_xlabel('Time [s]')
    #         axes[0, i].set_ylabel(f'Position {axis_names[i]} [m/rad]')
    #         axes[0, i].grid(True)
    #         axes[0, i].set_title(f'Position: {axis_names[i]}')
            
    #         # 速度图
    #         axes[1, i].plot(times, velocities[i], 'g-', linewidth=2)
    #         axes[1, i].set_xlabel('Time [s]')
    #         axes[1, i].set_ylabel(f'Velocity {axis_names[i]} [m/s, rad/s]')
    #         axes[1, i].grid(True)
    #         axes[1, i].set_title(f'Velocity: {axis_names[i]}')
            
    #         # 加速度图
    #         axes[2, i].plot(times, accelerations[i], 'r-', linewidth=2)
    #         axes[2, i].set_xlabel('Time [s]')
    #         axes[2, i].set_ylabel(f'Acceleration {axis_names[i]} [m/s², rad/s²]')
    #         axes[2, i].grid(True)
    #         axes[2, i].set_title(f'Acceleration: {axis_names[i]}')
        
    #     plt.tight_layout(rect=[0, 0, 1, 0.98])  # 为标题留出空间
        
    #     # 保存图片
    #     output_dir = Path(__file__).parent / 'output'
    #     output_dir.mkdir(exist_ok=True)
    #     output_path = output_dir / 'trajectory_plot.png'
    #     plt.savefig(output_path, dpi=150, bbox_inches='tight')
    #     print(f'\n轨迹图已保存到: {output_path}')
        
    #     # 可选：显示图片（如果运行在图形环境中）
    #     # plt.show()
        
    # except ImportError:
    #     print('\n警告: matplotlib 未安装，无法生成图片。')
    #     print('请运行: pip install matplotlib')
    # except Exception as e:
    #     print(f'\n绘图时出错: {e}')