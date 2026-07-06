"""
read_encoder_angle.py

CAN FD 编码器角度实时读取与绘图工具。

【使用方法】
1. 基本运行（默认监听 ID 0xE20）：
   python3 read_encoder_angle.py

2. 指定监听的 CAN ID（例如监听 0xE23）：
   python3 read_encoder_angle.py 0xE23
   或
   python3 read_encoder_angle.py E23
   (支持十六进制带 0x 前缀或十进制输入)

【环境要求】
- 依赖库：`can`, `matplotlib`
- 操作系统：
  - Windows：需要接入 Candle 兼容设备。
  - Linux (Ubuntu)：需要提前使用 `setup_can_fd.sh` 或 `ip link` 命令激活 CAN 接口并设置好波特率，且运行环境需要支持图形化显示（X11/WSLg/桌面环境）。

【交互说明】
- 鼠标点击左侧复选框：可以独立切换【粗编码器(Coarse)】和【精编码器(Fine)】曲线的显示。
- 鼠标滚轮向上 / 向下：缩放图表的时间轴（X轴窗口大小）。
- 键盘 `+` / `-` 键：也可以缩放时间轴窗口大小。
"""

import sys
import os
import time
import threading
import queue
from collections import deque

# 尝试导入 matplotlib
try:
    import matplotlib
    import os
    if os.environ.get('DISPLAY'):
        matplotlib.use('TkAgg')  # 如果有显示环境，强制使用 TkAgg
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    MATPLOTLIB_AVAILABLE = True
except ImportError:
    MATPLOTLIB_AVAILABLE = False

# 将项目根目录添加到 sys.path
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(current_dir)
if project_root not in sys.path:
    sys.path.append(project_root)

try:
    from can_bridge.TZCANTransmitter import TZCANTransmitter, BasicConfig
except ImportError:
    print("错误: 无法导入 can_bridge 模块。请确保脚本在 tests 目录下运行，且项目结构正确。")
    sys.exit(1)

# --- 全局配置 ---
MAX_POINTS = 5000  # 图表保留的最大数据点数
UPDATE_INTERVAL_MS = 30 # 绘图刷新间隔 (ms)
TARGET_ID = 0xE20

def parse_args():
    global TARGET_ID
    if len(sys.argv) > 1:
        id_str = sys.argv[1]
        try:
            if id_str.lower().startswith('0x'):
                TARGET_ID = int(id_str, 16)
            else:
                TARGET_ID = int(id_str)
        except ValueError:
            print(f"❌ 错误: 无效的 ID 参数 '{id_str}'。请输入十进制或带 0x 前缀的十六进制数值。")
            sys.exit(1)

def receive_thread_func(transmitter, data_queue, stop_event):
    """
    CAN 接收线程函数
    """
    print(f"接收线程已启动，监听 ID 0x{TARGET_ID:X}...")
    
    while not stop_event.is_set():
        try:
            # 接收 CAN 数据
            success, recv_data = transmitter._receive_can_data(
                target_id=TARGET_ID,
                timeout=0.1, 
                is_ext_frame=True,
                canfd_mode=True
            )
            
            if success and recv_data and len(recv_data) >= 8:
                # 解析角度
                # 第 2、3 字节代表粗编码器角度，大端序
                high_byte_coarse = recv_data[2]
                low_byte_coarse = recv_data[3]
                raw_val_coarse = (high_byte_coarse << 8) | low_byte_coarse
                angle_coarse = raw_val_coarse / 50.0

                # 第 0、1 字节代表精编码器角度，大端序
                high_byte_fine = recv_data[0]
                low_byte_fine = recv_data[1]
                raw_val_fine = (high_byte_fine << 8) | low_byte_fine
                angle_fine = raw_val_fine / 50.0
                
                # 获取当前时间戳
                ts = time.time()
                
                # 放入队列
                data_queue.put((ts, angle_coarse, raw_val_coarse, angle_fine, raw_val_fine, recv_data))
                
        except Exception as e:
            print(f"接收线程异常: {e}")
            time.sleep(1) # 避免死循环刷屏

    print("接收线程已退出。")

def main():
    parse_args()
    
    if not MATPLOTLIB_AVAILABLE:
        print("❌ 错误: 未检测到 matplotlib 库。")
        print("请运行以下命令安装:")
        print("pip install matplotlib")
        return

    print("=== CAN FD 编码器角度实时绘图 ===")
    
    # 1. 初始化 CAN 设备
    backend = 'candle' if os.name == 'nt' else 'socketcan'
    baud_rate = 1000000
    data_baud_rate = 4000000 
    channel_idx = 0
    
    print(f"正在初始化设备 (Backend={backend})...")
    m_dev = None
    try:
        m_dev, ch0, ch1 = TZCANTransmitter.init_can_device(
            baud_rate=baud_rate,
            dbit_baud_rate=data_baud_rate,
            channels=[channel_idx],
            can_type=BasicConfig.TYPE_CANFD,
            backend=backend,
            fd=True
        )
    except Exception as e:
        print(f"初始化失败: {e}")
        return

    bus_handle = ch0 if channel_idx == 0 else ch1
    if bus_handle is None:
        print("错误: 未能获取到 CAN 通道句柄。")
        try: TZCANTransmitter.close_can_device(m_dev)
        except: pass
        return

    # socketcan 的 bus 已经是独立通道，且 msg.channel 是字符串（如 'can0'），会触发过滤 bug
    # candle 的 bus 是多通道共享的，需要传入 channel_id 进行过滤
    actual_channel_id = channel_idx if backend == 'candle' else None
    transmitter = TZCANTransmitter(bus_handle, channel_id=actual_channel_id)
    
    # 2. 准备数据结构
    data_queue = queue.Queue()
    stop_event = threading.Event()
    
    # 绘图数据容器
    times = deque(maxlen=MAX_POINTS)
    angles_coarse = deque(maxlen=MAX_POINTS)
    angles_fine = deque(maxlen=MAX_POINTS)
    start_time = time.time()

    # 3. 启动接收线程
    rx_thread = threading.Thread(
        target=receive_thread_func, 
        args=(transmitter, data_queue, stop_event),
        daemon=True
    )
    rx_thread.start()

    # 4. 配置 Matplotlib
    # 为了给复选框留出空间，调整下布局
    fig, ax = plt.subplots(figsize=(10, 6))
    plt.subplots_adjust(left=0.2) # 左侧留白给 CheckButtons
    
    line_coarse, = ax.plot([], [], 'b-', label='Coarse Angle')
    line_fine, = ax.plot([], [], 'r-', label='Fine Angle')
    
    ax.set_title(f'CAN FD Encoder Angle (ID: 0x{TARGET_ID:X})')
    ax.set_xlabel('Time (s)')
    ax.set_ylabel('Angle (deg)')
    ax.grid(True)
    ax.legend(loc='upper right')
    
    # 添加复选框 (CheckButtons) 切换显示曲线
    from matplotlib.widgets import CheckButtons
    rax = fig.add_axes([0.02, 0.4, 0.14, 0.15]) # [left, bottom, width, height]
    check = CheckButtons(rax, ('Coarse Angle', 'Fine Angle'), (True, True))
    
    def on_check_clicked(label):
        if label == 'Coarse Angle':
            line_coarse.set_visible(not line_coarse.get_visible())
        elif label == 'Fine Angle':
            line_fine.set_visible(not line_fine.get_visible())
        fig.canvas.draw_idle()
        
    check.on_clicked(on_check_clicked)
    
    # 初始化文本显示 (当前值 + 频率)
    text_template = 'Coarse: {:.2f}° (Raw: {})\nFine: {:.2f}° (Raw: {})\nRate: {:.1f} Hz'
    text_obj = ax.text(0.02, 0.95, '', transform=ax.transAxes, verticalalignment='top')
    
    # 速率统计
    last_rate_update_time = [time.time()]
    frame_count = [0]

    def init_plot():
        ax.set_xlim(0, 10)
        ax.set_ylim(0, 360) # 假设角度范围 0-360，可根据实际调整
        return line_coarse, line_fine, text_obj

    def update_plot(frame):
        # 从队列中取出所有新数据
        has_new_data = False
        new_points_count = 0
        
        while not data_queue.empty():
            try:
                ts, angle_coarse, raw_val_coarse, angle_fine, raw_val_fine, raw_bytes = data_queue.get_nowait()
                times.append(ts - start_time)
                angles_coarse.append(angle_coarse)
                angles_fine.append(angle_fine)
                new_points_count += 1
                
                # 记录最后一次的数据用于显示
                current_angle_coarse = angle_coarse
                current_raw_coarse = raw_val_coarse
                current_angle_fine = angle_fine
                current_raw_fine = raw_val_fine
                
                has_new_data = True
            except queue.Empty:
                break
        
        # 计算速率
        frame_count[0] += new_points_count
        now = time.time()
        dt = now - last_rate_update_time[0]
        current_rate = 0.0
        
        # 每 500ms 更新一次速率显示，避免跳动过快
        if dt >= 0.5:
            current_rate = frame_count[0] / dt
            # 保存到函数属性或其他持久化变量中以便在间隔期间保持显示
            update_plot.cached_rate = current_rate
            
            frame_count[0] = 0
            last_rate_update_time[0] = now
        else:
            current_rate = getattr(update_plot, 'cached_rate', 0.0)

        if has_new_data:
            line_coarse.set_data(times, angles_coarse)
            line_fine.set_data(times, angles_fine)
            text_obj.set_text(text_template.format(current_angle_coarse, current_raw_coarse, current_angle_fine, current_raw_fine, current_rate))
            
            # 动态调整 X 轴
            if len(times) > 0:
                # 获取当前的时间窗口大小（默认10秒，可通过滚轮/按键调整）
                window_size = getattr(update_plot, 'window_size', 10)
                ax.set_xlim(max(0, times[-1] - window_size), times[-1] + window_size * 0.05) 
                
                # 动态调整 Y 轴 (可选)
                all_visible_angles = []
                if line_coarse.get_visible() and len(angles_coarse) > 0:
                    all_visible_angles.extend(angles_coarse)
                if line_fine.get_visible() and len(angles_fine) > 0:
                    all_visible_angles.extend(angles_fine)
                    
                if all_visible_angles:
                    min_y = min(all_visible_angles)
                    max_y = max(all_visible_angles)
                    margin = (max_y - min_y) * 0.1 if max_y != min_y else 1.0
                    ax.set_ylim(min_y - margin, max_y + margin)
                
        elif dt >= 0.5: # 即使没有新数据，也要更新速率显示（显示为0）
             # 如果长时间没数据，使用缓存的最后一次角度值
             last_angle_coarse = angles_coarse[-1] if len(angles_coarse) > 0 else 0
             last_angle_fine = angles_fine[-1] if len(angles_fine) > 0 else 0
             text_obj.set_text(text_template.format(last_angle_coarse, "N/A", last_angle_fine, "N/A", current_rate))

        return line_coarse, line_fine, text_obj

    # 添加交互事件处理
    update_plot.window_size = 10 # 默认显示 10 秒
    
    def on_scroll(event):
        if event.button == 'up':
            # 滚轮向上，缩小时间窗口 (放大)
            update_plot.window_size = max(1, update_plot.window_size * 0.9)
        elif event.button == 'down':
            # 滚轮向下，增大时间窗口 (缩小)
            update_plot.window_size = min(MAX_POINTS * UPDATE_INTERVAL_MS / 1000, update_plot.window_size * 1.1)
        
        # 在图表标题上显示当前窗口大小
        ax.set_title(f'CAN FD Encoder Angle (ID: 0x{TARGET_ID:X}) - Window: {update_plot.window_size:.1f}s')

    def on_key(event):
        if event.key == '+' or event.key == '=':
             update_plot.window_size = max(1, update_plot.window_size - 1)
        elif event.key == '-' or event.key == '_':
             update_plot.window_size = update_plot.window_size + 1
        
        ax.set_title(f'CAN FD Encoder Angle (ID: 0x{TARGET_ID:X}) - Window: {update_plot.window_size:.1f}s')

    fig.canvas.mpl_connect('scroll_event', on_scroll)
    fig.canvas.mpl_connect('key_press_event', on_key)

    # 5. 启动动画
    print("启动绘图窗口...")
    print("提示: 使用鼠标滚轮或 +/- 键可调整时间轴缩放")
    ani = FuncAnimation(fig, update_plot, init_func=init_plot, interval=UPDATE_INTERVAL_MS, blit=False, cache_frame_data=False)
    
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        print("正在退出...")
        stop_event.set()
        rx_thread.join(timeout=1.0)
        try:
            TZCANTransmitter.close_can_device(m_dev)
        except:
            pass
        print("程序已关闭。")

if __name__ == "__main__":
    main()
