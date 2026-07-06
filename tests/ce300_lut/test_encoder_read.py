#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 说明：用于读取 CAN 盒接收的编码器数据并解析角度值
# 数据格式：
# - CAN FD, 8字节数据
# - 帧ID：0xExx（xx为板子ID号）
# - 字节1、2：精读编码器角度值（50倍频）
# - 字节3、4：粗读编码器角度值（50倍频），若是单编码器，该值为0
# - 字节5、6、7、8：圈数值，若是单编码器，该值为0

# python3 test_encoder_read.py --csv encoder_data_0x21.csv --board-id 0x21  // 只接收 0x21设备的 编码器角度数据并记录到 encoder_data.csv 文件

import os
import argparse
import time
import csv

try:
    import can
except ImportError:
    print("python-can 未安装。请先运行: pip install python-can")
    exit(1)

def configure_socketcan(interface: str, bitrate: int, data_bitrate: int):
    """
    配置 socketcan 接口为 CAN FD 模式
    """
    print(f"正在配置 {interface} 速率：仲裁域 {bitrate} bps, 数据域 {data_bitrate} bps ...")
    cmd_down = f"sudo ip link set {interface} down"
    cmd_config = f"sudo ip link set {interface} type can bitrate {bitrate} dbitrate {data_bitrate} fd on"
    cmd_up = f"sudo ip link set {interface} up"
    
    os.system(cmd_down)
    res = os.system(cmd_config)
    os.system(cmd_up)
    
    if res != 0:
        print("警告: 自动配置 CAN 接口失败，可能需要手动配置或检查权限。")
        print(f"请尝试手动执行：\n{cmd_down}\n{cmd_config}\n{cmd_up}")

# 增加全局变量用于累计角度，计算精读/粗读的转速比例
last_fine_angle = {}
last_coarse_angle = {}
accum_fine_angle = {}
accum_coarse_angle = {}

def parse_encoder_data(msg, csv_writer=None, csv_file=None, target_msg_id=0xE20):
    """
    解析接收到的 CAN 报文并计算比例，并记录到CSV
    """
    global last_fine_angle, last_coarse_angle, accum_fine_angle, accum_coarse_angle

    # 检查是否是指定的编码器数据帧 ID
    msg_id = msg.arbitration_id
    if msg_id != target_msg_id:
        return

    board_id = msg_id & 0xFF
    data = msg.data

    if len(data) < 8:
        # 数据长度不符合预期
        return

    # 按大端解析
    fine_val = (data[0] << 8) | data[1]
    coarse_val = (data[2] << 8) | data[3]
    turns_val = (data[4] << 24) | (data[5] << 16) | (data[6] << 8) | data[7]

    # 计算角度值（50倍频）
    fine_angle = fine_val / 50.0
    coarse_angle = coarse_val / 50.0

    # 计算累计角度和比例
    if board_id not in last_fine_angle:
        last_fine_angle[board_id] = fine_angle
        last_coarse_angle[board_id] = coarse_angle
        accum_fine_angle[board_id] = 0.0
        accum_coarse_angle[board_id] = 0.0
    else:
        # 计算增量，处理 0-360° 的跨越（最短路径）
        d_fine = fine_angle - last_fine_angle[board_id]
        if d_fine > 180.0: d_fine -= 360.0
        elif d_fine < -180.0: d_fine += 360.0
        
        d_coarse = coarse_angle - last_coarse_angle[board_id]
        if d_coarse > 180.0: d_coarse -= 360.0
        elif d_coarse < -180.0: d_coarse += 360.0
        
        accum_fine_angle[board_id] += d_fine
        accum_coarse_angle[board_id] += d_coarse
        
        last_fine_angle[board_id] = fine_angle
        last_coarse_angle[board_id] = coarse_angle

    ratio = 0.0
    if abs(accum_coarse_angle[board_id]) > 1.0: # 当粗读变化超过 1° 时计算比例，避免除以零
        ratio = accum_fine_angle[board_id] / accum_coarse_angle[board_id]

    current_time_str = time.strftime('%H:%M:%S')
    print(f"[{current_time_str}] 收到编码器数据 -> 帧ID: 0x{msg_id:03X} (板号: 0x{board_id:02X})")
    print(f"  原始数据: {' '.join([f'{b:02X}' for b in data[:8]])}")
    print(f"  精读编码器值: 0x{fine_val:04X} -> 角度: {fine_angle:.2f}° | 累计转动: {accum_fine_angle[board_id]:.2f}°")
    print(f"  粗读编码器值: 0x{coarse_val:04X} -> 角度: {coarse_angle:.2f}° | 累计转动: {accum_coarse_angle[board_id]:.2f}°")
    print(f"  圈数: {turns_val} (0x{turns_val:08X})")
    if abs(accum_coarse_angle[board_id]) > 1.0:
        print(f"  -> 当前推算传动比 (精读/粗读) ≈ {ratio:.2f} : 1")
    print("")

    if csv_writer is not None:
        timestamp = current_time_str + f".{int(time.time() * 1000) % 1000:03d}"
        csv_writer.writerow([timestamp, f"{fine_angle:.2f}", f"{coarse_angle:.2f}"])
        if csv_file is not None:
            csv_file.flush()

def main():
    parser = argparse.ArgumentParser(description="CAN FD 编码器数据读取测试脚本")
    parser.add_argument("--iface", default="can0", help="CAN 接口名，默认为 can0")
    parser.add_argument("--arb-br", type=int, default=1000000, help="仲裁域波特率，默认 1000000 (1M)")
    parser.add_argument("--data-br", type=int, default=4000000, help="数据域波特率，默认 4000000 (4M)")
    parser.add_argument("--no-config", action="store_true", help="跳过自动配置 ip link 命令")
    parser.add_argument("--csv", default="encoder_data.csv", help="保存数据的CSV文件名，默认为 encoder_data.csv")
    parser.add_argument("--board-id", type=lambda x: int(x, 0), default=0x20, help="要监听的板子ID，默认 0x20（对应的帧ID为 0xE20）")
    
    args = parser.parse_args()

    target_msg_id = 0xE00 | args.board_id

    if not args.no_config:
        configure_socketcan(args.iface, args.arb_br, args.data_br)

    print(f"开始监听接口 {args.iface} ... (按 Ctrl+C 退出)\n")
    try:
        # 打开 socketcan 接口，启用 fd
        bus = can.interface.Bus(channel=args.iface, interface='socketcan', fd=True)
        
        with open(args.csv, mode='a', newline='', encoding='utf-8') as f:
            csv_writer = csv.writer(f)
            # 写入表头，如果文件是空的
            if f.tell() == 0:
                csv_writer.writerow(['Timestamp', 'Fine Angle', 'Coarse Angle'])
            
            while True:
                msg = bus.recv(timeout=1.0)
                if msg is not None:
                    parse_encoder_data(msg, csv_writer, f, target_msg_id)
                
    except KeyboardInterrupt:
        print("\n已退出监听。")
    except can.CanError as e:
        print(f"CAN 接口错误: {e}")
    except Exception as e:
        print(f"发生异常: {e}")
    finally:
        if 'bus' in locals():
            bus.shutdown()

if __name__ == "__main__":
    main()
