"""
多通道 CAN FD 收发测试 (HPM UDP)

此脚本用于测试 CAN/CAN FD 的发送和接收功能，特别是针对 HPM UDP (以太网) 接口进行了优化。
它能以指定频率发送报文，并同时接收和统计传入的报文。默认使用 CAN FD 模式。

用法:
  python tests/can_hpm_udp_test.py [选项]

选项:
  -c, --channels   逗号分隔的通道索引列表 (默认: 0,1,2)
  -f, --freq       每通道的发送频率 (Hz)。0 = 仅接收 (默认: 0)
  -l, --len        发送数据长度 (字节) (默认: 64)
  --count          发送的报文数量 (默认: 无限制)
  --baud           仲裁域波特率 (默认: 1000000)
  --dbaud          数据域波特率 (默认: 4000000)
  --std            启用标准 CAN 模式 (默认: CAN FD 模式)
  --device         设备类型 (默认: TZETHCAN，可选: TZUSB2CAN, TZETHCAN)
  --ip             目标板 IP 地址 (如果使用 TZETHCAN 且与默认不一致时使用)

示例:
  1. 仅在通道 0, 1, 2 上接收 (默认行为):
     python3 can_hpm_udp_test.py --baud 1000000 --dbaud 5000000 --ip 192.168.100.14

  2. 在通道 0 上以 1000Hz 频率发送 64 字节数据，并同时接收 (CAN FD):
     python3 can_hpm_udp_test.py -c 0 -f 1000 -l 64 --baud 1000000 --dbaud 5000000 --ip 192.168.100.14

  3. 在通道 0 上以 10Hz 频率发送 8 字节标准 CAN 数据:
     python3 can_hpm_udp_test.py -c 0 -f 10 -l 8 --baud 1000000 --std --ip 192.168.100.14

  4. 使用 TZUSB2CAN 设备，在通道 0 和 1 上以 5000Hz 发送 10000 帧:
     python3 can_hpm_udp_test.py -c 0,1 -f 5000 --count 10000 --device TZUSB2CAN --ip 192.168.100.14
"""

import sys
import os
import time
import threading
import argparse
import socket

# Add parent directory to path to import tzcan
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))

try:
    import can
except ImportError:
    print("Please install python-can: pip install python-can")
    sys.exit(1)

try:
    from tzcan import CANMessageTransmitter
except ImportError:
    print("Cannot import tzcan. Please check your path.")
    sys.exit(1)

# Global stats
stats = {}
stop_event = threading.Event()

class ChannelStats:
    def __init__(self):
        self.rx_count = 0
        self.tx_count = 0

def receive_thread(bus, channel_index):
    """
    Receive data from a specific CAN channel and count it.
    """
    global stats
    print(f"Start receiving on channel {channel_index}")
    
    # Initialize count if not present
    if channel_index not in stats:
        stats[channel_index] = ChannelStats()
        
    while not stop_event.is_set():
        try:
            msg = bus.recv(1.0) # Timeout 1s
            if msg:
                # Increment count without lock
                stats[channel_index].rx_count += 1
                
                # Yield CPU slightly to prevent tight RX loop from starving TX
                if stats[channel_index].rx_count % 100 == 0:
                    time.sleep(0)
                    
                # Optional: Print received message (commented out for high speed performance)
                # print(f"[{channel_index}] {msg}")
        except Exception as e:
            print(f"Error on channel {channel_index}: {e}")
            break

def send_thread(bus, channel_index, frequency, data_len, tx_count_limit=None, is_fd=True):
    """
    Send data to a specific CAN channel at a fixed frequency.
    """
    global stats
    print(f"Start sending on channel {channel_index} at {frequency}Hz, len={data_len}, fd={is_fd}")
    if tx_count_limit:
        print(f"[{channel_index}] TX Limit: {tx_count_limit} frames")

    # Initialize count if not present
    if channel_index not in stats:
        stats[channel_index] = ChannelStats()

    # Pre-build message
    data = [i % 255 for i in range(data_len)]
    try:
        numeric_id = int(''.join(filter(str.isdigit, str(channel_index))))
    except ValueError:
        numeric_id = 0
    msg = can.Message(
        arbitration_id=0x100 + numeric_id, 
        data=bytes(data),
        is_extended_id=False,
        is_fd=is_fd,
        bitrate_switch=is_fd
    )
    
    # Fast path for SocketCAN
    fast_send = False
    raw_data = None
    if hasattr(bus, 'socket'):
        try:
            from can.interfaces.socketcan.utils import build_can_frame
            raw_data = build_can_frame(msg)
            fast_send = True
            print(f"[{channel_index}] Fast-path SocketCAN send enabled")
        except ImportError:
            pass
    
    target_period = 1.0 / frequency
    batch_size = 1
    
    # Batching strategy for high frequency
    if frequency > 1000:
        # Aim for ~2ms per batch to reduce system call overhead and sleep jitter
        batch_size = int(frequency * 0.002) 
        if batch_size < 1: batch_size = 1
        target_period = batch_size / frequency
        print(f"[{channel_index}] Batching enabled: {batch_size} msgs per {target_period*1000:.2f}ms")

    next_batch_time = time.perf_counter()

    while not stop_event.is_set():
        # Check TX limit
        if tx_count_limit is not None:
             if stats[channel_index].tx_count >= tx_count_limit:
                 time.sleep(0.05)
                 continue

        # Send batch
        for _ in range(batch_size):
            if tx_count_limit is not None:
                 if stats[channel_index].tx_count >= tx_count_limit:
                     break

            try:
                if fast_send:
                    try:
                        bus.socket.send(raw_data)
                        stats[channel_index].tx_count += 1
                    except BlockingIOError:
                        pass # Buffer full
                else:
                    bus.send(msg)
                    stats[channel_index].tx_count += 1
            except can.CanError as e:
                # print(f"TX Error {channel_index}: {e}")
                pass # Buffer full or similar
            except Exception as e:
                # Suppress blocking IO errors which might bubble up
                if isinstance(e, BlockingIOError):
                    pass
                else:
                    print(f"TX Exception {channel_index}: {e}")
                    break
        
        # Timing control
        next_batch_time += target_period
        now = time.perf_counter()
        remaining = next_batch_time - now
        
        if remaining > 0.002:
            # If we have plenty of time, yield CPU properly
            time.sleep(remaining - 0.001)
            # Then busy wait the last 1ms
            while time.perf_counter() < next_batch_time:
                if stop_event.is_set():
                    break
                time.sleep(0) # Yield GIL
        elif remaining > 0:
            # Busy wait for high precision, but explicitly yield GIL often
            while time.perf_counter() < next_batch_time:
                if stop_event.is_set():
                    break
                time.sleep(0) # Yield GIL

def main():
    parser = argparse.ArgumentParser(description="Multi-channel CAN FD Send/Receive Test (HPM UDP)")
    parser.add_argument('-c', '--channels', default="0,1,2", help="Comma separated list of channel indices (default: 0,1,2)")
    parser.add_argument('-f', '--freq', type=float, default=0, help='TX Frequency per channel in Hz. 0 = RX only (default: 0)')
    parser.add_argument('-l', '--len', type=int, default=64, help='TX Data length in bytes (default: 64)')
    parser.add_argument('--count', type=int, default=None, help='Number of packets to send (default: unlimited)')
    parser.add_argument('--baud', type=int, default=1000000, help='Arbitration Baud Rate (default: 1M)')
    parser.add_argument('--dbaud', type=int, default=4000000, help='Data Baud Rate (default: 4M)')
    parser.add_argument('--std', action='store_true', default=False, help='Enable standard CAN mode (default: CAN FD)')
    parser.add_argument('--device', type=str, default="TZETHCAN", help='Device type: TZETHCAN or TZUSB2CAN (default: TZETHCAN)')
    parser.add_argument('--ip', type=str, default=None, help='Target IP for TZETHCAN config (e.g. 192.168.100.10)')
    
    args = parser.parse_args()
    
    try:
        channels_raw = args.channels.split(',')
        channels = []
        for x in channels_raw:
            x = x.strip()
            # 兼容数字字符串（如 '0'）和直接指定的接口名（如 'vcan0'）
            if x.isdigit():
                channels.append(int(x))
            else:
                channels.append(x)
    except Exception as e:
        print(f"Invalid channel list format: {e}")
        sys.exit(1)
        
    baud_rate = args.baud
    data_baud_rate = args.dbaud
    fd = not args.std
    
    try:
        DeviceClass = CANMessageTransmitter.choose_can_device(args.device)
    except ValueError as e:
        print(f"Error: {e}")
        sys.exit(1)

    print(f"Initializing CAN interfaces: {channels} at {baud_rate}/{data_baud_rate} bps (FD={fd}) using {args.device}...")
    
    # Initialize DeviceClass
    try:
        ret = DeviceClass.init_can_device(
            baud_rate=baud_rate,
            dbit_baud_rate=data_baud_rate,
            fd=fd,
            channels=channels,
            target_ip=args.ip
        )
        m_dev = ret[0]
        
    except Exception as e:
        print(f"Failed to initialize CAN devices: {e}")
        return

    buses = m_dev.get('buses', {})
    if not buses:
        print("No buses initialized.")
        return

    # Increase socketcan receive buffer to prevent drops at high frequencies
    for ch_idx, bus in buses.items():
        if hasattr(bus, 'socket'):
            try:
                # 8MB receive buffer, 8MB send buffer
                bus.socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8388608)
                bus.socket.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8388608)
                print(f"[{ch_idx}] Set socket RX/TX buffer to 8MB")
            except Exception as e:
                print(f"[{ch_idx}] Could not set socket buffers: {e}")

    print(f"Successfully opened {len(buses)} interfaces: {list(buses.keys())}")

    # Start threads
    threads = []
    
    # 1. Start Receive Threads
    for ch_idx, bus in buses.items():
        t = threading.Thread(target=receive_thread, args=(bus, ch_idx))
        t.daemon = True
        t.start()
        threads.append(t)
        
    # 2. Start Send Threads (if freq > 0)
    if args.freq > 0:
        print(f"Starting TX threads at {args.freq} Hz, payload {args.len} bytes")
        for ch_idx, bus in buses.items():
            t = threading.Thread(target=send_thread, args=(bus, ch_idx, args.freq, args.len, args.count, fd))
            t.daemon = True
            t.start()
            threads.append(t)
        
    print("Running... Press Ctrl+C to exit.")
    
    try:
        last_stats = {} # Map channel -> (rx_count, tx_count)
        while True:
            time.sleep(1)
            
            # Print statistics
            current_stats_snapshot = {}
            for ch, stat in stats.items():
                current_stats_snapshot[ch] = (stat.rx_count, stat.tx_count)
            
            # Calculate rate
            output_parts = []
            for ch in sorted(current_stats_snapshot.keys()):
                curr_rx, curr_tx = current_stats_snapshot[ch]
                last_rx, last_tx = last_stats.get(ch, (0, 0))
                
                diff_rx = curr_rx - last_rx
                diff_tx = curr_tx - last_tx
                
                part = f"CH{ch}: RX {curr_rx} ({diff_rx}/s)"
                if args.freq > 0:
                    part += f" | TX {curr_tx} ({diff_tx}/s)"
                output_parts.append(part)
            
            if output_parts:
                print(" | ".join(output_parts))
            
            last_stats = current_stats_snapshot
            
    except KeyboardInterrupt:
        print("\nStopping...")
        stop_event.set()
        time.sleep(0.5) # Give threads time to stop
        
        DeviceClass.close_can_device(m_dev)
        print("Final Statistics:")
        for ch in sorted(stats.keys()):
            print(f"Channel {ch}: RX {stats[ch].rx_count}, TX {stats[ch].tx_count}")
        print("Done.")

if __name__ == "__main__":
    main()
