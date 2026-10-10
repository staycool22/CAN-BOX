#!/bin/bash

# Setup script for HPM ETH-CAN 4-Channel Bridge
# Requires: 'cannelloni' installed and in PATH
# Requires: sudo privileges for network config

REMOTE_IP="192.168.100.11"
REMOTE_BASE_PORT=20000
LOCAL_BASE_PORT=20000
TIMEOUT_US=20000
VCAN_START=0
VCAN_END=3
LOG_DIR="${HOME}/.cache/t9/cannelloni"

# 1. Load kernel module
echo "Loading vcan module..."
sudo modprobe vcan

# 1.1 Prepare log directory
mkdir -p "$LOG_DIR"

# 2. Setup vcan0 - vcan3
for i in $(seq "$VCAN_START" "$VCAN_END"); do
    IFACE="vcan$i"
    if ! ip link show "$IFACE" > /dev/null 2>&1; then
        echo "Creating $IFACE..."
        sudo ip link add dev "$IFACE" type vcan
    fi
    sudo ip link set up "$IFACE"
    echo "$IFACE is UP"
done

# 3. Stop existing instances for vcan0 - vcan3 only
echo "Stopping existing cannelloni processes for vcan0-vcan3..."
for i in $(seq "$VCAN_START" "$VCAN_END"); do
    IFACE="vcan$i"
    pkill -f "cannelloni -I $IFACE " 2>/dev/null || true
done

# 4. Start 4 instances of cannelloni
echo "Starting cannelloni bridge instances..."

for i in $(seq 0 3); do
    REMOTE_PORT=$((REMOTE_BASE_PORT + i))
    LOCAL_PORT=$((LOCAL_BASE_PORT + i))
    IFACE="vcan$i"
    LOG_FILE="$LOG_DIR/${IFACE}.log"
    
    # -I: CAN Interface
    # -R: Remote IP (HPM Board)
    # -r: Remote Port
    # -l: Local Port
    # -t: Flush timeout in microseconds
    # -S: Sort by sequence number (optional, good for UDP)
    # -C: Data compression (optional, verify if HPM supports it? No, firmware implementation is raw)
    # Note: Do NOT use -C or encryption if firmware doesn't support it.
    
    CMD="cannelloni -I $IFACE -R $REMOTE_IP -r $REMOTE_PORT -l $LOCAL_PORT -t $TIMEOUT_US"
    echo "Running: $CMD"
    nohup $CMD > "$LOG_FILE" 2>&1 &
    PID=$!
    echo "Started bridge: $IFACE <-> $REMOTE_IP:$REMOTE_PORT (local UDP $LOCAL_PORT, PID: $PID, log: $LOG_FILE)"
done

echo "Done. 4 Channels ready."
echo "Use 'TZETHCANTransmitter' in your Python script to control baud rate and send data."
echo "Mapping:"
echo "  vcan0 -> $REMOTE_IP:20000 (local UDP 20000, remote ch0)"
echo "  vcan1 -> $REMOTE_IP:20001 (local UDP 20001, remote ch1)"
echo "  vcan2 -> $REMOTE_IP:20002 (local UDP 20002, remote ch2)"
echo "  vcan3 -> $REMOTE_IP:20003 (local UDP 20003, remote ch3)"
