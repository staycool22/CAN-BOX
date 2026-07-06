#!/bin/bash
# Setup network interface for CAN-BOX
# This script configures the static IP for the ethernet interface

IFACE="enx9c69d31a3077"
IP="192.168.100.200/24"

echo "Configuring $IFACE..."

# Flush existing IP addresses to avoid duplicates
sudo ip addr flush dev $IFACE

# Set the new static IP
echo "Setting IP to $IP"
sudo ip addr add $IP dev $IFACE

# Bring the interface up
sudo ip link set $IFACE up

echo "Network configuration complete."
ip addr show $IFACE
