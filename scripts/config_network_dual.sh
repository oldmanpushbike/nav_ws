#!/bin/bash
# 网络配置脚本 - 双 IP 配置 (MID360 + Go2-W)

echo "=========================================="
echo "  配置 enp2s0 双 IP (MID360 + Go2-W)"
echo "=========================================="

CONNECTION_NAME="netplan-enp2s0"
IP_MID360="192.168.1.50"
IP_GO2W="192.168.123.99"
PREFIX="24"

echo "连接名称: $CONNECTION_NAME"
echo "MID360 IP: $IP_MID360/$PREFIX"
echo "Go2-W IP:  $IP_GO2W/$PREFIX"

# 检查连接是否存在
if nmcli connection show | grep -q "$CONNECTION_NAME"; then
    echo "找到连接 '$CONNECTION_NAME'"
    
    # 停止连接
    echo "停止连接..."
    sudo nmcli connection down "$CONNECTION_NAME" 2>/dev/null || true
    
    # 配置双 IP（用逗号分隔）
    echo "配置双 IP..."
    sudo nmcli connection modify "$CONNECTION_NAME" ipv4.addresses "$IP_GO2W/$PREFIX,$IP_MID360/$PREFIX"
    sudo nmcli connection modify "$CONNECTION_NAME" ipv4.gateway ""
    sudo nmcli connection modify "$CONNECTION_NAME" ipv4.dns ""
    sudo nmcli connection modify "$CONNECTION_NAME" ipv4.method manual
    sudo nmcli connection modify "$CONNECTION_NAME" ipv4.never-default yes
    
    # 启用连接
    echo "启用连接..."
    sudo nmcli connection up "$CONNECTION_NAME"
    
    echo -e "\n验证配置..."
    sleep 2
    ip addr show enp2s0 | grep inet
    
    echo -e "\n测试连接..."
    ping -c 2 -W 1 192.168.1.182 && echo "✓ MID360 可达" || echo "✗ MID360 不可达"
    ping -c 2 -W 1 192.168.123.161 && echo "✓ Go2-W 可达" || echo "✗ Go2-W 不可达"
else
    echo "未找到连接 '$CONNECTION_NAME'"
fi

echo -e "\n=========================================="
echo "  配置完成!"
echo "=========================================="
