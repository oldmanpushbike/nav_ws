#!/bin/bash
# 网络配置脚本 - 固定 enp2s0 为手动 IP

echo "=========================================="
echo "  配置 enp2s0 静态 IP"
echo "=========================================="

CONNECTION_NAME="netplan-enp2s0"
IP="192.168.1.50"
PREFIX="24"

echo "连接名称: $CONNECTION_NAME"
echo "IP 地址: $IP/$PREFIX"

# 检查连接是否存在
if nmcli connection show | grep -q "$CONNECTION_NAME"; then
    echo "找到连接 '$CONNECTION_NAME'"
    
    # 停止连接
    echo "停止连接..."
    sudo nmcli connection down "$CONNECTION_NAME" 2>/dev/null || true
    
    # 配置静态 IP
    echo "配置静态 IP..."
    sudo nmcli connection modify "$CONNECTION_NAME" ipv4.addresses "$IP/$PREFIX"
    sudo nmcli connection modify "$CONNECTION_NAME" ipv4.gateway ""
    sudo nmcli connection modify "$CONNECTION_NAME" ipv4.dns ""
    sudo nmcli connection modify "$CONNECTION_NAME" ipv4.method manual
    
    # 启用连接
    echo "启用连接..."
    sudo nmcli connection up "$CONNECTION_NAME"
    
    echo -e "\n验证配置..."
    sleep 2
    ip addr show enp2s0 | grep inet
    
    echo -e "\n测试雷达连接..."
    ping -c 3 192.168.1.182
    
else
    echo "未找到连接 '$CONNECTION_NAME'，尝试创建新连接..."
    
    # 创建新连接
    sudo nmcli connection add type ethernet ifname enp2s0 con-name "$CONNECTION_NAME"
    sudo nmcli connection modify "$CONNECTION_NAME" ipv4.addresses "$IP/$PREFIX"
    sudo nmcli connection modify "$CONNECTION_NAME" ipv4.gateway ""
    sudo nmcli connection modify "$CONNECTION_NAME" ipv4.dns ""
    sudo nmcli connection modify "$CONNECTION_NAME" ipv4.method manual
    sudo nmcli connection up "$CONNECTION_NAME"
    
    echo -e "\n验证配置..."
    sleep 2
    ip addr show enp2s0 | grep inet
fi

echo -e "\n=========================================="
echo "  配置完成!"
echo "=========================================="
