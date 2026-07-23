echo "=== 1. eth0 状态 ==="
ifconfig eth0

echo -e "\n=== 2. 网线连接检测 ==="
ethtool eth0 | grep Link

echo -e "\n=== 3. 当前路由表 ==="
ip route show

echo -e "\n=== 4. 尝试 ping 雷达 ==="
ping -c 3 192.168.1.199

echo -e "\n=== 5. 扫描网段设备 ==="
sudo nmap -sn 192.168.1.1/24 2>/dev/null | grep -E "Nmap scan|192.168.1"
