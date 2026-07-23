#!/usr/bin/env python3
# 用法:
#   python3 lora_raw_print.py /dev/ttyTHS2 9600
#   python3 lora_raw_print.py /dev/ttyACM0 9600

import sys
import time

try:
    import serial
except ImportError:
    print("请先安装: pip3 install pyserial  或  sudo apt-get install python3-serial")
    sys.exit(1)

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyTHS2"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 9600

print("打开: %s  波特率: %d" % (port, baud))
print("收到什么就打印什么，Ctrl+C 退出\n")

ser = serial.Serial(port, baud, timeout=0.2)

try:
    while True:
        n = ser.in_waiting
        if n:
            data = ser.read(n)
            # 尽量按文本显示；显示不了的字节用 \xHH
            text = ""
            for b in data:
                if 32 <= b <= 126 or b in (9, 10, 13):  # 可打印 + 空白
                    text += chr(b)
                else:
                    text += "\\x%02X" % b
            print(text, end="", flush=True)
        else:
            time.sleep(0.01)
except KeyboardInterrupt:
    print("\n退出")
finally:
    ser.close()
