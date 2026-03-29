import serial
import time
import threading

# --- 1. 连接 STM32 ---
try:
    ser = serial.Serial('/dev/ttyACM0', baudrate=115200, timeout=1)
    print("成功连接到 STM32")
except Exception as e:
    print(f"连接失败: {e}")
    exit()

# --- 2. 读取线程 (只负责打印 STM32 的回复) ---
def serial_read_loop(serial_port):
    print("[监听中] 等待 STM32 反馈...")
    while True:
        try:
            if serial_port.in_waiting > 0:
                # 读取并解码
                line = serial_port.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    print(f"\n[STM32 说]: {line}")
        except:
            break
        time.sleep(0.01)

t = threading.Thread(target=serial_read_loop, args=(ser,))
t.daemon = True
t.start()

# --- 3. 主循环 ---
print("\n请输入 PWM 值 (-2099 到 2099)，例如: 1000,1000,1000,1000")
print("输入 q 退出")

try:
    while True:
        cmd = input("指令 > ")
        if cmd.lower() == 'q': break
        
        # 简单校验格式
        if cmd.count(',') == 3:
            # 补全协议格式 <...>
            full_cmd = f"<{cmd}>\n"
            ser.write(full_cmd.encode('utf-8'))
        else:
            print("格式错误，请用逗号分隔4个数字")
            
except KeyboardInterrupt:
    pass
finally:
    ser.write(b"<0,0,0,0>\n") # 停车
    ser.close()