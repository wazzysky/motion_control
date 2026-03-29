import serial
import time

try:
    ser = serial.Serial('/dev/ttyACM0', baudrate=115200, timeout=1)
    print("已连接到 STM32")
except Exception as e:
    print(f"连接失败: {e}")
    exit()

def send_command(v1, v2, v3, v4):
    cmd = f"<{v1},{v2},{v3},{v4}>\n"
    ser.write(cmd.encode('utf-8'))
    print(f"已发送: {cmd.strip()}")
    
    # 等待 ACK
    start = time.time()
    while time.time() - start < 1.0: # 1秒超时
        if ser.in_waiting:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            
            # 【关键修改】只要是以 OK 开头就算成功
            if line.startswith("OK"):
                print(f"STM32 确认收到: {line}")
                return True
    
    print("错误: 等待 ACK 超时")
    return False

# --- 主测试流程 ---
try:
    # 1. 前进测试
    print("\n--- 测试 1: 前进 (PWM 1000) ---")
    send_command(1000, 1000, 1000, 1000)
    time.sleep(2) # 让它跑 2 秒

    # 2. 原地旋转测试
    print("\n--- 测试 2: 原地旋转 ---")
    send_command(-1000, 1000, -1000, 1000)
    time.sleep(2)

    # 3. 停止
    print("\n--- 测试 3: 停止 ---")
    send_command(0, 0, 0, 0)

except KeyboardInterrupt:
    send_command(0, 0, 0, 0)
    ser.close()