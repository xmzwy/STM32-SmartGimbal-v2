"""
serial_diag.py - 串口诊断工具
用于排查上位机连接问题
"""
import serial
import serial.tools.list_ports
import time

print("=" * 60)
print("  Serial Port Diagnostic Tool")
print("=" * 60)

# 1. 列出所有串口
ports = list(serial.tools.list_ports.comports())
print(f"\n[1] Found {len(ports)} COM port(s):")
for p in ports:
    print(f"    {p.device} | {p.description} | VID:0x{hex(p.vid) if p.vid else '?'}")

if not ports:
    print("    >>> NO COM PORTS! Check USB cable! <<<")
    input("\nPress Enter to exit...")
    exit()

# 2. 逐个尝试打开并读取数据
print(f"\n[2] Trying to open each port and read data (3 seconds each)...")
print(f"    Make sure STM32 is powered ON and in SCAN/MANL mode!\n")

for p in ports:
    print(f"--- Trying {p.device} ---")
    try:
        ser = serial.Serial(p.device, 115200, timeout=1)
        print(f"    OPEN OK!")

        # Clear buffer
        ser.reset_input_buffer()
        time.sleep(0.5)

        # Read for 3 seconds
        start = time.time()
        count = 0
        while time.time() - start < 3:
            line = ser.readline()
            if line:
                text = line.decode('utf-8', errors='ignore').strip()
                if text:
                    print(f"    DATA: {text}")
                    count += 1
                    if count >= 5:
                        break

        if count == 0:
            print(f"    >>> NO DATA received! Is STM32 in SCAN/MANL mode? <<<")
        else:
            print(f"    >>> SUCCESS! {count} lines received from {p.device} <<<")

        ser.close()
        break  # Found working port, stop

    except PermissionError:
        print(f"    >>> LOCKED! Close other serial tools (debug assistant, Keil, etc.) <<<")
    except Exception as e:
        print(f"    >>> ERROR: {e} <<<")

print(f"\n[3] Diagnosis complete.")
input("\nPress Enter to exit...")
