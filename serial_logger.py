"""
serial_logger.py - 串口数据记录器
记录所有STM32串口数据到文件，用于分析测距精度问题
运行: python serial_logger.py
输出: radar_log_YYYYMMDD_HHMMSS.txt
"""
import serial
import serial.tools.list_ports
import time
import os

LOG_DIR = os.path.dirname(os.path.abspath(__file__))

def find_com_port():
    ports = serial.tools.list_ports.comports()
    for p in ports:
        desc = p.description.lower()
        if any(kw in desc for kw in ('stlink','st-link','stm32','ch340','ch341','cp210','usb serial','usb-serial')):
            return p.device
        if p.vid is not None and p.vid in (0x0483, 0x1A86, 0x10C4):
            return p.device
    if ports: return ports[0].device
    return None

def main():
    port = find_com_port()
    if not port:
        print("[ERROR] No COM port found!")
        input("Press Enter to exit...")
        return

    # 生成日志文件名
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    logfile = os.path.join(LOG_DIR, f"radar_log_{timestamp}.txt")

    print(f"[INFO] Opening {port}...")

    try:
        ser = serial.Serial(port, 115200, timeout=1)
    except PermissionError:
        print(f"[ERROR] {port} is locked! Close serial monitor and replug USB.")
        input("Press Enter to exit...")
        return
    except Exception as e:
        print(f"[ERROR] {e}")
        input("Press Enter to exit...")
        return

    print(f"[INFO] Recording to: {logfile}")
    print(f"[INFO] Press Ctrl+C to stop.\n")

    count = 0
    start_time = time.time()

    with open(logfile, 'w', encoding='utf-8') as f:
        f.write(f"# STM32 SmartGimbal Serial Log\n")
        f.write(f"# Started: {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        f.write(f"# Format: [timestamp_ms] ANGLE DIST STATUS\n")
        f.write(f"# {'='*60}\n\n")

        buf = ""
        try:
            while True:
                raw = ser.read(ser.in_waiting or 1)
                if not raw:
                    continue
                buf += raw.decode('utf-8', errors='ignore')
                while '\n' in buf:
                    line, buf = buf.split('\n', 1)
                    line = line.strip()
                    if not line:
                        continue

                    elapsed_ms = int((time.time() - start_time) * 1000)

                    if 'ANGLE:' in line:
                        # 解析并格式化 (支持负数距离 -999.0)
                        import re
                        m = re.search(r'ANGLE:\s*(\d+)\s+DIST:\s*([\d.-]+)\s*cm\s*\[(\w+)\]', line)
                        if m:
                            angle = int(m.group(1))
                            dist = float(m.group(2))
                            status = m.group(3)
                            formatted = f"[{elapsed_ms:>8}ms] A={angle:>3}deg D={dist:>7.1f}cm [{status}]"
                            f.write(formatted + '\n')
                            f.flush()
                            print(formatted)
                            count += 1
                        else:
                            f.write(f"[{elapsed_ms:>8}ms] RAW: {line}\n")
                            f.flush()
                            print(f"[{elapsed_ms:>8}ms] RAW: {line}")
                    else:
                        f.write(f"[{elapsed_ms:>8}ms] {line}\n")
                        f.flush()
                        print(f"[{elapsed_ms:>8}ms] {line}")

        except KeyboardInterrupt:
            print(f"\n\n[INFO] Stopped. {count} data points recorded.")
            print(f"[INFO] Log saved to: {logfile}")

    ser.close()
    input("\nPress Enter to exit...")

if __name__ == '__main__':
    main()
