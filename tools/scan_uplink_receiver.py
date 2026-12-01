#!/usr/bin/env python3
"""
实时建模回传数据的接收程序(电脑端)

机器人开启实时建模(上位机发 StartSynchroDataSending=1#)后, 串口2经LR24-F电台发来测点帧:
    字节0       帧头 0xAC
    字节1       本帧测点数 N
    之后N×20字节 每个测点(小端):
                 序号 uint32 | 时间 uint32 毫秒 | 时间 uint16 微秒(0~999) | 角度 uint16 (0~65535为一圈)
                 距离1 uint16 微米(0为无效) | 距离2 uint16 微米 | 路程 float32 米
    最后2字节   CRC-16/CCITT-FALSE(多项式0x1021 初值0xFFFF) 覆盖前面所有字节 低字节在前

本程序把它解析成和SD卡文件一样的CSV: seq,time_s,angle_deg,rho1_mm,rho2_mm,x_m

用法:
    python scan_uplink_receiver.py COM5               接电台的串口 默认57600 打印并存到 uplink_时间.csv
    python scan_uplink_receiver.py COM5 --baud 115200 电台改成8K时
    python scan_uplink_receiver.py 录下的原始数据.bin  解析一个保存下来的原始字节文件
    python scan_uplink_receiver.py --selftest         自检
需要: pip install pyserial (只解析文件或自检时不需要)

注意: 实时建模开启时机器人不再发曲线数据, 串口里只有测点帧; 偶尔夹杂的其他字节会被跳过.
"""
import struct
import sys
import time

HEADER = 0xAC
RECORD = struct.Struct('<IIHHHHf')  # 20字节
CSV_HEADER = 'seq,time_s,angle_deg,rho1_mm,rho2_mm,x_m'


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def record_to_csv(rec) -> str:
    seq, t_ms, t_us, theta, rho1, rho2, x = rec
    fields = [str(seq), f'{t_ms // 1000}.{(t_ms % 1000) * 1000 + t_us:06d}', f'{theta * 360.0 / 65536.0:.3f}',
              f'{rho1 / 1000.0:.3f}' if rho1 else '', f'{rho2 / 1000.0:.3f}' if rho2 else '', f'{x:.6f}']
    return ','.join(fields)


class FrameParser:
    """逐字节喂进来 解析出完整且校验正确的帧"""

    def __init__(self):
        self.buf = bytearray()
        self.frames_ok = 0
        self.crc_errors = 0

    def feed(self, data: bytes):
        self.buf += data
        records = []
        while True:
            start = self.buf.find(bytes([HEADER]))
            if start < 0:
                self.buf.clear()
                break
            del self.buf[:start]
            if len(self.buf) < 2:
                break
            n = self.buf[1]
            length = 2 + n * RECORD.size + 2
            if n == 0 or n > 12:
                del self.buf[:1]          # 不是真帧头 往后找
                continue
            if len(self.buf) < length:
                break
            frame = bytes(self.buf[:length])
            crc = frame[-2] | (frame[-1] << 8)
            if crc16_ccitt_false(frame[:-2]) != crc:
                self.crc_errors += 1
                del self.buf[:1]
                continue
            for i in range(n):
                records.append(RECORD.unpack_from(frame, 2 + i * RECORD.size))
            self.frames_ok += 1
            del self.buf[:length]
        return records


def build_frame(records) -> bytes:
    body = bytes([HEADER, len(records)]) + b''.join(RECORD.pack(*r) for r in records)
    crc = crc16_ccitt_false(body)
    return body + bytes([crc & 0xFF, crc >> 8])


def selftest():
    assert crc16_ccitt_false(b'123456789') == 0x29B1, 'CRC实现不对'
    recs = [(i + 1, 3723456 + i, 789, (i * 5000) & 0xFFFF, 64998, 0 if i % 3 == 0 else 35000, -0.0125 + i * 0.001)
            for i in range(12)]
    stream = b'\x00\xAC\x07garbage' + build_frame(recs) + b'\xAC\x0c' + build_frame(recs)
    bad = bytearray(build_frame(recs)); bad[10] ^= 0x40
    stream += bytes(bad) + build_frame(recs)
    p = FrameParser()
    out = []
    for i in range(0, len(stream), 7):   # 模拟一点一点收到
        out += p.feed(stream[i:i + 7])
    assert p.frames_ok == 3 and p.crc_errors >= 1 and len(out) == 36, (p.frames_ok, p.crc_errors, len(out))
    line = record_to_csv(out[0])
    assert line == '1,3723.456789,0.000,64.998,,-0.012500', line
    print('自检通过:', line)


def main():
    args = sys.argv[1:]
    if not args or args[0] in ('-h', '--help'):
        print(__doc__)
        return
    if args[0] == '--selftest':
        selftest()
        return
    baud = 57600
    if '--baud' in args:
        baud = int(args[args.index('--baud') + 1])
    source = args[0]
    parser = FrameParser()

    if source.lower().endswith(('.bin', '.raw', '.dat')):
        with open(source, 'rb') as f:
            records = parser.feed(f.read())
        print(CSV_HEADER)
        for r in records:
            print(record_to_csv(r))
        print(f'# 帧 {parser.frames_ok} 校验错 {parser.crc_errors}', file=sys.stderr)
        return

    import serial  # pip install pyserial
    out_name = time.strftime('uplink_%Y%m%d_%H%M%S.csv')
    with serial.Serial(source, baud, timeout=0.1) as port, open(out_name, 'w', newline='') as out:
        out.write(CSV_HEADER + '\n')
        print(f'接收中 {source} {baud} 保存到 {out_name} 按Ctrl+C结束')
        try:
            while True:
                for r in parser.feed(port.read(512)):
                    line = record_to_csv(r)
                    out.write(line + '\n')
                    print(line)
                out.flush()
        except KeyboardInterrupt:
            print(f'结束: 帧 {parser.frames_ok} 校验错 {parser.crc_errors}')


if __name__ == '__main__':
    main()
