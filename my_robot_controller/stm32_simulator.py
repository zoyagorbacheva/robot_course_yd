#!/usr/bin/env python3

import serial
import struct
import time
import math
import sys


class STM32Simulator:
    def __init__(self, port='/tmp/ttyV0'):
        try:
            self.ser = serial.Serial(port, 115200, timeout=0.01)
            print(f'Connected to {port}')
        except Exception as e:
            print(f'Failed to open port: {e}')
            sys.exit(1)
        
        self.target_speed_left = 0.0
        self.target_speed_right = 0.0
        self.actual_speed_left = 0.0
        self.actual_speed_right = 0.0
        self.pos_left = 0.0
        self.pos_right = 0.0
        self.accel = 10.0
        self.last_time = time.time()
        self.packet_count = 0
        
        print('STM32 Simulator started')
        print('Waiting for commands...')
    
    def run(self):
        while True:
            self.read_command()
            self.update_dynamics()
            self.send_telemetry()
            time.sleep(0.01)
    
    def read_command(self):
        if self.ser.in_waiting >= 11:
            data = self.ser.read(11)
            if len(data) == 11 and data[0] == 0x7E and data[1] == 0xA0:
                try:
                    self.target_speed_left = struct.unpack('<f', data[2:6])[0]
                    self.target_speed_right = struct.unpack('<f', data[6:10])[0]
                    print(f'CMD: L={self.target_speed_left:.2f}, R={self.target_speed_right:.2f}')
                except:
                    pass
    
    def update_dynamics(self):
        dt = time.time() - self.last_time
        if dt > 0.05:
            dt = 0.01
        self.last_time = time.time()
        
        # Плавный разгон
        diff_left = self.target_speed_left - self.actual_speed_left
        diff_right = self.target_speed_right - self.actual_speed_right
        
        if abs(diff_left) > 0.01:
            step = math.copysign(min(abs(diff_left), self.accel * dt), diff_left)
            self.actual_speed_left += step
        else:
            self.actual_speed_left = self.target_speed_left
        
        if abs(diff_right) > 0.01:
            step = math.copysign(min(abs(diff_right), self.accel * dt), diff_right)
            self.actual_speed_right += step
        else:
            self.actual_speed_right = self.target_speed_right
        
        self.pos_left += self.actual_speed_left * dt
        self.pos_right += self.actual_speed_right * dt
    
    def send_telemetry(self):
        self.packet_count += 1
        
        # Пакет 39 байт
        packet = bytearray(39)
        packet[0] = 0x7E
        
        # IMU (заглушка)
        for i in range(1, 19):
            packet[i] = 0
        
        # Позиция колёс
        pos_left_scaled = self.pos_left * 2.5 * math.pi
        pos_right_scaled = self.pos_right * 2.5 * math.pi
        
        packet[19:23] = struct.pack('<f', pos_left_scaled)
        packet[23:27] = struct.pack('<f', pos_right_scaled)
        
        # Скорость колёс
        vel_left_scaled = self.actual_speed_left * 2.5 * math.pi
        vel_right_scaled = self.actual_speed_right * 2.5 * math.pi
        
        packet[27:31] = struct.pack('<f', vel_left_scaled)
        packet[31:35] = struct.pack('<f', vel_right_scaled)
        
        # ToF (заглушка)
        packet[35:39] = struct.pack('<hh', 500, 500)
        
        # Отправка
        try:
            self.ser.write(packet)
            if self.packet_count % 100 == 0:
                print(f'TELEMETRY: L={self.actual_speed_left:.2f}, R={self.actual_speed_right:.2f}, posL={self.pos_left:.2f}')
        except:
            pass


def main():
    sim = STM32Simulator('/tmp/ttyV0')
    sim.run()


if __name__ == '__main__':
    main()