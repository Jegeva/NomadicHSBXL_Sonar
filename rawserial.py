#! /bin/env python3
import  serial
import sys
import string
import struct

ser = serial.Serial()
ser.baudrate = 115200
ser.port = '/dev/ttyUSB0'
ser.open()
while(True):
    p = ser.read(1)
    if p == b'\r':
        p = ser.read(1)
        if p == b'\n':
            r=[]
            for i in range(16):
                r.append(struct.unpack("<h",ser.read(2))[0])
            
            print(r)
    
    sys.stdout.flush()
