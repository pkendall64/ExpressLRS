import serial, time, sys
s = serial.Serial(sys.argv[1], 115200, timeout=0.3)
for cmd in sys.argv[2:]:
    c = cmd.encode().decode("unicode_escape").encode()
    s.reset_input_buffer(); s.write(c); s.flush(); time.sleep(0.8)
    print(repr(c), "->", repr(s.read(256)))
s.close()
