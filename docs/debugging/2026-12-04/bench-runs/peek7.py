import serial,time,sys
try:
    p=serial.Serial('COM7',115200,timeout=1,write_timeout=1)
except Exception as e:
    print('open fail',e); sys.exit(1)
t=time.time(); buf=b''
while time.time()-t<6:
    buf+=p.read(512)
p.close()
print(len(buf)); print(buf[-600:].decode('latin1'))
