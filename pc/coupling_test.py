import cv2, numpy as np, socket, time
IP="192.168.1.50"
cap=cv2.VideoCapture(0, cv2.CAP_MSMF)
cap.set(cv2.CAP_PROP_FRAME_WIDTH,640); cap.set(cv2.CAP_PROP_FRAME_HEIGHT,480)
for _ in range(25): cap.read()
s=socket.create_connection((IP,8266),timeout=3)

def snap():
    for _ in range(4): ok,f=cap.read()
    return cv2.cvtColor(f, cv2.COLOR_BGR2GRAY).astype(np.float32)

def shift(a,b):
    win=cv2.createHanningWindow(a.shape[::-1], cv2.CV_32F)
    (dx,dy),r=cv2.phaseCorrelate(a,b,win)
    return dx,dy,r

def move(cmd, wait=1.4):
    s.sendall((cmd + "\n").encode()); time.sleep(wait)

print("  A: pan 90->110 (tilt 90)")
move("P90 T90", 1.8); a=snap()
move("P110 T90"); b=snap()
dx,dy,r=shift(a,b)
print(f"    dx={dx:+.1f} dy={dy:+.1f} resp={r:.2f} cross={abs(dy)/max(1,abs(dx))*100:.0f}%")

print("  B: tilt 90->110 (pan 90)")
move("P90 T90", 1.8); a=snap()
move("P90 T110"); b=snap()
dx,dy,r=shift(a,b)
print(f"    dx={dx:+.1f} dy={dy:+.1f} resp={r:.2f} cross={abs(dx)/max(1,abs(dy))*100:.0f}%")

for tilt in (30, 150):
    print(f"  C: tilt={tilt}, pan 90->110")
    move(f"P90 T{tilt}", 2.0); a=snap()
    move(f"P110 T{tilt}"); b=snap()
    dx,dy,r=shift(a,b)
    print(f"    dx={dx:+.1f} dy={dy:+.1f} resp={r:.2f} vertical/horizontal={abs(dy)/max(1,abs(dx))*100:.0f}%")

move("P90 T90")
s.close(); cap.release()