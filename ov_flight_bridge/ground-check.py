if not __debug__: raise SystemExit('checks disabled')
import socket,struct,time,collections
s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
s.bind(("",14550))
s.settimeout(.3)
def recv():
 try:b,p=s.recvfrom(65535)
 except socket.timeout:return None
 if p[0]!="LOCAL_PX4_IP" or len(b)<8:return None
 v=b[0]==253
 return p,int.from_bytes(b[7:10],"little") if v else b[5],b[10:10+b[1]] if v else b[6:6+b[1]],b[5:7] if v else b[3:5]

seq=0
def request(i,d,extra):
 global seq
 seq=(seq+1)%256
 b=bytes([len(d),seq,253,191,i])+d
 crc=65535
 for a in b+bytes([extra]):
  t=a^(crc&255)
  t=(t^(t<<4))&255
  crc=(crc>>8)^(t<<8)^(t<<3)^(t>>4)
 s.sendto(bytes([254])+b+struct.pack("<H",crc),("LOCAL_PX4_IP",14550))
def param(n):
 request(20,struct.pack("<hBB16s",-1,1,1,n.encode()),214)
def readmsg(i):
 request(76,struct.pack("<7fHBBB",i,0,0,0,0,0,0,512,1,1,0),152)

def check():
 end=time.time()+3
 while time.time()<end:
  a=recv()
  if a and a[1]==0 and a[3]==bytes([1,1]):
   assert a[2][2]==7 and a[2][5]==12 and not a[2][6]&128
   print("PX4 1:1 DISARMED")
   return
 raise Exception("no heartbeat")
def get(n):
 for _ in range(3):
  param(n)
  end=time.time()+.65
  while time.time()<end:
   a=recv()
   if a and a[1]==22 and a[3]==bytes([1,1]) and a[2][8:24].rstrip(bytes(1))==n.encode():
    assert a[2][24]==6
    v=struct.unpack_from("<i",a[2])[0]
    print(n,v)
    return v
 raise Exception(n)
check()

def safety():
 check()
 for i in (65,245,1):readmsg(i)
 end=time.time()+3
 valid=set()
 while time.time()<end:
  a=recv()
  if not a or a[3]!=bytes([1,1]):continue
  i,d=a[1],a[2]+bytes(65)
  if i==0:assert not d[6]&128
  if i==65:
   rc=struct.unpack_from("<8H",d,4)
   print(rc);assert abs(rc[3]-1500)<80;assert d[40]>=6 and all(900<x<1100 for x in (rc[2],rc[4],rc[5])),rc
   valid.add(i)
  if i==245:
   assert d[1]==1
   valid.add(i)
  if i==1:
   assert struct.unpack_from("<I",d,8)[0]&65536
   valid.add(i)
  if len(valid)==3:return
 raise Exception(valid)
for k,v in {"RC_MAP_ARM_SW":0,"RC_MAP_KILL_SW":6,"EKF2_EV_CTRL":15,"EKF2_HGT_REF":3,"UXRCE_DDS_SYNCT":0}.items():assert get(k)==v
safety()
