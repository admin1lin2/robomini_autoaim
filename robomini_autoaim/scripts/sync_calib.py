import rclpy, cv2, numpy as np, math, time, sys
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from robomini_interfaces.msg import GimbalToVision, RuneState, VisionToGimbal
from cv_bridge import CvBridge

def Rz(a):
    c,s=math.cos(a),math.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
def Rx(a):
    c,s=math.cos(a),math.sin(a); return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def fk(yaw,pitch):
    base=np.array([0.,-2.07,0.31])
    inyaw=np.array([0,0,0.29])+Rx(pitch)@np.array([0,0,-0.145])
    ppl=base+np.array([0,0,0.04])+Rz(yaw)@inyaw
    Rwp=Rz(yaw)@Rx(pitch)
    cam=ppl+Rwp@np.array([0,0.036,0.075])
    Rpo=np.array([[1,0,0],[0,0,1],[0,-1,0]],float)
    return cam,Rwp@Rpo

class A(Node):
    def __init__(self):
        super().__init__('sync_calib')
        self.bridge=CvBridge(); self.info=None; self.rs=None
        self.samples=[]  # (t, yaw, pitch, yaw_vel, pitch_vel)
        self.frames=[]   # (stamp, recv_t, img)
        self.create_subscription(Image,'/camera/image_raw',self.cbi,5)
        self.create_subscription(CameraInfo,'/camera/camera_info',self.cbc,5)
        self.create_subscription(GimbalToVision,'/gimbal_to_vision',self.cbg,50)
        self.create_subscription(RuneState,'/rune/state',self.cbr,10)
        self.pub=self.create_publisher(VisionToGimbal,'/vision_to_gimbal',10)
    def cbi(self,m):
        self.frames.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9, self.get_clock().now().nanoseconds*1e-9, self.bridge.imgmsg_to_cv2(m,'bgr8')))
    def cbc(self,m): self.info=m
    def cbg(self,m):
        self.samples.append((self.get_clock().now().nanoseconds*1e-9, m.yaw, m.pitch, m.yaw_vel, m.pitch_vel))
    def cbr(self,m): self.rs=m

rclpy.init(); a=A()
while a.info is None or a.rs is None:
    rclpy.spin_once(a,timeout_sec=0.1)
th_true=None
for i,s in enumerate(a.rs.targets):
    if s=='pending': th_true=a.rs.target_angles[i]
print('true theta',math.degrees(th_true))
# target yaw for this theta
C=np.array([0,-0.116,0.928])+0.35*np.array([math.cos(th_true),0,math.sin(th_true)])
# aim so target is centered: yaw such that barrel horizontal points at C
cam0,_=fk(0.0,0.2)
dy=C[1]-cam0[1]; dx=C[0]-cam0[0]
yaw0=math.atan2(-dx,dy)
print('target center',C,'yaw0',math.degrees(yaw0))
t0=time.time()
while time.time()-t0<6.0:
    t=time.time()-t0
    yaw=yaw0+0.15*math.sin(2*math.pi*0.5*t)
    pitch=0.22+0.05*math.sin(2*math.pi*0.4*t+0.5)
    m=VisionToGimbal(); m.mode=1; m.yaw=float(yaw); m.pitch=float(pitch)
    a.pub.publish(m)
    rclpy.spin_once(a,timeout_sec=0.005)
print('samples',len(a.samples),'frames',len(a.frames))
# pick a frame near mid-motion
# detect bars
fx,fy,cx,cy=a.info.k[0],a.info.k[4],a.info.k[2],a.info.k[5]
def detect(img):
    hsv=cv2.cvtColor(img,cv2.COLOR_BGR2HSV)
    mask=cv2.inRange(hsv,np.array([90,120,120]),np.array([115,255,255]))
    n,labels,stats,cents=cv2.connectedComponentsWithStats(mask,8)
    blobs=[]
    for i in range(1,n):
        x,y,w,h,area=stats[i]
        if area>40 and min(w,h)>=3 and max(w,h)/max(1,min(w,h))<5:
            blobs.append((cents[i][0],cents[i][1],area))
    return blobs

def project(Rwc,pcam,P):
    x=Rwc.T@(P-pcam)
    return np.array([fx*x[0]/x[2]+cx, fy*x[1]/x[2]+cy])

# precompute model points for each theta
def model(th):
    C=np.array([0,-0.116,0.928])+0.35*np.array([math.cos(th),0,math.sin(th)])
    er=np.array([math.cos(th),0,math.sin(th)]); et=np.array([-math.sin(th),0,math.cos(th)])
    off=np.array([0,-0.007,0])
    return [C+er*0.0475+off, C-er*0.0475+off, C+et*0.0475+off, C-et*0.0475+off]

pts=model(th_true)
results=[]
for k in range(len(a.frames)//10, len(a.frames), max(1,len(a.frames)//15)):
    stamp,recv,img=a.frames[k]
    blobs=detect(img)
    if len(blobs)!=4: continue
    # find nearest gimbal sample by stamp and by recv
    s_stamp=min(a.samples,key=lambda s:abs(s[0]-stamp))
    s_recv=min(a.samples,key=lambda s:abs(s[0]-recv))
    # brute-force effective yaw/pitch around both
    best=(1e18,0,0)
    for dy in np.linspace(-0.5,0.5,121):
        for dp in np.linspace(-0.3,0.3,61):
            cam,Rwc=fk(s_stamp[1]+dy, s_stamp[2]+dp)
            err=0
            for P in pts:
                uv=project(Rwc,cam,P)
                d=min(blobs,key=lambda b:(b[0]-uv[0])**2+(b[1]-uv[1])**2)
                err+=(d[0]-uv[0])**2+(d[1]-uv[1])**2
            if err<best[0]: best=(err,dy,dp)
    yaw_eff=s_stamp[1]+best[1]; pitch_eff=s_stamp[2]+best[2]
    results.append((stamp,recv,s_stamp,s_recv,yaw_eff,pitch_eff,math.sqrt(best[0]/4)))
    print('stamp %.3f recv %.3f | nearest_stamp yaw %.4f (dt %.3f) | recv yaw %.4f (dt %.3f) | eff yaw %.4f pitch %.4f rms %.2f'%(
        stamp,recv,s_stamp[1],s_stamp[0]-stamp,s_recv[1],s_recv[0]-recv,yaw_eff,pitch_eff,math.sqrt(best[0]/4)))
# estimate time offset: for each frame, compare eff yaw with samples; find sample time whose yaw ~ eff
print('--- offsets ---')
for stamp,recv,s_stamp,s_recv,yaw_eff,pitch_eff,rms in results:
    # find sample with yaw closest to eff within a window
    cand=[s for s in a.samples if abs(s[0]-stamp)<0.5]
    if not cand: continue
    sbest=min(cand,key=lambda s:abs(s[1]-yaw_eff))
    print('stamp %.3f eff_yaw %.4f -> sample t %.3f (offset %.3f) rms %.2f'%(stamp,yaw_eff,sbest[0],sbest[0]-stamp,rms))
rclpy.shutdown()
