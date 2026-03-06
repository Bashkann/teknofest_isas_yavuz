#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32, Bool
from geometry_msgs.msg import Twist
import math
import time

ARAMA_YUKSEKLIGI        = 1.5
PARKUR_YUKSEKLIGI       = 0.28
YUKSEKLIK_TOLERANS      = 0.04
SERBEST_DUSUS_YUKSEKLIK = 3.0   # 2.1m geldiği için eşiği yükselttik
KP_Z=1.2; KI_Z=0.05; KD_Z=0.4
KP_ROLL=0.8; KI_ROLL=0.01; KD_ROLL=0.2
KP_PITCH=0.8; KI_PITCH=0.01; KD_PITCH=0.2
MAX_VZ=1.0; MAX_ROLL_DUZ=0.5; MAX_PITCH_DUZ=0.5

class PID:
    def __init__(self, kp, ki, kd, limit=None):
        self.kp=kp; self.ki=ki; self.kd=kd; self.limit=limit
        self._integral=0.0; self._prev=0.0; self._t=None
    def hesapla(self, hata):
        now=time.monotonic()
        dt=(now-self._t) if self._t else 0.05
        dt=max(0.001,min(dt,0.5)); self._t=now
        self._integral+=hata*dt
        if self.limit: self._integral=max(-self.limit*2,min(self.limit*2,self._integral))
        d=(hata-self._prev)/dt; self._prev=hata
        out=self.kp*hata+self.ki*self._integral+self.kd*d
        if self.limit: out=max(-self.limit,min(self.limit,out))
        return out
    def sifirla(self):
        self._integral=0.0; self._prev=0.0; self._t=None

class DerinlikKontrol(Node):
    def __init__(self):
        super().__init__('derinlik_kontrol')
        self.pid_z    = PID(KP_Z,    KI_Z,    KD_Z,    MAX_VZ)
        self.pid_roll = PID(KP_ROLL, KI_ROLL, KD_ROLL, MAX_ROLL_DUZ)
        self.pid_pitch= PID(KP_PITCH,KI_PITCH,KD_PITCH,MAX_PITCH_DUZ)
        self.mevcut_yukseklik = 99.0
        self.mevcut_roll=0.0; self.mevcut_pitch=0.0; self.mevcut_yaw=0.0
        self.hedef_yukseklik  = ARAMA_YUKSEKLIGI
        self.suya_girdi    = False
        self.kontrol_aktif = False
        self.cmd_pub = self.create_publisher(Twist,   '/teknofest/cmd_vel_derinlik', 10)
        self.yuk_pub = self.create_publisher(Float32, '/teknofest/yukseklik',        10)
        self.haz_pub = self.create_publisher(Bool,    '/teknofest/derinlik_hazir',   10)
        self.create_subscription(LaserScan, '/teknofest/sonar',          self._sonar_cb,  10)
        self.create_subscription(Imu,       '/teknofest/imu',            self._imu_cb,    10)
        self.create_subscription(Float32,   '/teknofest/hedef_yukseklik',self._hedef_cb,  10)
        self.create_timer(0.05, self._kontrol)
        self.get_logger().info('Derinlik kontrol basladi.')

    def _sonar_cb(self, msg: LaserScan):
        try:
            if len(msg.ranges) > 0:
                m = msg.ranges[0]
                if msg.range_min < m < msg.range_max:
                    self.mevcut_yukseklik = m
        except:
            pass
        # Sonardan ilk okuma geldiği anda kontrolü aktif et
        if not self.suya_girdi and self.mevcut_yukseklik < 99.0:
            self.suya_girdi    = True
            self.kontrol_aktif = True
            self.get_logger().info(f'Sonar aktif! Yukseklik: {self.mevcut_yukseklik:.2f}m, kontrol basladi.')

    def _imu_cb(self, msg: Imu):
        q = msg.orientation
        sinr = 2*(q.w*q.x + q.y*q.z)
        cosr = 1 - 2*(q.x*q.x + q.y*q.y)
        self.mevcut_roll  = math.atan2(sinr, cosr)
        sinp = max(-1.0, min(1.0, 2*(q.w*q.y - q.z*q.x)))
        self.mevcut_pitch = math.asin(sinp)
        siny = 2*(q.w*q.z + q.x*q.y)
        cosy = 1 - 2*(q.y*q.y + q.z*q.z)
        self.mevcut_yaw   = math.atan2(siny, cosy)

    def _hedef_cb(self, msg: Float32):
        self.hedef_yukseklik = msg.data
        self.pid_z.sifirla()
        self.get_logger().info(f'Yeni hedef yukseklik: {msg.data:.2f}m')

    def _kontrol(self):
        if not self.kontrol_aktif:
            return
        cmd = Twist()
        z_hata = self.hedef_yukseklik - self.mevcut_yukseklik
        cmd.linear.z  = self.pid_z.hesapla(z_hata)
        cmd.angular.x = self.pid_roll.hesapla(0.0 - self.mevcut_roll)
        cmd.angular.y = self.pid_pitch.hesapla(0.0 - self.mevcut_pitch)
        self.cmd_pub.publish(cmd)
        ym = Float32(); ym.data = float(self.mevcut_yukseklik)
        self.yuk_pub.publish(ym)
        hm = Bool(); hm.data = abs(z_hata) < YUKSEKLIK_TOLERANS
        self.haz_pub.publish(hm)

def main(args=None):
    rclpy.init(args=args)
    node = DerinlikKontrol()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
