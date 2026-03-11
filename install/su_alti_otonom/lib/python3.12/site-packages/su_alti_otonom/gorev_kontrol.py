#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Float32
import time

MAX_LX=0.6; MAX_LZ=0.8; MAX_AZ=0.8; MAX_AX=0.5; MAX_AY=0.5
CMD_TIMEOUT=0.5

class GorevKontrol(Node):
    def __init__(self):
        super().__init__('gorev_kontrol')
        self.derinlik_cmd = Twist()
        self.surus_cmd    = Twist()
        self.dalga_cmd    = Twist()   # YENİ
        self.derinlik_t   = 0.0
        self.surus_t      = 0.0
        self.dalga_t      = 0.0
        self.suurus_durum = 'BILINMIYOR'
        self.mevcut_yukseklik = 0.0

        self.cmd_vel_pub = self.create_publisher(Twist,  '/cmd_vel',                 10)
        self.sistem_pub  = self.create_publisher(String, '/teknofest/sistem_durum',  10)

        self.create_subscription(Twist,  '/teknofest/cmd_vel_derinlik', self._der_cb,   10)
        self.create_subscription(Twist,  '/teknofest/cmd_vel_surus',    self._sur_cb,   10)
        self.create_subscription(Twist,  '/teknofest/dalga_kuvvet',     self._dalga_cb, 10)
        self.create_subscription(String, '/teknofest/suurus_durum',     self._dur_cb,   10)
        self.create_subscription(Float32,'/teknofest/yukseklik',        self._yuk_cb,   10)

        self.create_timer(0.025, self._birlestir)
        self.create_timer(1.0,   self._log)
        self.get_logger().info('Gorev kontrolcu basladi. Arac suya birakilabilir.')

    def _der_cb(self,msg):    self.derinlik_cmd=msg; self.derinlik_t=time.monotonic()
    def _sur_cb(self,msg):    self.surus_cmd=msg;    self.surus_t=time.monotonic()
    def _dalga_cb(self,msg):  self.dalga_cmd=msg;    self.dalga_t=time.monotonic()
    def _dur_cb(self,msg):    self.suurus_durum=msg.data
    def _yuk_cb(self,msg):    self.mevcut_yukseklik=msg.data

    def _birlestir(self):
        now = time.monotonic()
        cmd = Twist()

        # Derinlik kontrolü (z + roll + pitch)
        if now - self.derinlik_t < CMD_TIMEOUT:
            cmd.linear.z  = self.derinlik_cmd.linear.z
            cmd.angular.x = self.derinlik_cmd.angular.x
            cmd.angular.y = self.derinlik_cmd.angular.y

        # Sürüş kontrolü (x + yaw)
        if now - self.surus_t < CMD_TIMEOUT:
            cmd.linear.x  = self.surus_cmd.linear.x
            cmd.angular.z = self.surus_cmd.angular.z

        # Dalga kuvveti ekle (PID bunu düzeltmeye çalışacak)
        if now - self.dalga_t < CMD_TIMEOUT:
            cmd.linear.z  += self.dalga_cmd.linear.z
            cmd.angular.x += self.dalga_cmd.angular.x
            cmd.angular.y += self.dalga_cmd.angular.y

        # Güvenlik limitleri
        cmd.linear.x  = max(-MAX_LX, min(MAX_LX,  cmd.linear.x))
        cmd.linear.z  = max(-MAX_LZ, min(MAX_LZ,  cmd.linear.z))
        cmd.angular.x = max(-MAX_AX, min(MAX_AX,  cmd.angular.x))
        cmd.angular.y = max(-MAX_AY, min(MAX_AY,  cmd.angular.y))
        cmd.angular.z = max(-MAX_AZ, min(MAX_AZ,  cmd.angular.z))

        self.cmd_vel_pub.publish(cmd)

    def _log(self):
        log = f"[{self.suurus_durum}] Yukseklik: {self.mevcut_yukseklik:.2f}m"
        self.get_logger().info(log)
        m = String(); m.data = log
        self.sistem_pub.publish(m)

def main(args=None):
    rclpy.init(args=args)
    node = GorevKontrol()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
