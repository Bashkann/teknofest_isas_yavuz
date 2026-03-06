#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool, Float32
from std_msgs.msg import Float32MultiArray
from geometry_msgs.msg import Twist
import json, time

HIZ_ILERI_ARAMA=0.3; HIZ_ILERI_TAKIP=0.25; HIZ_DONME_ARAMA=0.3
KP_YAW=0.9; KI_YAW=0.02; KD_YAW=0.3; MAX_YAW=0.6
ARAMA_SAG_SURE=3.0; ARAMA_SOL_SURE=3.0; ARAMA_ILERI_SURE=0.8
SAPMA_ESIGI=0.12; GUVENC_ESIGI=0.25; KIRMIZI_YOK_SURE=2.0
ARAMA_YUKSEKLIGI=1.5; PARKUR_YUKSEKLIGI=0.28

class PID:
    def __init__(self,kp,ki,kd,limit=None):
        self.kp=kp;self.ki=ki;self.kd=kd;self.limit=limit
        self._i=0.0;self._p=0.0;self._t=None
    def hesapla(self,hata):
        now=time.monotonic()
        dt=(now-self._t) if self._t else 0.05
        dt=max(0.001,min(dt,0.5));self._t=now
        self._i+=hata*dt
        if self.limit:self._i=max(-self.limit,min(self.limit,self._i))
        d=(hata-self._p)/dt;self._p=hata
        out=self.kp*hata+self.ki*self._i+self.kd*d
        if self.limit:out=max(-self.limit,min(self.limit,out))
        return out
    def sifirla(self):self._i=0.0;self._p=0.0;self._t=None

class Durum:
    SUYA_GIRIS='SUYA_GIRIS'; DERINLIK_AYAR='DERINLIK_AYAR'
    ARAMA='ARAMA'; PARKUR_BULUNDU='PARKUR_BULUNDU'
    YUKSEKLIK_AYAR='YUKSEKLIK_AYAR'; SERIT_TAKIP='SERIT_TAKIP'
    MOTOR_SABIT='MOTOR_SABIT'

class OtonomSurus(Node):
    def __init__(self):
        super().__init__('otonom_surus')
        self.pid_yaw=PID(KP_YAW,KI_YAW,KD_YAW,MAX_YAW)
        self.durum=Durum.SUYA_GIRIS
        self.gorev_durum={}; self.serit_sapma=0.0; self.serit_guvenc=0.0
        self.derinlik_hazir=False; self.mevcut_yukseklik=99.0
        self.kirmizi_yok_t=None
        self.arama_faz='sag'; self.arama_bitis=time.monotonic()
        self.cmd_pub  =self.create_publisher(Twist, '/teknofest/cmd_vel_surus',      10)
        self.hedef_pub=self.create_publisher(Float32,'/teknofest/hedef_yukseklik',   10)
        self.durum_pub=self.create_publisher(String,'/teknofest/suurus_durum',       10)
        self.create_subscription(String,           '/teknofest/gorev_durum',   self._gorev_cb,   10)
        self.create_subscription(Float32MultiArray,'/teknofest/serit_sapma',   self._sapma_cb,   10)
        self.create_subscription(Bool,             '/teknofest/derinlik_hazir',self._derinlik_cb,10)
        self.create_subscription(Float32,          '/teknofest/yukseklik',     self._yukseklik_cb,10)
        self.create_timer(0.05, self._ana_dongus)
        self.get_logger().info('Otonom surus basladi.')

    def _gorev_cb(self,msg):
        try: self.gorev_durum=json.loads(msg.data)
        except: pass
    def _sapma_cb(self,msg):
        if len(msg.data)>=2: self.serit_sapma=msg.data[0]; self.serit_guvenc=msg.data[1]
    def _derinlik_cb(self,msg): self.derinlik_hazir=msg.data
    def _yukseklik_cb(self,msg): self.mevcut_yukseklik=float(msg.data)

    def _ana_dongus(self):
        d=String(); d.data=self.durum; self.durum_pub.publish(d)
        if   self.durum==Durum.SUYA_GIRIS:    self._suya_giris()
        elif self.durum==Durum.DERINLIK_AYAR: self._derinlik_ayar()
        elif self.durum==Durum.ARAMA:         self._arama()
        elif self.durum==Durum.PARKUR_BULUNDU:self._parkur_bulundu()
        elif self.durum==Durum.YUKSEKLIK_AYAR:self._yukseklik_ayar()
        elif self.durum==Durum.SERIT_TAKIP:   self._serit_takip()
        elif self.durum==Durum.MOTOR_SABIT:   self._motor_sabit()

    def _suya_giris(self):
        if self.mevcut_yukseklik < 99.0:
            self._hedef_gonder(ARAMA_YUKSEKLIGI)
            self.durum=Durum.DERINLIK_AYAR
            self.get_logger().info('Suya giris -> Derinlik ayari')
        self.cmd_pub.publish(Twist())

    def _derinlik_ayar(self):
        self.cmd_pub.publish(Twist())
        if self.derinlik_hazir:
            self.durum=Durum.ARAMA
            self.arama_bitis=time.monotonic()
            self.get_logger().info('Derinlik ayarlandi -> Arama')

    def _arama(self):
        k=self.gorev_durum.get('kirmizi',{})
        if k.get('on_var') or k.get('sag_var') or k.get('sol_var'):
            self.pid_yaw.sifirla()
            self.durum=Durum.PARKUR_BULUNDU
            self.get_logger().info('Parkur bulundu!')
            self.cmd_pub.publish(Twist()); return
        cmd=Twist(); now=time.monotonic()
        if now > self.arama_bitis:
            if   self.arama_faz=='sag':  self.arama_faz='sol';   self.arama_bitis=now+ARAMA_SOL_SURE
            elif self.arama_faz=='sol':  self.arama_faz='ileri'; self.arama_bitis=now+ARAMA_ILERI_SURE
            else:                        self.arama_faz='sag';   self.arama_bitis=now+ARAMA_SAG_SURE
        if   self.arama_faz=='sag':   cmd.angular.z=-HIZ_DONME_ARAMA
        elif self.arama_faz=='sol':   cmd.angular.z= HIZ_DONME_ARAMA
        else:                         cmd.linear.x = HIZ_ILERI_ARAMA
        self.cmd_pub.publish(cmd)

    def _parkur_bulundu(self):
        self._hedef_gonder(PARKUR_YUKSEKLIGI)
        self.durum=Durum.YUKSEKLIK_AYAR
        self.get_logger().info('Parkur yuksekligi ayarlaniyor...')
        self.cmd_pub.publish(Twist())

    def _yukseklik_ayar(self):
        cmd=Twist(); cmd.linear.x=0.05; self.cmd_pub.publish(cmd)
        if self.derinlik_hazir:
            self.pid_yaw.sifirla()
            self.durum=Durum.SERIT_TAKIP
            self.get_logger().info('Yukseklik ayarlandi -> Serit takibi')

    def _serit_takip(self):
        k=self.gorev_durum.get('kirmizi',{})
        s=self.gorev_durum.get('serit',{})
        b=self.gorev_durum.get('bolge',[])
        if k.get('hicbiri',True):
            if self.kirmizi_yok_t is None: self.kirmizi_yok_t=time.monotonic()
            elif time.monotonic()-self.kirmizi_yok_t > KIRMIZI_YOK_SURE:
                self.durum=Durum.MOTOR_SABIT
                self.get_logger().warn('Kirmizi yok -> Motor sabitleniyor'); return
        else: self.kirmizi_yok_t=None
        cmd=Twist(); cmd.linear.x=HIZ_ILERI_TAKIP
        if self.serit_guvenc > GUVENC_ESIGI:
            cmd.angular.z=self.pid_yaw.hesapla(-self.serit_sapma)
            yon=s.get('yon','duz')
            if   yon=='saga': cmd.linear.x=HIZ_ILERI_TAKIP*0.6; cmd.angular.z=max(cmd.angular.z,-0.35)
            elif yon=='sola': cmd.linear.x=HIZ_ILERI_TAKIP*0.6; cmd.angular.z=min(cmd.angular.z, 0.35)
        else:
            if   k.get('on_var'):  cmd.linear.x=HIZ_ILERI_TAKIP*0.5; cmd.angular.z=0.0
            elif k.get('sag_var'): cmd.linear.x=0.1; cmd.angular.z=-0.25
            elif k.get('sol_var'): cmd.linear.x=0.1; cmd.angular.z= 0.25
            else:                  cmd.linear.x=0.0; cmd.angular.z= 0.0
        self.cmd_pub.publish(cmd)

    def _motor_sabit(self):
        self.cmd_pub.publish(Twist())
        k=self.gorev_durum.get('kirmizi',{})
        if not k.get('hicbiri',True):
            self.kirmizi_yok_t=None; self.pid_yaw.sifirla()
            self.durum=Durum.ARAMA
            self.get_logger().info('Kirmizi tekrar goruldu -> Arama')

    def _hedef_gonder(self, deger):
        m=Float32(); m.data=float(deger); self.hedef_pub.publish(m)

def main(args=None):
    rclpy.init(args=args)
    node=OtonomSurus()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()

if __name__=='__main__': main()
