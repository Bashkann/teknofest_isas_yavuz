#!/usr/bin/env python3
"""
dalga_sim.py
============
Basit dalga simülasyonu - araca periyodik rastgele kuvvet uygular.
Gerçek dalga etkisini taklit etmek için sinüs dalgası + rastgele gürültü.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import math, random, time

# Dalga parametreleri
DALGA_PERIYOT    = 3.0    # saniye - dalga periyodu
DALGA_GENLIK_Z   = 0.15   # dikey sallanma şiddeti
DALGA_GENLIK_ROLL = 0.08  # roll sallanma şiddeti  
DALGA_GENLIK_PITCH= 0.06  # pitch sallanma şiddeti
GURULTU_CARPANI  = 0.3    # rastgele gürültü oranı

class DalgaSim(Node):
    def __init__(self):
        super().__init__('dalga_sim')
        
        self.dalga_pub = self.create_publisher(
            Twist, '/teknofest/dalga_kuvvet', 10)
        self.durum_pub = self.create_publisher(
            String, '/teknofest/dalga_durum', 10)
        
        self.baslangic = time.monotonic()
        self.aktif = True
        
        # Dalga fazları (her eksen farklı fazda)
        self.faz_z     = 0.0
        self.faz_roll  = math.pi / 3
        self.faz_pitch = math.pi / 6
        
        self.create_timer(0.05, self._dalga_uygula)  # 20 Hz
        self.get_logger().info('Dalga simülasyonu başladı!')
        self.get_logger().info(f'Periyot: {DALGA_PERIYOT}s, '
                               f'Z genliği: {DALGA_GENLIK_Z}, '
                               f'Roll: {DALGA_GENLIK_ROLL}')

    def _dalga_uygula(self):
        if not self.aktif:
            self.dalga_pub.publish(Twist())
            return

        t = time.monotonic() - self.baslangic
        w = 2 * math.pi / DALGA_PERIYOT  # açısal frekans

        # Sinüs dalgası + rastgele gürültü
        gurultu_z     = random.uniform(-1, 1) * GURULTU_CARPANI
        gurultu_roll  = random.uniform(-1, 1) * GURULTU_CARPANI
        gurultu_pitch = random.uniform(-1, 1) * GURULTU_CARPANI

        dalga_z     = DALGA_GENLIK_Z     * math.sin(w * t + self.faz_z)     + gurultu_z     * DALGA_GENLIK_Z
        dalga_roll  = DALGA_GENLIK_ROLL  * math.sin(w * t + self.faz_roll)  + gurultu_roll  * DALGA_GENLIK_ROLL
        dalga_pitch = DALGA_GENLIK_PITCH * math.sin(w * t + self.faz_pitch) + gurultu_pitch * DALGA_GENLIK_PITCH

        cmd = Twist()
        cmd.linear.z  = dalga_z
        cmd.angular.x = dalga_roll
        cmd.angular.y = dalga_pitch

        self.dalga_pub.publish(cmd)

        # Durum bilgisi
        durum = String()
        durum.data = (f"DALGA: z={dalga_z:.3f} "
                      f"roll={dalga_roll:.3f} "
                      f"pitch={dalga_pitch:.3f}")
        self.durum_pub.publish(durum)

def main(args=None):
    rclpy.init(args=args)
    node = DalgaSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
