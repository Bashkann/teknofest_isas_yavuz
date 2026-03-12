#!/usr/bin/env python3
"""
carpisma_handler.py
────────────────────────────────────────────────────────────────────
Görev:
  1. /teknofest/carpisma topic'ini dinle (Gazebo contact sensor)
  2. Çarpışma olunca:
       a. İlk kırmızı görüldüğündeki IMU yaw açısına dön
       b. Ardından serit takibini yeniden başlat
  3. /teknofest/suurus_durum üzerinden durum bilgisi yayınla

Topic'ler:
  Dinlenen  : /teknofest/carpisma   (ros_gz_interfaces/Contacts)
              /teknofest/imu        (sensor_msgs/Imu)
              /teknofest/gorev_durum (std_msgs/String)  — kırmızı takibi için
  Yayımlanan: /teknofest/carpisma_durum (std_msgs/String)
              /teknofest/cmd_vel_surus  (geometry_msgs/Twist)  — kurtarma manevrası
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from ros_gz_interfaces.msg import Contacts
import json, time, math

# ── Parametreler ───────────────────────────────────────────────────
DONME_HIZ          = 0.25    # rad/s — yavaş, hassas dönüş
DONME_TOLERANS     = math.radians(6)   # ±6° yeterli
GERI_HIZ           = -0.15   # m/s — çarpışma sonrası küçük geri adım
GERI_SURE          = 0.8     # saniye
CARPISMA_COOLDOWN  = 3.0     # saniye — aynı çarpışmayı tekrar sayma
DONME_TIMEOUT      = 8.0     # saniye — bu kadar içinde dönemediyse vazgeç


class Durum:
    NORMAL   = 'NORMAL'
    GERI_GIT = 'GERI_GIT'
    DONE     = 'DONE'        # hedef yaw'a dön
    KURTARILDI = 'KURTARILDI'


class CarpismaHandler(Node):
    def __init__(self):
        super().__init__('carpisma_handler')

        # ── İç durum ──────────────────────────────────────────────
        self.durum              = Durum.NORMAL
        self.imu_yaw            = 0.0
        self.kirmizi_ilk_yaw    = None   # ilk kırmızı görüldüğündeki yaw
        self.kirmizi_goruldu_mu = False
        self.son_carpisma_t     = 0.0
        self.faaz_bitis_t       = 0.0

        # ── Subscriber'lar ────────────────────────────────────────
        self.create_subscription(Contacts, '/teknofest/carpisma',   self._carpisma_cb,  10)
        self.create_subscription(Imu,      '/teknofest/imu',        self._imu_cb,       10)
        self.create_subscription(String,   '/teknofest/gorev_durum',self._gorev_cb,     10)

        # ── Publisher'lar ─────────────────────────────────────────
        self.cmd_pub    = self.create_publisher(Twist,  '/teknofest/cmd_vel_surus',   10)
        self.durum_pub  = self.create_publisher(String, '/teknofest/carpisma_durum',  10)

        self.create_timer(0.05, self._ana_dongus)
        self.get_logger().info('Carpisma handler baslatildi.')

    # ═══════════════════════════════════════════════════════════════
    #  CALLBACK'LER
    # ═══════════════════════════════════════════════════════════════
    def _imu_cb(self, msg):
        q    = msg.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.imu_yaw = math.atan2(siny, cosy)

    def _gorev_cb(self, msg):
        """İlk kırmızı görüldüğünde yaw'ı kaydet."""
        if self.kirmizi_goruldu_mu:
            return
        try:
            veri = json.loads(msg.data)
            k    = veri.get('kirmizi', {})
            if not k.get('hicbiri', True):
                self.kirmizi_ilk_yaw    = self.imu_yaw
                self.kirmizi_goruldu_mu = True
                self.get_logger().info(
                    f'İlk kirmizi yaw kaydedildi: {math.degrees(self.imu_yaw):.1f}°')
        except Exception:
            pass

    def _carpisma_cb(self, msg):
        """Gazebo contact sensor mesajı."""
        if not msg.contacts:
            return
        now = time.monotonic()
        if now - self.son_carpisma_t < CARPISMA_COOLDOWN:
            return   # cooldown — aynı temas tekrar tetiklemesin
        if self.durum != Durum.NORMAL:
            return   # zaten kurtarma modunda

        self.son_carpisma_t = now
        self.get_logger().warn('⚠️  Carpisma algilandi! Kurtarma manevrasına baslanıyor.')
        self._geri_git_baslat()

    # ═══════════════════════════════════════════════════════════════
    #  ANA DÖNGÜ
    # ═══════════════════════════════════════════════════════════════
    def _ana_dongus(self):
        if   self.durum == Durum.GERI_GIT:   self._geri_git()
        elif self.durum == Durum.DONE:        self._don()
        elif self.durum == Durum.KURTARILDI: self._kurtarildi()

        # Durum yayınla
        m = String(); m.data = self.durum; self.durum_pub.publish(m)

    # ═══════════════════════════════════════════════════════════════
    #  KURTARMA AŞAMALARI
    # ═══════════════════════════════════════════════════════════════
    def _geri_git_baslat(self):
        self.durum       = Durum.GERI_GIT
        self.faaz_bitis_t = time.monotonic() + GERI_SURE

    def _geri_git(self):
        """Küçük geri adım — şeritten biraz uzaklaş."""
        if time.monotonic() > self.faaz_bitis_t:
            self.cmd_pub.publish(Twist())
            if self.kirmizi_ilk_yaw is not None:
                self.durum        = Durum.DONE
                self.faaz_bitis_t = time.monotonic() + DONME_TIMEOUT
                self.get_logger().info(
                    f'Geri adim tamam → Hedef yaw: {math.degrees(self.kirmizi_ilk_yaw):.1f}°')
            else:
                # Hiç kırmızı görülmemişse düz ilerle, normal moda dön
                self.get_logger().warn('Kirmizi yaw bilinmiyor → Normal moda donum')
                self.durum = Durum.NORMAL
            return

        cmd = Twist(); cmd.linear.x = GERI_HIZ
        self.cmd_pub.publish(cmd)

    def _don(self):
        """Hedef yaw açısına dön."""
        if time.monotonic() > self.faaz_bitis_t:
            self.get_logger().warn('Donme timeout! Normal moda donuluyor.')
            self.cmd_pub.publish(Twist())
            self.durum = Durum.NORMAL
            return

        fark = self._aci_farki(self.imu_yaw, self.kirmizi_ilk_yaw)
        if abs(fark) < DONME_TOLERANS:
            self.cmd_pub.publish(Twist())
            self.durum        = Durum.KURTARILDI
            self.faaz_bitis_t = time.monotonic() + 0.5   # 0.5s stabilizasyon bekle
            self.get_logger().info('✅ Hedef yaw\'a ulasildi → Serit takibine don')
            return

        cmd = Twist()
        cmd.angular.z = DONME_HIZ if fark > 0 else -DONME_HIZ
        self.cmd_pub.publish(cmd)

    def _kurtarildi(self):
        """Stabilizasyon bekleme — sonra normal moda dön."""
        self.cmd_pub.publish(Twist())
        if time.monotonic() > self.faaz_bitis_t:
            self.durum              = Durum.NORMAL
            self.kirmizi_goruldu_mu = False   # bir sonraki kırmızı için sıfırla
            self.kirmizi_ilk_yaw    = None
            self.get_logger().info('Kurtarma tamamlandi → Normal mod')

    # ═══════════════════════════════════════════════════════════════
    #  YARDIMCI
    # ═══════════════════════════════════════════════════════════════
    def _norm(self, aci):
        while aci >  math.pi: aci -= 2 * math.pi
        while aci < -math.pi: aci += 2 * math.pi
        return aci

    def _aci_farki(self, mevcut, hedef):
        return self._norm(hedef - mevcut)


# ══════════════════════════════════════════════════════════════════
def main(args=None):
    rclpy.init(args=args)
    node = CarpismaHandler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()