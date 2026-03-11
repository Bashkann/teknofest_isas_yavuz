#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool, Float32
from std_msgs.msg import Float32MultiArray
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
import json, time, math

# ── Hız parametreleri ──────────────────────────────────────────────
HIZ_ILERI_ARAMA   = 0.3
HIZ_ILERI_TAKIP   = 0.25
HIZ_DONME_ARAMA   = 0.3
HIZ_DONME_BITIS   = 0.2   # Parkur bitişinde yavaş dön

# ── PID parametreleri ──────────────────────────────────────────────
KP_YAW = 0.9; KI_YAW = 0.02; KD_YAW = 0.3; MAX_YAW = 0.6

# ── Arama parametreleri ────────────────────────────────────────────
ARAMA_SAG_SURE   = 3.0
ARAMA_SOL_SURE   = 3.0
ARAMA_ILERI_SURE = 0.8
IMU_TOLERANS     = math.radians(8)   # ±8° yeterli sayılır

# ── Takip parametreleri ────────────────────────────────────────────
SAPMA_ESIGI      = 0.12
GUVENC_ESIGI     = 0.25
KIRMIZI_YOK_SURE = 2.0

# ── Yükseklik parametreleri ────────────────────────────────────────
ARAMA_YUKSEKLIGI  = 1.5
PARKUR_YUKSEKLIGI = 0.28

# ── Parkur bitiş sekansı ───────────────────────────────────────────
BITIS_DON_SURE   = 2.5    # ~90° dönüş süresi
BITIS_ILERI_SURE = 1.2    # ~30cm ileri (0.25 m/s)
BITIS_ILERI_HIZ  = 0.25

# ── Debounce ──────────────────────────────────────────────────────
DEBOUNCE_GOREV_S = 0.05   # gorev_durum: en fazla 20 Hz
DEBOUNCE_SAPMA   = 0.03   # sapma filtre eşiği


# ══════════════════════════════════════════════════════════════════
class PID:
    """Anti-windup korumalı PID."""
    def __init__(self, kp, ki, kd, limit=None):
        self.kp = kp; self.ki = ki; self.kd = kd; self.limit = limit
        self._i = 0.0; self._p = 0.0; self._t = None

    def hesapla(self, hata):
        now = time.monotonic()
        dt  = (now - self._t) if self._t else 0.05
        dt  = max(0.001, min(dt, 0.5)); self._t = now
        d   = (hata - self._p) / dt;   self._p = hata
        out_pi = self.kp * hata + self.ki * self._i
        # Anti-windup: çıkış limitte ise integratörü dondur
        if self.limit is None or abs(out_pi) < self.limit:
            self._i += hata * dt
        if self.limit:
            self._i = max(-self.limit, min(self.limit, self._i))
        out = self.kp * hata + self.ki * self._i + self.kd * d
        if self.limit:
            out = max(-self.limit, min(self.limit, out))
        return out

    def sifirla(self):
        self._i = 0.0; self._p = 0.0; self._t = None


# ══════════════════════════════════════════════════════════════════
class Durum:
    SUYA_GIRIS        = 'SUYA_GIRIS'
    DERINLIK_AYAR     = 'DERINLIK_AYAR'
    ARAMA             = 'ARAMA'
    PARKUR_BULUNDU    = 'PARKUR_BULUNDU'
    YUKSEKLIK_AYAR    = 'YUKSEKLIK_AYAR'
    SERIT_TAKIP       = 'SERIT_TAKIP'
    # Parkur bitiş sekansı ──────────────────
    PARKUR_BITIS_SAG  = 'PARKUR_BITIS_SAG'   # Sağa bak
    PARKUR_BITIS_SOL  = 'PARKUR_BITIS_SOL'   # Sola bak
    PARKUR_BITIS_ILERI= 'PARKUR_BITIS_ILERI' # 30 cm ileri
    MOTOR_SABIT       = 'MOTOR_SABIT'


# ══════════════════════════════════════════════════════════════════
class OtonomSurus(Node):
    def __init__(self):
        super().__init__('otonom_surus')
        self.pid_yaw = PID(KP_YAW, KI_YAW, KD_YAW, MAX_YAW)
        self.durum   = Durum.SUYA_GIRIS

        # ── Sensör verileri ──────────────────────────────────────
        self.gorev_durum       = {}
        self.serit_sapma       = 0.0
        self.serit_guvenc      = 0.0
        self.derinlik_hazir    = False
        self.mevcut_yukseklik  = 99.0
        self.imu_yaw           = 0.0   # radyan, IMU'dan

        # ── Debounce ─────────────────────────────────────────────
        self._son_gorev_t  = 0.0
        self._son_sapma    = 0.0

        # ── Kırmızı takibi ───────────────────────────────────────
        self.kirmizi_yok_t = None

        # ── Arama durumu (IMU tabanlı sistematik) ─────────────────
        # Faz: 0=sağa90°  1=merkeze90°  2=sola90°  3=ileri
        self.arama_faz       = 0
        self.arama_bitis     = 0.0
        self.arama_imu_hedef = 0.0

        # ── Bitiş sekansı ─────────────────────────────────────────
        self.bitis_sure_bitis = 0.0

        # ── Publisher'lar ─────────────────────────────────────────
        self.cmd_pub   = self.create_publisher(Twist,  '/teknofest/cmd_vel_surus',   10)
        self.hedef_pub = self.create_publisher(Float32,'/teknofest/hedef_yukseklik', 10)
        self.durum_pub = self.create_publisher(String, '/teknofest/suurus_durum',    10)

        # ── Subscriber'lar ────────────────────────────────────────
        self.create_subscription(String,            '/teknofest/gorev_durum',   self._gorev_cb,    10)
        self.create_subscription(Float32MultiArray, '/teknofest/serit_sapma',   self._sapma_cb,    10)
        self.create_subscription(Bool,              '/teknofest/derinlik_hazir',self._derinlik_cb, 10)
        self.create_subscription(Float32,           '/teknofest/yukseklik',     self._yukseklik_cb,10)
        self.create_subscription(Imu,               '/teknofest/imu',           self._imu_cb,      10)

        self.create_timer(0.05, self._ana_dongus)
        self.get_logger().info('Otonom surus basladi.')

    # ═══════════════════════════════════════════════════════════════
    #  CALLBACK'LER
    # ═══════════════════════════════════════════════════════════════
    def _imu_cb(self, msg):
        """Quaternion → yaw (Z ekseni etrafı)."""
        q     = msg.orientation
        siny  = 2.0 * (q.w * q.z + q.x * q.y)
        cosy  = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.imu_yaw = math.atan2(siny, cosy)

    def _gorev_cb(self, msg):
        """Debounce: 50 ms'den sık güncelleme yapma."""
        now = time.monotonic()
        if now - self._son_gorev_t < DEBOUNCE_GOREV_S:
            return
        self._son_gorev_t = now
        try:
            self.gorev_durum = json.loads(msg.data)
        except Exception:
            pass

    def _sapma_cb(self, msg):
        """Debounce: küçük titreşimleri filtrele."""
        if len(msg.data) >= 2:
            yeni_sapma  = msg.data[0]
            yeni_guvenc = msg.data[1]
            if abs(yeni_sapma - self._son_sapma) > DEBOUNCE_SAPMA \
               or yeni_guvenc > GUVENC_ESIGI:
                self.serit_sapma  = yeni_sapma
                self._son_sapma   = yeni_sapma
            self.serit_guvenc = yeni_guvenc

    def _derinlik_cb(self, msg):
        self.derinlik_hazir = msg.data

    def _yukseklik_cb(self, msg):
        self.mevcut_yukseklik = float(msg.data)

    # ═══════════════════════════════════════════════════════════════
    #  ANA DÖNGÜ
    # ═══════════════════════════════════════════════════════════════
    def _ana_dongus(self):
        d = String(); d.data = self.durum; self.durum_pub.publish(d)
        dispatch = {
            Durum.SUYA_GIRIS:         self._suya_giris,
            Durum.DERINLIK_AYAR:      self._derinlik_ayar,
            Durum.ARAMA:              self._arama,
            Durum.PARKUR_BULUNDU:     self._parkur_bulundu,
            Durum.YUKSEKLIK_AYAR:     self._yukseklik_ayar,
            Durum.SERIT_TAKIP:        self._serit_takip,
            Durum.PARKUR_BITIS_SAG:   self._parkur_bitis_sag,
            Durum.PARKUR_BITIS_SOL:   self._parkur_bitis_sol,
            Durum.PARKUR_BITIS_ILERI: self._parkur_bitis_ileri,
            Durum.MOTOR_SABIT:        self._motor_sabit,
        }
        dispatch.get(self.durum, lambda: None)()

    # ═══════════════════════════════════════════════════════════════
    #  DURUM FONKSİYONLARI
    # ═══════════════════════════════════════════════════════════════
    def _suya_giris(self):
        if self.mevcut_yukseklik < 99.0:
            self._hedef_gonder(ARAMA_YUKSEKLIGI)
            self.durum = Durum.DERINLIK_AYAR
            self.get_logger().info('Suya giris → Derinlik ayari')
        self.cmd_pub.publish(Twist())

    def _derinlik_ayar(self):
        self.cmd_pub.publish(Twist())
        if self.derinlik_hazir:
            self._arama_baslat()
            self.durum = Durum.ARAMA
            self.get_logger().info('Derinlik ayarlandi → Arama')

    # ─── Arama (IMU tabanlı sistematik) ───────────────────────────
    def _arama_baslat(self):
        """
        Sağ-sol-ileri döngüsüyle sistematik tarama.
        Araç parkurun sağından veya solundan bırakılsa bile
        90° tarama sayesinde parkuru bulur.
        """
        self.arama_faz       = 0   # sağa dön
        self.arama_imu_hedef = self._norm(self.imu_yaw - math.radians(90))
        self.arama_bitis     = time.monotonic() + ARAMA_SAG_SURE
        self.get_logger().info(
            f'Arama baslatildi | Mevcut yaw: {math.degrees(self.imu_yaw):.1f}°')

    def _arama(self):
        k = self.gorev_durum.get('kirmizi', {})
        if k.get('on_var') or k.get('sag_var') or k.get('sol_var'):
            self.pid_yaw.sifirla()
            self.durum = Durum.PARKUR_BULUNDU
            self.get_logger().info(
                f'Parkur bulundu! | Yaw: {math.degrees(self.imu_yaw):.1f}°')
            self.cmd_pub.publish(Twist())
            return

        cmd = Twist()
        now = time.monotonic()
        aci_farki = self._aci_farki(self.imu_yaw, self.arama_imu_hedef)
        hedefe_ulasti = abs(aci_farki) < IMU_TOLERANS or now > self.arama_bitis

        if self.arama_faz == 0:          # Sağa 90°
            if hedefe_ulasti:
                self.arama_faz       = 1
                self.arama_imu_hedef = self._norm(self.imu_yaw + math.radians(90))
                self.arama_bitis     = now + ARAMA_SOL_SURE
                self.get_logger().info('Arama: sag → merkez')
            else:
                cmd.angular.z = -HIZ_DONME_ARAMA

        elif self.arama_faz == 1:        # Merkeze dön
            if hedefe_ulasti:
                self.arama_faz       = 2
                self.arama_imu_hedef = self._norm(self.imu_yaw + math.radians(90))
                self.arama_bitis     = now + ARAMA_SOL_SURE
                self.get_logger().info('Arama: merkez → sol')
            else:
                cmd.angular.z = HIZ_DONME_ARAMA

        elif self.arama_faz == 2:        # Sola 90°
            if hedefe_ulasti:
                self.arama_faz   = 3
                self.arama_bitis = now + ARAMA_ILERI_SURE
                self.get_logger().info('Arama: sol → ileri')
            else:
                cmd.angular.z = HIZ_DONME_ARAMA

        elif self.arama_faz == 3:        # İleri git, sonra yeniden başla
            if now > self.arama_bitis:
                self._arama_baslat()
                self.get_logger().info('Arama: ileri → yeniden baslat')
            else:
                cmd.linear.x = HIZ_ILERI_ARAMA

        self.cmd_pub.publish(cmd)

    # ─── Parkur yüksekliği ────────────────────────────────────────
    def _parkur_bulundu(self):
        self._hedef_gonder(PARKUR_YUKSEKLIGI)
        self.durum = Durum.YUKSEKLIK_AYAR
        self.cmd_pub.publish(Twist())

    def _yukseklik_ayar(self):
        cmd = Twist(); cmd.linear.x = 0.05; self.cmd_pub.publish(cmd)
        if self.derinlik_hazir:
            self.pid_yaw.sifirla()
            self.durum = Durum.SERIT_TAKIP
            self.get_logger().info('Yukseklik ayarlandi → Serit takibi')

    # ─── Şerit takibi (dinamik hız + debounce) ────────────────────
    def _serit_takip(self):
        k = self.gorev_durum.get('kirmizi', {})
        s = self.gorev_durum.get('serit',   {})

        # Kırmızı kaybı → parkur bitiş sekansına geç
        if k.get('hicbiri', True):
            if self.kirmizi_yok_t is None:
                self.kirmizi_yok_t = time.monotonic()
            elif time.monotonic() - self.kirmizi_yok_t > KIRMIZI_YOK_SURE:
                self._parkur_bitis_baslat()
                return
        else:
            self.kirmizi_yok_t = None

        # Dinamik hız: sapmaya göre otomatik yavaşlama
        sapma_abs = abs(self.serit_sapma)
        if   sapma_abs > 0.30: hiz = HIZ_ILERI_TAKIP * 0.50
        elif sapma_abs > 0.15: hiz = HIZ_ILERI_TAKIP * 0.75
        else:                  hiz = HIZ_ILERI_TAKIP

        cmd = Twist(); cmd.linear.x = hiz
        if self.serit_guvenc > GUVENC_ESIGI:
            cmd.angular.z = self.pid_yaw.hesapla(-self.serit_sapma)
            yon = s.get('yon', 'duz')
            if   yon == 'saga': cmd.linear.x = hiz * 0.6; cmd.angular.z = max(cmd.angular.z, -0.35)
            elif yon == 'sola': cmd.linear.x = hiz * 0.6; cmd.angular.z = min(cmd.angular.z,  0.35)
        else:
            if   k.get('on_var'):  cmd.linear.x = hiz * 0.5; cmd.angular.z =  0.0
            elif k.get('sag_var'): cmd.linear.x = 0.1;       cmd.angular.z = -0.25
            elif k.get('sol_var'): cmd.linear.x = 0.1;       cmd.angular.z =  0.25
            else:                  cmd.linear.x = 0.0;       cmd.angular.z =  0.0
        self.cmd_pub.publish(cmd)

    # ═══════════════════════════════════════════════════════════════
    #  PARKUR BİTİŞ SEKÂNSI
    #  sağa bak → sola bak → 30 cm ileri → motorları sabitle
    # ═══════════════════════════════════════════════════════════════
    def _parkur_bitis_baslat(self):
        self.bitis_sure_bitis = time.monotonic() + BITIS_DON_SURE
        self.durum = Durum.PARKUR_BITIS_SAG
        self.cmd_pub.publish(Twist())
        self.get_logger().warn('Parkur bitti → Saga bakiliyor...')

    def _parkur_bitis_sag(self):
        """Sağa dön, dönüş sırasında kırmızı çıkarsa serit takibine dön."""
        now = time.monotonic()
        k   = self.gorev_durum.get('kirmizi', {})

        # Son yarısında kırmızı varsa geri dön
        if now > self.bitis_sure_bitis - BITIS_DON_SURE * 0.5:
            if not k.get('hicbiri', True):
                self._kirmizi_tekrar_bulundu('sagda')
                return

        if now > self.bitis_sure_bitis:
            # Sağ tamam, şimdi sola (toplam ~180° dönüş)
            self.bitis_sure_bitis = time.monotonic() + BITIS_DON_SURE * 2
            self.durum = Durum.PARKUR_BITIS_SOL
            self.get_logger().warn('Sagda yok → Sola bakiliyor...')
            return

        cmd = Twist(); cmd.angular.z = -HIZ_DONME_BITIS
        self.cmd_pub.publish(cmd)

    def _parkur_bitis_sol(self):
        """Sola dön, kırmızı çıkarsa serit takibine dön."""
        now = time.monotonic()
        k   = self.gorev_durum.get('kirmizi', {})

        if now > self.bitis_sure_bitis - BITIS_DON_SURE * 0.5:
            if not k.get('hicbiri', True):
                self._kirmizi_tekrar_bulundu('solda')
                return

        if now > self.bitis_sure_bitis:
            # Her ikisinde de yok → 30 cm ileri
            self.bitis_sure_bitis = time.monotonic() + BITIS_ILERI_SURE
            self.durum = Durum.PARKUR_BITIS_ILERI
            self.get_logger().warn('Solda da yok → 30 cm ileri gidiliyor')
            return

        cmd = Twist(); cmd.angular.z = HIZ_DONME_BITIS
        self.cmd_pub.publish(cmd)

    def _parkur_bitis_ileri(self):
        """~30 cm ileri git; sırasında da kırmızı kontrol et."""
        now = time.monotonic()
        k   = self.gorev_durum.get('kirmizi', {})

        if not k.get('hicbiri', True):
            self._kirmizi_tekrar_bulundu('ileride')
            return

        if now > self.bitis_sure_bitis:
            self.durum = Durum.MOTOR_SABIT
            self.cmd_pub.publish(Twist())
            self.get_logger().warn('✅ Parkur tamamlandi! Motorlar sabitlendi.')
            return

        cmd = Twist(); cmd.linear.x = BITIS_ILERI_HIZ
        self.cmd_pub.publish(cmd)

    def _kirmizi_tekrar_bulundu(self, konum: str):
        """Bitiş sekansı sırasında kırmızı tekrar görünürse serit takibine dön."""
        self.kirmizi_yok_t = None
        self.pid_yaw.sifirla()
        self.durum = Durum.SERIT_TAKIP
        self.get_logger().info(f'Kirmizi {konum} bulundu → Serit takibine donuldu')

    def _motor_sabit(self):
        self.cmd_pub.publish(Twist())

    # ═══════════════════════════════════════════════════════════════
    #  YARDIMCI
    # ═══════════════════════════════════════════════════════════════
    def _hedef_gonder(self, deger: float):
        m = Float32(); m.data = float(deger); self.hedef_pub.publish(m)

    def _norm(self, aci: float) -> float:
        """Açıyı [-π, π] aralığına normalize et."""
        while aci >  math.pi: aci -= 2 * math.pi
        while aci < -math.pi: aci += 2 * math.pi
        return aci

    def _aci_farki(self, mevcut: float, hedef: float) -> float:
        """İki açı arasındaki en kısa farkı döndür."""
        return self._norm(hedef - mevcut)


# ══════════════════════════════════════════════════════════════════
def main(args=None):
    rclpy.init(args=args)
    node = OtonomSurus()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()