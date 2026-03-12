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
KIRMIZI_YOK_SURE    = 2.0
MIN_TAKIP_SURE      = 8.0   # en az 8 sn şerit takip etmeden parkur bitişi yok

# ── Yükseklik parametreleri ────────────────────────────────────────
ARAMA_YUKSEKLIGI  = 0.8   # kırmızıyı görecek kadar alçak
PARKUR_YUKSEKLIGI = 0.28  # parkur takibinde tam alçal

# ── Parkur bitiş sekansı ───────────────────────────────────────────
BITIS_DON_SURE   = 2.5
BITIS_ILERI_SURE = 4.0
BITIS_ILERI_HIZ  = 0.25

# ── Debounce ──────────────────────────────────────────────────────
DEBOUNCE_GOREV_S = 0.05
DEBOUNCE_SAPMA   = 0.03

# ── YENİ: Sürekli kırmızı algılama eşiği (YANLŞ POZİTİF önleme) ───
KIRMIZI_ALGILAMA_ESIGI   = 3    # kaç ardışık frame'de görünmeli
KIRMIZI_KAYIP_ESIGI      = 4    # kaç frame kaybolunca "yok" sayılır

# ── YENİ: Hizalama sırasında kırmızı kaybı toleransı ──────────────
HIZALA_KIRMIZI_YOK_SURE  = 4.0  # bu kadar kaybolursa aramaya dön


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
    PARKUR_BITIS_SAG    = 'PARKUR_BITIS_SAG'
    PARKUR_BITIS_MERKEZ1= 'PARKUR_BITIS_MERKEZ1'
    PARKUR_BITIS_SOL    = 'PARKUR_BITIS_SOL'
    PARKUR_BITIS_MERKEZ2= 'PARKUR_BITIS_MERKEZ2'
    PARKUR_BITIS_ILERI  = 'PARKUR_BITIS_ILERI'
    MOTOR_SABIT         = 'MOTOR_SABIT'
    PARKUR_HIZALA       = 'PARKUR_HIZALA'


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
        self.imu_yaw           = 0.0

        # ── Debounce ─────────────────────────────────────────────
        self._son_gorev_t  = 0.0
        self._son_sapma    = 0.0

        # ── Kırmızı takibi ───────────────────────────────────────
        self.kirmizi_yok_t = None

        # ── YENİ: Sürekli kırmızı algılama sayaçları ─────────────
        # Yanlış pozitif önleme: kırmızı N kez üst üste görünmeli
        self._kirmizi_algilama_sayac = 0   # görüldü sayacı (arama için)
        self._kirmizi_kayip_sayac    = 0   # kayboldu sayacı (hizalama için)

        # ── Arama durumu (IMU tabanlı sistematik) ─────────────────
        self.arama_faz       = 0
        self.arama_bitis     = 0.0
        self.arama_imu_hedef = 0.0

        # ── Bitiş sekansı ─────────────────────────────────────────
        self.bitis_sure_bitis = 0.0
        self.bitis_merkez_yaw = 0.0
        self._hizala_t        = float('inf')
        self._hizala_kirmizi_yok_t = None   # YENİ: hizalamada kırmızı kaybı takibi
        self.takip_baslama_t  = None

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
        q     = msg.orientation
        siny  = 2.0 * (q.w * q.z + q.x * q.y)
        cosy  = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.imu_yaw = math.atan2(siny, cosy)

    def _gorev_cb(self, msg):
        now = time.monotonic()
        if now - self._son_gorev_t < DEBOUNCE_GOREV_S:
            return
        self._son_gorev_t = now
        try:
            self.gorev_durum = json.loads(msg.data)
        except Exception:
            pass

    def _sapma_cb(self, msg):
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
            Durum.SUYA_GIRIS:          self._suya_giris,
            Durum.DERINLIK_AYAR:       self._derinlik_ayar,
            Durum.ARAMA:               self._arama,
            Durum.PARKUR_BULUNDU:      self._parkur_bulundu,
            Durum.YUKSEKLIK_AYAR:      self._yukseklik_ayar,
            Durum.PARKUR_HIZALA:       self._parkur_hizala,
            Durum.SERIT_TAKIP:         self._serit_takip,
            Durum.PARKUR_BITIS_SAG:    self._parkur_bitis_sag,
            Durum.PARKUR_BITIS_MERKEZ1:self._parkur_bitis_merkez1,
            Durum.PARKUR_BITIS_SOL:    self._parkur_bitis_sol,
            Durum.PARKUR_BITIS_MERKEZ2:self._parkur_bitis_merkez2,
            Durum.PARKUR_BITIS_ILERI:  self._parkur_bitis_ileri,
            Durum.MOTOR_SABIT:         self._motor_sabit,
        }
        dispatch.get(self.durum, lambda: None)()

    # ═══════════════════════════════════════════════════════════════
    #  YARDIMCI: kırmızı görülüyor mu? (yanlış pozitif korumalı)
    # ═══════════════════════════════════════════════════════════════
    def _kirmizi_gorulu_mu(self) -> bool:
        """
        Kırmızıyı KIRMIZI_ALGILAMA_ESIGI kez üst üste görünce True döner.
        Tek karelik parlamalar/yanlış pozitifler geçişi tetiklemez.
        """
        k = self.gorev_durum.get('kirmizi', {})
        ani_var = k.get('on_var') or k.get('sag_var') or k.get('sol_var')

        if ani_var:
            self._kirmizi_algilama_sayac = min(
                self._kirmizi_algilama_sayac + 1, KIRMIZI_ALGILAMA_ESIGI + 2)
        else:
            # Hızlı düşür: kayboluyor
            self._kirmizi_algilama_sayac = max(0, self._kirmizi_algilama_sayac - 2)

        return self._kirmizi_algilama_sayac >= KIRMIZI_ALGILAMA_ESIGI

    def _kirmizi_yok_mu_hizala(self) -> bool:
        """
        Hizalama sırasında kırmızı KIRMIZI_KAYIP_ESIGI kez üst üste
        kaybolunca True döner (kararlı kayıp tespiti).
        """
        k = self.gorev_durum.get('kirmizi', {})
        ani_var = not k.get('hicbiri', True)

        if ani_var:
            self._kirmizi_kayip_sayac = 0
        else:
            self._kirmizi_kayip_sayac = min(
                self._kirmizi_kayip_sayac + 1, KIRMIZI_KAYIP_ESIGI + 2)

        return self._kirmizi_kayip_sayac >= KIRMIZI_KAYIP_ESIGI

    # ═══════════════════════════════════════════════════════════════
    #  DURUM FONKSİYONLARI
    # ═══════════════════════════════════════════════════════════════
    def _suya_giris(self):
        if self.mevcut_yukseklik < 99.0:
            self._hedef_gonder(ARAMA_YUKSEKLIGI)
            self.durum = Durum.DERINLIK_AYAR
            self.get_logger().info(f'Suya giris → {ARAMA_YUKSEKLIGI}m ye iniyor...')
        self.cmd_pub.publish(Twist())

    def _derinlik_ayar(self):
        self.cmd_pub.publish(Twist())
        if self.derinlik_hazir:
            self._arama_baslat()
            self.durum = Durum.ARAMA
            self.get_logger().info('Arama yuksekligine ulasti → Arama basliyor')

    # ─── Arama (IMU tabanlı sistematik) ───────────────────────────
    def _arama_baslat(self):
        self.arama_faz       = 0
        self.takip_baslama_t = None
        # ── YENİ: Sayaçları sıfırla ──────────────────────────────
        self._kirmizi_algilama_sayac = 0
        self._kirmizi_kayip_sayac    = 0
        # ─────────────────────────────────────────────────────────
        self.arama_imu_hedef = self._norm(self.imu_yaw - math.radians(90))
        self.arama_bitis     = time.monotonic() + ARAMA_SAG_SURE
        self.get_logger().info(
            f'Arama baslatildi | Mevcut yaw: {math.degrees(self.imu_yaw):.1f}°')

    def _arama(self):
        # ── YENİ: Yanlış pozitif korumalı kırmızı kontrolü ───────
        # Eski kod: k.get('on_var') or k.get('sag_var') or k.get('sol_var')
        # → tek karede geçiş yapıyordu. Şimdi N ardışık frame gerekli.
        if self._kirmizi_gorulu_mu():
            self.pid_yaw.sifirla()
            self.durum = Durum.PARKUR_BULUNDU
            self.get_logger().info(
                f'Parkur bulundu ({KIRMIZI_ALGILAMA_ESIGI} kare doğrulandı) '
                f'| Yaw: {math.degrees(self.imu_yaw):.1f}°')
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

    # ─── Parkur bulundu ───────────────────────────────────────────
    def _parkur_bulundu(self):
        self.pid_yaw.sifirla()
        self._hizala_t = time.monotonic()
        self._hizala_kirmizi_yok_t = None   # YENİ: sıfırla
        self._kirmizi_kayip_sayac  = 0      # YENİ: sıfırla
        self.durum = Durum.PARKUR_HIZALA
        self.cmd_pub.publish(Twist())
        self.get_logger().info('Parkur goruldu → Parkur basina hizalaniliyor...')

    def _yukseklik_ayar(self):
        self.cmd_pub.publish(Twist())
        if self.derinlik_hazir:
            self.pid_yaw.sifirla()
            self.takip_baslama_t = None
            self.durum = Durum.SERIT_TAKIP
            self.get_logger().info('Derinlik ayarlandi → Serit takibi!')

    def _parkur_hizala(self):
        """
        0.8m yükseklikte kırmızıya doğru git.
        Kırmızı altta büyüyünce (parkur başındayız) derinliğe in.

        YENİ DÜZELTME: Kırmızı uzun süre yoksa aramaya dön —
        eski kod sadece duruyordu ve kilitleniyor.
        """
        now = time.monotonic()

        # ── Genel timeout (20 sn) → derinliğe in ─────────────────
        if now - self._hizala_t > 20.0:
            self.get_logger().warn('Hizalama timeout → Derinlige iniliyor...')
            self._hizala_gec_derinlik()
            return

        k      = self.gorev_durum.get('kirmizi', {})
        alt_px = k.get('alt_px', 0)

        # ── Parkur başı bulundu → derinliğe in ───────────────────
        if alt_px > 3000:
            self.get_logger().info(
                f'Parkur basi bulundu (alt_px={alt_px}) → Derinlige iniliyor...')
            self._hizala_gec_derinlik()
            return

        cmd = Twist()

        # ── YENİ: Kırmızı görülüyor mu? (kararlı kayıp tespiti) ──
        kirmizi_kayip = self._kirmizi_yok_mu_hizala()

        if kirmizi_kayip:
            # ── YENİ: Kararlı kayıp → zaman sayacını başlat ──────
            if self._hizala_kirmizi_yok_t is None:
                self._hizala_kirmizi_yok_t = now
                self.get_logger().warn(
                    f'Hizalamada kirmizi kayboldu, {HIZALA_KIRMIZI_YOK_SURE:.1f}s '
                    f'sonra aramaya donulecek...')
            elif now - self._hizala_kirmizi_yok_t > HIZALA_KIRMIZI_YOK_SURE:
                # ── YENİ: Çok uzun kayboldu → aramaya dön ────────
                self.get_logger().warn(
                    'Hizalamada kirmizi bulunamadi → Aramaya donuluyor!')
                self._kirmizi_algilama_sayac = 0
                self._kirmizi_kayip_sayac    = 0
                self._arama_baslat()
                self.durum = Durum.ARAMA
                self.cmd_pub.publish(Twist())
                return
            # Sayaç dolmadı → dur ve bekle
            cmd.linear.x = 0.0

        else:
            # ── Kırmızı görünüyor → sayacı sıfırla, hareket et ───
            self._hizala_kirmizi_yok_t = None

            if k.get('sag_var') and not k.get('sol_var'):
                cmd.linear.x  = 0.1
                cmd.angular.z = -0.15
            elif k.get('sol_var') and not k.get('sag_var'):
                cmd.linear.x  = 0.1
                cmd.angular.z = 0.15
            else:
                cmd.linear.x = 0.15

        self.cmd_pub.publish(cmd)

    def _hizala_gec_derinlik(self):
        self._hedef_gonder(PARKUR_YUKSEKLIGI)
        self.pid_yaw.sifirla()
        self._hizala_t = 0.0
        self._hizala_kirmizi_yok_t = None
        self.durum = Durum.YUKSEKLIK_AYAR
        self.cmd_pub.publish(Twist())

    # ─── Şerit takibi (dinamik hız + debounce) ────────────────────
    def _serit_takip(self):
        k = self.gorev_durum.get('kirmizi', {})
        s = self.gorev_durum.get('serit',   {})

        if not k.get('hicbiri', True):
            if self.takip_baslama_t is None:
                self.takip_baslama_t = time.monotonic()
                self.get_logger().info('Kirmizi goruldu, takip suresi basliyor...')

        takip_suresi = (time.monotonic() - self.takip_baslama_t) if self.takip_baslama_t else 0.0

        if k.get('hicbiri', True):
            if takip_suresi < MIN_TAKIP_SURE:
                self.kirmizi_yok_t = None
            else:
                if self.kirmizi_yok_t is None:
                    self.kirmizi_yok_t = time.monotonic()
                elif time.monotonic() - self.kirmizi_yok_t > KIRMIZI_YOK_SURE:
                    self._parkur_bitis_baslat()
                    return
        else:
            self.kirmizi_yok_t = None

        sapma_abs = abs(self.serit_sapma)
        if   sapma_abs > 0.30: hiz = HIZ_ILERI_TAKIP * 0.50
        elif sapma_abs > 0.15: hiz = HIZ_ILERI_TAKIP * 0.75
        else:                  hiz = HIZ_ILERI_TAKIP

        kose = self.gorev_durum.get('kose', {})
        if kose.get('kose_var', False):
            hiz = hiz * 0.5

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
    # ═══════════════════════════════════════════════════════════════
    def _parkur_bitis_baslat(self):
        self.bitis_sure_bitis = time.monotonic() + BITIS_DON_SURE
        self.bitis_merkez_yaw = self.imu_yaw
        self.durum = Durum.PARKUR_BITIS_SAG
        self.cmd_pub.publish(Twist())
        self.get_logger().warn('Parkur bitti → 1) Saga bakiliyor...')

    def _parkur_bitis_sag(self):
        now = time.monotonic()
        k   = self.gorev_durum.get('kirmizi', {})
        if now > self.bitis_sure_bitis - BITIS_DON_SURE * 0.5:
            if not k.get('hicbiri', True):
                self._kirmizi_tekrar_bulundu('sagda'); return
        if now > self.bitis_sure_bitis:
            self.bitis_sure_bitis = time.monotonic() + BITIS_DON_SURE
            self.durum = Durum.PARKUR_BITIS_MERKEZ1
            self.get_logger().warn('Sagda yok → 2) Merkeze donuluyor...')
            return
        cmd = Twist(); cmd.angular.z = -HIZ_DONME_BITIS
        self.cmd_pub.publish(cmd)

    def _parkur_bitis_merkez1(self):
        now     = time.monotonic()
        k       = self.gorev_durum.get('kirmizi', {})
        fark    = self._aci_farki(self.imu_yaw, self.bitis_merkez_yaw)
        donuldu = abs(fark) < IMU_TOLERANS or now > self.bitis_sure_bitis

        if not k.get('hicbiri', True):
            self._kirmizi_tekrar_bulundu('merkez1de'); return

        if donuldu:
            self.bitis_sure_bitis = time.monotonic() + BITIS_DON_SURE
            self.durum = Durum.PARKUR_BITIS_SOL
            self.get_logger().warn('Merkez1 tamam → 3) Sola bakiliyor...')
            return

        cmd = Twist()
        cmd.angular.z = HIZ_DONME_BITIS if fark > 0 else -HIZ_DONME_BITIS
        self.cmd_pub.publish(cmd)

    def _parkur_bitis_sol(self):
        now = time.monotonic()
        k   = self.gorev_durum.get('kirmizi', {})
        if now > self.bitis_sure_bitis - BITIS_DON_SURE * 0.5:
            if not k.get('hicbiri', True):
                self._kirmizi_tekrar_bulundu('solda'); return
        if now > self.bitis_sure_bitis:
            self.bitis_sure_bitis = time.monotonic() + BITIS_DON_SURE
            self.durum = Durum.PARKUR_BITIS_MERKEZ2
            self.get_logger().warn('Solda da yok → 4) Merkeze donuluyor...')
            return
        cmd = Twist(); cmd.angular.z = HIZ_DONME_BITIS
        self.cmd_pub.publish(cmd)

    def _parkur_bitis_merkez2(self):
        now     = time.monotonic()
        k       = self.gorev_durum.get('kirmizi', {})
        fark    = self._aci_farki(self.imu_yaw, self.bitis_merkez_yaw)
        donuldu = abs(fark) < IMU_TOLERANS or now > self.bitis_sure_bitis

        if not k.get('hicbiri', True):
            self._kirmizi_tekrar_bulundu('merkez2de'); return

        if donuldu:
            self.bitis_sure_bitis = time.monotonic() + BITIS_ILERI_SURE
            self.durum = Durum.PARKUR_BITIS_ILERI
            self.get_logger().warn('Merkez2 tamam → 5) Duz ileri 1 metre...')
            return

        cmd = Twist()
        cmd.angular.z = HIZ_DONME_BITIS if fark > 0 else -HIZ_DONME_BITIS
        self.cmd_pub.publish(cmd)

    def _parkur_bitis_ileri(self):
        now = time.monotonic()
        k   = self.gorev_durum.get('kirmizi', {})
        if not k.get('hicbiri', True):
            self._kirmizi_tekrar_bulundu('ileride'); return
        if now > self.bitis_sure_bitis:
            self.durum = Durum.MOTOR_SABIT
            self.cmd_pub.publish(Twist())
            self.get_logger().warn('✅ Parkur tamamlandi! Motorlar sabitlendi.')
            return
        cmd = Twist(); cmd.linear.x = BITIS_ILERI_HIZ
        self.cmd_pub.publish(cmd)

    def _kirmizi_tekrar_bulundu(self, konum: str):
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
        while aci >  math.pi: aci -= 2 * math.pi
        while aci < -math.pi: aci += 2 * math.pi
        return aci

    def _aci_farki(self, mevcut: float, hedef: float) -> float:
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