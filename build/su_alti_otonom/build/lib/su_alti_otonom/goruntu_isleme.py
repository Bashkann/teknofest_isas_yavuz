#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Float32MultiArray
from cv_bridge import CvBridge
import cv2
import numpy as np
import json
import time
import math

# ── Renk eşikleri (simülatör için) ────────────────────────────────
KIRMIZI_ALT_1 = np.array([0,   80,  80])
KIRMIZI_UST_1 = np.array([15,  255, 255])
KIRMIZI_ALT_2 = np.array([155, 80,  80])
KIRMIZI_UST_2 = np.array([180, 255, 255])
SIYAH_ALT     = np.array([0,   0,   0])
SIYAH_UST     = np.array([180, 100, 80])

# ── Piksel eşikleri ────────────────────────────────────────────────
MIN_KIRMIZI_PIKSEL = 300
MIN_SIYAH_PIKSEL   = 100

# ── Kırmızı güven skoru eşikleri ──────────────────────────────────
KIRMIZI_GUVEN_DUSUK  = 300    # piksel — zayıf sinyal
KIRMIZI_GUVEN_ORTA   = 800    # piksel — orta güven
KIRMIZI_GUVEN_YUKSEK = 2000   # piksel — yüksek güven

# ── Debounce ──────────────────────────────────────────────────────
KAMERA_MIN_ARALIK = 0.10   # saniye → maks ~10 Hz işleme

# ── Köşe açı tespiti ──────────────────────────────────────────────
KOSE_ACI_ESIGI     = 20.0  # derece — bu açının üstü köşe sayılır
KOSE_PIKSEL_ESIGI  = 500   # Hough için minimum piksel


class GoruntIsleme(Node):
    def __init__(self):
        super().__init__('goruntu_isleme')
        self.bridge = CvBridge()

        # Debounce için son işleme zamanı
        self._son_kamera_t = 0.0

        # Publisher'lar
        self.durum_pub = self.create_publisher(String,            '/teknofest/gorev_durum',   10)
        self.sapma_pub = self.create_publisher(Float32MultiArray, '/teknofest/serit_sapma',   10)
        self.debug_pub = self.create_publisher(Image,             '/teknofest/debug_goruntu', 10)

        # Subscriber
        self.create_subscription(Image, '/teknofest/kamera', self._kamera_callback, 10)

        self.get_logger().info('Goruntu isleme basladi.')

    # ═══════════════════════════════════════════════════════════════
    #  ANA CALLBACK
    # ═══════════════════════════════════════════════════════════════
    def _kamera_callback(self, msg):
        # ── Debounce: 10 Hz'den hızlı işleme ──────────────────────
        now = time.monotonic()
        if now - self._son_kamera_t < KAMERA_MIN_ARALIK:
            return
        self._son_kamera_t = now

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        except Exception as e:
            self.get_logger().error(f'Goruntu donusum hatasi: {e}')
            return

        h, w = frame.shape[:2]

        # ── Blur → gürültü azalt ───────────────────────────────────
        frame_blur = cv2.GaussianBlur(frame, (5, 5), 0)
        hsv        = cv2.cvtColor(frame_blur, cv2.COLOR_BGR2HSV)

        # ── Maskeler ──────────────────────────────────────────────
        kirmizi_mask = self._kirmizi_maske(hsv)
        siyah_mask   = self._siyah_maske(hsv)

        # ── Analizler ─────────────────────────────────────────────
        bolge_sonuclari = self._dokuz_bolge_analiz(kirmizi_mask, siyah_mask, w, h)
        serit_bilgisi   = self._serit_analiz(siyah_mask, w, h)
        kirmizi_konum   = self._kirmizi_konum(kirmizi_mask, w, h)
        kose_bilgisi    = self._kose_aci_tespit(siyah_mask, w, h)

        # ── Yayınla ───────────────────────────────────────────────
        durum = {
            'bolge':    bolge_sonuclari,
            'serit':    serit_bilgisi,
            'kirmizi':  kirmizi_konum,
            'kose':     kose_bilgisi,
            'timestamp': self.get_clock().now().nanoseconds
        }
        str_msg      = String(); str_msg.data = json.dumps(durum)
        self.durum_pub.publish(str_msg)

        sapma_msg      = Float32MultiArray()
        sapma_msg.data = [float(serit_bilgisi['sapma']), float(serit_bilgisi['guvenc'])]
        self.sapma_pub.publish(sapma_msg)

        debug = self._debug_ciz(
            frame.copy(), kirmizi_mask, siyah_mask,
            serit_bilgisi, bolge_sonuclari, kose_bilgisi, w, h
        )
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, encoding='bgr8'))

    # ═══════════════════════════════════════════════════════════════
    #  MASKE FONKSİYONLARI
    # ═══════════════════════════════════════════════════════════════
    def _kirmizi_maske(self, hsv):
        m1   = cv2.inRange(hsv, KIRMIZI_ALT_1, KIRMIZI_UST_1)
        m2   = cv2.inRange(hsv, KIRMIZI_ALT_2, KIRMIZI_UST_2)
        mask = cv2.bitwise_or(m1, m2)
        # Güçlü morfoloji: önce noise kaldır, sonra boşluk doldur
        k5   = np.ones((5, 5), np.uint8)
        k9   = np.ones((9, 9), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  k5)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k9)
        return mask

    def _siyah_maske(self, hsv):
        mask = cv2.inRange(hsv, SIYAH_ALT, SIYAH_UST)
        k5   = np.ones((5, 5), np.uint8)
        k9   = np.ones((9, 9), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  k5)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k9)
        return mask

    # ═══════════════════════════════════════════════════════════════
    #  BÖLGE ANALİZİ
    # ═══════════════════════════════════════════════════════════════
    def _dokuz_bolge_analiz(self, kirmizi, siyah, w, h):
        bw, bh   = w // 3, h // 3
        sonuclar = []
        for row in range(3):
            for col in range(3):
                y1, y2 = row * bh, (row + 1) * bh
                x1, x2 = col * bw, (col + 1) * bw
                k_px = int(np.sum(kirmizi[y1:y2, x1:x2] > 0))
                s_px = int(np.sum(siyah  [y1:y2, x1:x2] > 0))
                sonuclar.append({
                    'idx':        [row, col],
                    'kirmizi':    k_px >= MIN_KIRMIZI_PIKSEL,
                    'siyah':      s_px >= MIN_SIYAH_PIKSEL,
                    'kirmizi_px': k_px,
                    'siyah_px':   s_px,
                })
        return sonuclar

    # ═══════════════════════════════════════════════════════════════
    #  ŞERİT ANALİZİ
    # ═══════════════════════════════════════════════════════════════
    def _serit_analiz(self, siyah, w, h):
        roi    = siyah[h // 3:, :]
        toplam = int(np.sum(roi > 0))
        if toplam < MIN_SIYAH_PIKSEL:
            return {'sapma': 0.0, 'yon': 'yok', 'guvenc': 0.0, 'merkez_x': w // 2}

        M = cv2.moments(roi)
        if M['m00'] < 1:
            return {'sapma': 0.0, 'yon': 'yok', 'guvenc': 0.0, 'merkez_x': w // 2}

        cx    = int(M['m10'] / M['m00'])
        sapma = (cx - w // 2) / (w // 2)

        # Yön: alt vs üst merkez karşılaştırması
        alt = siyah[h * 2 // 3:, :]
        ust = siyah[h // 3: h * 2 // 3, :]
        Ma  = cv2.moments(alt)
        Mu  = cv2.moments(ust)
        yon = 'duz'
        if Ma['m00'] > MIN_SIYAH_PIKSEL and Mu['m00'] > MIN_SIYAH_PIKSEL:
            cx_alt = int(Ma['m10'] / Ma['m00'])
            cx_ust = int(Mu['m10'] / Mu['m00'])
            delta  = cx_alt - cx_ust
            if   delta >  25: yon = 'saga'
            elif delta < -25: yon = 'sola'

        guvenc = min(1.0, toplam / 3000.0)
        return {
            'sapma':    round(float(sapma), 4),
            'yon':      yon,
            'guvenc':   round(float(guvenc), 3),
            'merkez_x': cx,
        }

    # ═══════════════════════════════════════════════════════════════
    #  KIRMIZI KONUM — güven skorlu
    # ═══════════════════════════════════════════════════════════════
    def _kirmizi_konum(self, kirmizi, w, h):
        bw, bh  = w // 3, h // 3

        on_px   = int(np.sum(kirmizi[0:bh,    bw:2*bw] > 0))
        sag_px  = int(np.sum(kirmizi[0:2*bh,  2*bw:w ] > 0))
        sol_px  = int(np.sum(kirmizi[0:2*bh,  0:bw   ] > 0))
        alt_px  = int(np.sum(kirmizi[bh:,     :]       > 0))  # tüm alt

        on_var  = on_px  >= MIN_KIRMIZI_PIKSEL
        sag_var = sag_px >= MIN_KIRMIZI_PIKSEL
        sol_var = sol_px >= MIN_KIRMIZI_PIKSEL

        # Güven seviyesi: düşük / orta / yüksek
        toplam_px = on_px + sag_px + sol_px
        if   toplam_px >= KIRMIZI_GUVEN_YUKSEK: guven = 'yuksek'
        elif toplam_px >= KIRMIZI_GUVEN_ORTA:   guven = 'orta'
        elif toplam_px >= KIRMIZI_GUVEN_DUSUK:  guven = 'dusuk'
        else:                                   guven = 'yok'

        return {
            'on_var':   bool(on_var),
            'sag_var':  bool(sag_var),
            'sol_var':  bool(sol_var),
            'hicbiri':  not (on_var or sag_var or sol_var),
            'guven':    guven,
            'toplam_px':toplam_px,
            'alt_px':   alt_px,
        }

    # ═══════════════════════════════════════════════════════════════
    #  KÖŞE AÇI TESPİTİ — Hough + PCA
    # ═══════════════════════════════════════════════════════════════
    def _kose_aci_tespit(self, siyah, w, h):
        """
        Şerit yönünü Hough çizgileri + PCA ile hesaplar.
        Döndürür:
          aci_derece : şeridin yatay ile açısı (−90…+90)
          kose_var   : |açı| > KOSE_ACI_ESIGI → köşe algılandı
          yon        : 'saga' | 'sola' | 'duz'
        """
        roi = siyah[h // 3:, :]   # sadece alt bölge

        # ── Hough ─────────────────────────────────────────────────
        edges = cv2.Canny(roi, 50, 150)
        lines = cv2.HoughLinesP(
            edges, rho=1, theta=np.pi / 180,
            threshold=40,
            minLineLength=30,
            maxLineGap=20
        )

        aciler = []
        if lines is not None:
            for line in lines:
                x1, y1, x2, y2 = line[0]
                uzunluk = math.hypot(x2 - x1, y2 - y1)
                if uzunluk < 20:
                    continue
                aci = math.degrees(math.atan2(y2 - y1, x2 - x1))
                aciler.append(aci)

        # ── PCA fallback ──────────────────────────────────────────
        if len(aciler) < 2:
            pts = np.column_stack(np.where(roi > 0))
            if len(pts) >= KOSE_PIKSEL_ESIGI:
                mean, eigvec = cv2.PCACompute(
                    pts.astype(np.float32), mean=None
                )
                aci_rad = math.atan2(eigvec[0][0], eigvec[0][1])
                aciler  = [math.degrees(aci_rad)]

        if not aciler:
            return {'aci_derece': 0.0, 'kose_var': False, 'yon': 'duz'}

        # Medyan al — outlier'lara dayanıklı
        aci_medyan = float(np.median(aciler))

        # −90..+90 bandına çek
        if   aci_medyan >  90: aci_medyan -= 180
        elif aci_medyan < -90: aci_medyan += 180

        kose_var = abs(aci_medyan) > KOSE_ACI_ESIGI

        if   aci_medyan >  KOSE_ACI_ESIGI: yon = 'saga'
        elif aci_medyan < -KOSE_ACI_ESIGI: yon = 'sola'
        else:                              yon = 'duz'

        return {
            'aci_derece': round(aci_medyan, 2),
            'kose_var':   bool(kose_var),
            'yon':        yon,
        }

    # ═══════════════════════════════════════════════════════════════
    #  DEBUG GÖRÜNTÜSÜ
    # ═══════════════════════════════════════════════════════════════
    def _debug_ciz(self, frame, kirmizi, siyah, serit, bolge, kose, w, h):
        # Renk katmanları
        kk = np.zeros_like(frame); kk[kirmizi > 0] = [0, 0, 200]
        sk = np.zeros_like(frame); sk[siyah   > 0] = [0, 200, 200]
        frame = cv2.addWeighted(frame, 0.6, kk, 0.4, 0)
        frame = cv2.addWeighted(frame, 0.7, sk, 0.3, 0)

        # 3×3 grid
        bw2, bh2 = w // 3, h // 3
        for i in range(1, 3):
            cv2.line(frame, (i * bw2, 0), (i * bw2, h), (255, 255, 255), 1)
            cv2.line(frame, (0, i * bh2), (w, i * bh2), (255, 255, 255), 1)

        # Bölge renk göstergesi
        for b in bolge:
            r, c = b['idx']
            x1, y1 = c * bw2 + 2, r * bh2 + 2
            if b['kirmizi']:
                cv2.rectangle(frame, (x1, y1), (x1 + bw2 - 4, y1 + bh2 - 4), (0, 0, 255), 2)
            if b['siyah']:
                cv2.rectangle(frame, (x1 + 4, y1 + 4), (x1 + bw2 - 8, y1 + bh2 - 8), (0, 255, 255), 2)

        # Şerit merkezi
        if serit['guvenc'] > 0.1:
            cv2.circle(frame, (serit['merkez_x'], h * 3 // 4), 10, (0, 255, 0), -1)
            cv2.line(frame, (w // 2, 0), (w // 2, h), (150, 150, 150), 1)
            cv2.line(frame, (w // 2, h // 2), (serit['merkez_x'], h // 2), (0, 255, 0), 2)

        # Köşe açı göstergesi
        if kose['kose_var']:
            aci = kose['aci_derece']
            cx, cy = w // 2, h // 2
            uzunluk = 80
            rad = math.radians(aci)
            ex  = int(cx + uzunluk * math.cos(rad))
            ey  = int(cy + uzunluk * math.sin(rad))
            cv2.arrowedLine(frame, (cx, cy), (ex, ey), (0, 165, 255), 3, tipLength=0.3)
            cv2.putText(frame, f'KOSE: {aci:.1f}', (cx - 60, cy - 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)

        # Bilgi metinleri
        satirlar = [
            (f"Yon: {serit['yon']}",          (255, 255,   0)),
            (f"Sapma: {serit['sapma']:.3f}",  (255, 255,   0)),
            (f"Guven: {serit['guvenc']:.2f}", (255, 255,   0)),
            (f"Kose: {kose['aci_derece']:.1f}d | {kose['yon']}", (0, 165, 255)),
        ]
        for i, (metin, renk) in enumerate(satirlar):
            cv2.putText(frame, metin, (10, 25 + i * 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, renk, 2)

        return frame


# ══════════════════════════════════════════════════════════════════
def main(args=None):
    rclpy.init(args=args)
    node = GoruntIsleme()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()