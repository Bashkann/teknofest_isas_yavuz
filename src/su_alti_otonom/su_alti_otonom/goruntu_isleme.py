#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
import cv2
import numpy as np
import json

# Simülatör için ayarlanmış eşikler
KIRMIZI_ALT_1 = np.array([0,   80,  80])
KIRMIZI_UST_1 = np.array([15,  255, 255])
KIRMIZI_ALT_2 = np.array([155, 80,  80])
KIRMIZI_UST_2 = np.array([180, 255, 255])
SIYAH_ALT     = np.array([0,   0,   0])
SIYAH_UST     = np.array([180, 100, 80])
MIN_KIRMIZI_PIKSEL = 300
MIN_SIYAH_PIKSEL   = 100

class GoruntIsleme(Node):
    def __init__(self):
        super().__init__('goruntu_isleme')
        self.bridge = CvBridge()
        self.create_subscription(Image, '/teknofest/kamera', self._kamera_callback, 10)
        self.durum_pub = self.create_publisher(String,            '/teknofest/gorev_durum',  10)
        self.sapma_pub = self.create_publisher(Float32MultiArray, '/teknofest/serit_sapma',  10)
        self.debug_pub = self.create_publisher(Image,             '/teknofest/debug_goruntu',10)
        self.get_logger().info('Goruntu isleme basladi.')

    def _kamera_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Goruntu donusum hatasi: {e}')
            return
        h, w = frame.shape[:2]
        hsv  = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        kirmizi_mask = self._kirmizi_maske(hsv)
        siyah_mask   = self._siyah_maske(hsv)
        bolge_sonuclari = self._dokuz_bolge_analiz(kirmizi_mask, siyah_mask, w, h)
        serit_bilgisi   = self._serit_analiz(siyah_mask, w, h)
        kirmizi_konum   = self._kirmizi_konum(kirmizi_mask, w, h)
        durum = {
            'bolge':   bolge_sonuclari,
            'serit':   serit_bilgisi,
            'kirmizi': kirmizi_konum,
            'timestamp': self.get_clock().now().nanoseconds
        }
        str_msg = String()
        str_msg.data = json.dumps(durum)
        self.durum_pub.publish(str_msg)
        sapma_msg = Float32MultiArray()
        sapma_msg.data = [float(serit_bilgisi['sapma']), float(serit_bilgisi['guvenc'])]
        self.sapma_pub.publish(sapma_msg)
        debug = self._debug_ciz(frame.copy(), kirmizi_mask, siyah_mask, serit_bilgisi, bolge_sonuclari, w, h)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, encoding='bgr8'))

    def _kirmizi_maske(self, hsv):
        m1   = cv2.inRange(hsv, KIRMIZI_ALT_1, KIRMIZI_UST_1)
        m2   = cv2.inRange(hsv, KIRMIZI_ALT_2, KIRMIZI_UST_2)
        mask = cv2.bitwise_or(m1, m2)
        k    = np.ones((5,5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  k)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
        return mask

    def _siyah_maske(self, hsv):
        mask = cv2.inRange(hsv, SIYAH_ALT, SIYAH_UST)
        k    = np.ones((5,5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  k)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
        return mask

    def _dokuz_bolge_analiz(self, kirmizi, siyah, w, h):
        bw, bh = w//3, h//3
        sonuclar = []
        for row in range(3):
            for col in range(3):
                y1,y2 = row*bh,(row+1)*bh
                x1,x2 = col*bw,(col+1)*bw
                k_px = int(np.sum(kirmizi[y1:y2,x1:x2]>0))
                s_px = int(np.sum(siyah[y1:y2,x1:x2]>0))
                sonuclar.append({
                    'idx':       [row,col],
                    'kirmizi':   k_px >= MIN_KIRMIZI_PIKSEL,
                    'siyah':     s_px >= MIN_SIYAH_PIKSEL,
                    'kirmizi_px':k_px,
                    'siyah_px':  s_px
                })
        return sonuclar

    def _serit_analiz(self, siyah, w, h):
        # Sadece alt 2/3'e bak, üst kısım gürültülü olabilir
        roi = siyah[h//3:, :]
        toplam = np.sum(roi>0)
        if toplam < MIN_SIYAH_PIKSEL:
            return {'sapma':0.0,'yon':'yok','guvenc':0.0,'merkez_x':w//2}
        M = cv2.moments(roi)
        if M['m00'] < 1:
            return {'sapma':0.0,'yon':'yok','guvenc':0.0,'merkez_x':w//2}
        cx    = int(M['m10']/M['m00'])
        sapma = (cx - w//2) / (w//2)
        # Yön: alt yarı vs üst yarı merkezi
        alt = siyah[h*2//3:, :]
        ust = siyah[h//3:h*2//3, :]
        Ma  = cv2.moments(alt)
        Mu  = cv2.moments(ust)
        yon = 'duz'
        if Ma['m00'] > MIN_SIYAH_PIKSEL and Mu['m00'] > MIN_SIYAH_PIKSEL:
            cx_alt = int(Ma['m10']/Ma['m00'])
            cx_ust = int(Mu['m10']/Mu['m00'])
            delta  = cx_alt - cx_ust
            if   delta >  25: yon = 'saga'
            elif delta < -25: yon = 'sola'
        guvenc = min(1.0, toplam/3000.0)
        return {'sapma':round(float(sapma),4),'yon':yon,
                'guvenc':round(float(guvenc),3),'merkez_x':cx}

    def _kirmizi_konum(self, kirmizi, w, h):
        bw,bh   = w//3, h//3
        on_px   = int(np.sum(kirmizi[0:bh,   bw:2*bw]>0))
        sag_px  = int(np.sum(kirmizi[0:2*bh, 2*bw:w] >0))
        sol_px  = int(np.sum(kirmizi[0:2*bh, 0:bw]   >0))
        on_var  = on_px  >= MIN_KIRMIZI_PIKSEL
        sag_var = sag_px >= MIN_KIRMIZI_PIKSEL
        sol_var = sol_px >= MIN_KIRMIZI_PIKSEL
        return {
            'on_var':  bool(on_var),
            'sag_var': bool(sag_var),
            'sol_var': bool(sol_var),
            'hicbiri': not(on_var or sag_var or sol_var)
        }

    def _debug_ciz(self, frame, kirmizi, siyah, serit, bolge, w, h):
        # Maskeleri bindirme
        kk = np.zeros_like(frame); kk[kirmizi>0]=[0,0,200]
        sk = np.zeros_like(frame); sk[siyah>0]  =[0,200,200]
        frame = cv2.addWeighted(frame,0.6,kk,0.4,0)
        frame = cv2.addWeighted(frame,0.7,sk,0.3,0)

        # 3x3 grid çiz
        bw2,bh2 = w//3, h//3
        for i in range(1,3):
            cv2.line(frame,(i*bw2,0),(i*bw2,h),(255,255,255),1)
            cv2.line(frame,(0,i*bh2),(w,i*bh2),(255,255,255),1)

        # Bölge bilgilerini yaz
        for b in bolge:
            r,c = b['idx']
            x1,y1 = c*bw2+2, r*bh2+2
            if b['kirmizi']:
                cv2.rectangle(frame,(x1,y1),(x1+bw2-4,y1+bh2-4),(0,0,255),2)
            if b['siyah']:
                cv2.rectangle(frame,(x1+4,y1+4),(x1+bw2-8,y1+bh2-8),(0,255,255),2)

        # Şerit merkezi
        if serit['guvenc'] > 0.1:
            cv2.circle(frame,(serit['merkez_x'], h*3//4),10,(0,255,0),-1)
            cv2.line(frame,(w//2,0),(w//2,h),(150,150,150),1)
            # Sapma çizgisi
            cv2.line(frame,(w//2,h//2),(serit['merkez_x'],h//2),(0,255,0),2)

        # Bilgi metinleri
        cv2.putText(frame,f"Yon: {serit['yon']}",(10,25),
                    cv2.FONT_HERSHEY_SIMPLEX,0.7,(255,255,0),2)
        cv2.putText(frame,f"Sapma: {serit['sapma']:.3f}",(10,50),
                    cv2.FONT_HERSHEY_SIMPLEX,0.7,(255,255,0),2)
        cv2.putText(frame,f"Guven: {serit['guvenc']:.2f}",(10,75),
                    cv2.FONT_HERSHEY_SIMPLEX,0.7,(255,255,0),2)
        return frame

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
