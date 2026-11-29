import csv
import math
import os

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float64


def aci_sar(aci):
    return math.atan2(math.sin(aci), math.cos(aci))


def quaternion_to_yaw(x, y, z, w):
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class HedefPidKontrolcu(Node):
    def __init__(self):
        super().__init__('hedef_pid')

        # PID ve seyir parametreleri
        self.declare_parameter('kp_yaw', 450.0)
        self.declare_parameter('ki_yaw', 30.0)
        self.declare_parameter('kd_yaw', 320.0)
        self.declare_parameter('kp_mesafe', 35.0)
        self.declare_parameter('maks_itki', 450.0)
        self.declare_parameter('varis_yaricapi', 2.5)
        self.declare_parameter('cikti_dosyasi', 'sonuc_hedef.csv')

        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.ki_yaw = float(self.get_parameter('ki_yaw').value)
        self.kd_yaw = float(self.get_parameter('kd_yaw').value)
        self.kp_mesafe = float(self.get_parameter('kp_mesafe').value)
        self.maks_itki = float(self.get_parameter('maks_itki').value)
        self.varis_yaricapi = float(self.get_parameter('varis_yaricapi').value)
        cikti_adi = str(self.get_parameter('cikti_dosyasi').value)

        # Baslangic yonune gore acik suda 4 hedef nokta (ileri_m, sol_m)
        self.goreceli_hedefler = [
            (30.0, 0.0),
            (55.0, 25.0),
            (30.0, 50.0),
            (5.0, 25.0),
        ]
        self.hedefler_enu = []
        self.hedef_indeks = 0

        # Sensor ve baslangic referans durumlari
        self.gps_hazir = False
        self.imu_hazir = False
        self.baslangic_kilitlendi = False
        self.lat = 0.0
        self.lon = 0.0
        self.lat0 = 0.0
        self.lon0 = 0.0
        self.psi = 0.0
        self.psi0 = 0.0

        # PID durum degiskenleri
        self.integral_e = 0.0
        self.onceki_e = 0.0
        self.onceki_zaman = None
        self.baslangic_zamani = None
        self.son_log_zamani = -1.0
        self.gorev_bitti = False

        # CSV kayit hazirligi
        sonuc_klasoru = os.path.expanduser('~/vrx_ws/src/vrx_odev/results')
        os.makedirs(sonuc_klasoru, exist_ok=True)
        self.csv_yolu = os.path.join(sonuc_klasoru, cikti_adi)
        self.csv_dosya = open(self.csv_yolu, mode='w', newline='')
        self.csv_yazici = csv.writer(self.csv_dosya)
        self.csv_yazici.writerow([
            't', 'hedef_no', 'x', 'y', 'wx', 'wy',
            'mesafe', 'psi_ref', 'psi', 'e_psi', 'T_sol', 'T_sag'
        ])

        # Abonelikler ve yayincilar
        self.create_subscription(NavSatFix, '/wamv/sensors/gps/gps/fix', self.gps_callback, 10)
        self.create_subscription(Imu, '/wamv/sensors/imu/imu/data', self.imu_callback, 10)
        self.sol_pub = self.create_publisher(Float64, '/wamv/thrusters/left/thrust', 10)
        self.sag_pub = self.create_publisher(Float64, '/wamv/thrusters/right/thrust', 10)

        self.timer = self.create_timer(0.05, self.kontrol_dongusu)  # 20 Hz
        self.get_logger().info('Hedef Nokta (Waypoint) PID dugumu baslatildi, GPS ve IMU bekleniyor...')

    def gps_callback(self, msg: NavSatFix):
        self.lat = msg.latitude
        self.lon = msg.longitude
        self.gps_hazir = True

    def imu_callback(self, msg: Imu):
        q = msg.orientation
        self.psi = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.imu_hazir = True

    def gps_to_local_xy(self):
        r_dunya = 6378137.0
        x = math.radians(self.lon - self.lon0) * r_dunya * math.cos(math.radians(self.lat0))
        y = math.radians(self.lat - self.lat0) * r_dunya
        return x, y

    def itki_yayinla(self, t_sol, t_sag):
        msg_sol = Float64()
        msg_sag = Float64()
        msg_sol.data = float(t_sol)
        msg_sag.data = float(t_sag)
        self.sol_pub.publish(msg_sol)
        self.sag_pub.publish(msg_sag)

    def kontrol_dongusu(self):
        if self.gorev_bitti or not (self.gps_hazir and self.imu_hazir):
            return

        simdi = self.get_clock().now().nanoseconds * 1e-9
        if simdi <= 0.0:
            return

        if not self.baslangic_kilitlendi:
            self.lat0 = self.lat
            self.lon0 = self.lon
            self.psi0 = self.psi
            self.baslangic_zamani = simdi
            self.onceki_zaman = simdi

            # Goreceli (ileri, sol) hedefleri sabit dunya ENU koordinatlarina cevir
            for ileri, sol in self.goreceli_hedefler:
                wx = ileri * math.cos(self.psi0) - sol * math.sin(self.psi0)
                wy = ileri * math.sin(self.psi0) + sol * math.cos(self.psi0)
                self.hedefler_enu.append((wx, wy))

            self.baslangic_kilitlendi = True
            self.get_logger().info(f'Baslangic konumu kilitlendi. Toplam {len(self.hedefler_enu)} hedef olusturuldu.')
            return

        dt = simdi - self.onceki_zaman
        if dt <= 1e-4:
            return
        self.onceki_zaman = simdi
        t = simdi - self.baslangic_zamani

        x, y = self.gps_to_local_xy()
        wx, wy = self.hedefler_enu[self.hedef_indeks]

        dx = wx - x
        dy = wy - y
        mesafe = math.hypot(dx, dy)
        psi_ref = math.atan2(dy, dx)
        e_psi = aci_sar(psi_ref - self.psi)

        son_hedef_mi = (self.hedef_indeks == len(self.hedefler_enu) - 1)
        esik = 2.0 if son_hedef_mi else self.varis_yaricapi

        # Hedefe varis kontrolu
        if mesafe <= esik:
            self.get_logger().info(
                f'[t={t:.1f}s] Hedef {self.hedef_indeks + 1}/{len(self.hedefler_enu)} tamamlandi! '
                f'(Konum: x={x:.1f}m, y={y:.1f}m)'
            )
            if son_hedef_mi:
                self.itki_yayinla(0.0, 0.0)
                self.csv_yazici.writerow([
                    round(t, 3), self.hedef_indeks + 1, round(x, 3), round(y, 3),
                    round(wx, 3), round(wy, 3), round(mesafe, 3),
                    round(psi_ref, 4), round(self.psi, 4), round(e_psi, 4), 0.0, 0.0
                ])
                self.csv_dosya.flush()
                self.gorev_bitti = True
                self.get_logger().info(f'Tum hedefler tamamlandi ve gemi durduruldu! Veri: {self.csv_yolu}')
                raise SystemExit
            else:
                self.hedef_indeks += 1
                self.integral_e = 0.0
                wx, wy = self.hedefler_enu[self.hedef_indeks]
                dx = wx - x
                dy = wy - y
                mesafe = math.hypot(dx, dy)
                psi_ref = math.atan2(dy, dx)
                e_psi = aci_sar(psi_ref - self.psi)
                self.onceki_e = e_psi

        # Yon PID hesabi (anti-windup korumali)
        self.integral_e = max(-10.0, min(10.0, self.integral_e + e_psi * dt))
        turev_e = (e_psi - self.onceki_e) / dt
        self.onceki_e = e_psi
        tau_psi = (self.kp_yaw * e_psi) + (self.ki_yaw * self.integral_e) + (self.kd_yaw * turev_e)

        # Mesafe P kontrolu + yon hatasi olceklemesi
        ham_ileri = min(self.maks_itki, self.kp_mesafe * mesafe)
        yon_carpani = max(0.0, math.cos(e_psi))
        f_ileri = ham_ileri * yon_carpani

        t_sol = max(-1000.0, min(1000.0, f_ileri - tau_psi))
        t_sag = max(-1000.0, min(1000.0, f_ileri + tau_psi))
        self.itki_yayinla(t_sol, t_sag)

        self.csv_yazici.writerow([
            round(t, 3), self.hedef_indeks + 1, round(x, 3), round(y, 3),
            round(wx, 3), round(wy, 3), round(mesafe, 3),
            round(psi_ref, 4), round(self.psi, 4), round(e_psi, 4),
            round(t_sol, 2), round(t_sag, 2)
        ])

        if t - self.son_log_zamani >= 1.0:
            self.son_log_zamani = t
            self.get_logger().info(
                f't={t:5.1f}s | Hedef {self.hedef_indeks + 1}/{len(self.hedefler_enu)} | '
                f'Mesafe={mesafe:5.1f}m | Aci Hata={math.degrees(e_psi):+6.1f} deg'
            )

    def kapat(self):
        self.itki_yayinla(0.0, 0.0)
        if not self.csv_dosya.closed:
            self.csv_dosya.close()


def main(args=None):
    rclpy.init(args=args)
    dugum = HedefPidKontrolcu()
    try:
        rclpy.spin(dugum)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        dugum.kapat()
        dugum.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
