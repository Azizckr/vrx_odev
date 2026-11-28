import csv
import math
import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64


def aci_sar(aci):
    return math.atan2(math.sin(aci), math.cos(aci))


def sinirla(deger, alt=-1000.0, ust=1000.0):
    return max(alt, min(ust, deger))


class YonPID(Node):
    def __init__(self):
        super().__init__('yon_pid')

        # YAML dosyasindan okunacak parametreler
        self.declare_parameter('kp', 400.0)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.0)
        self.declare_parameter('t0', 300.0)
        self.declare_parameter('cikti_dosyasi', 'sonuc_p.csv')

        self.kp = float(self.get_parameter('kp').value)
        self.ki = float(self.get_parameter('ki').value)
        self.kd = float(self.get_parameter('kd').value)
        self.t0 = float(self.get_parameter('t0').value)
        dosya_adi = str(self.get_parameter('cikti_dosyasi').value)

        # CSV kayit dosyasi hazirligi
        kayit_klasoru = os.path.expanduser('~/vrx_ws/src/vrx_odev/results')
        os.makedirs(kayit_klasoru, exist_ok=True)
        self.csv_yolu = os.path.join(kayit_klasoru, dosya_adi)
        self.csv_dosya = open(self.csv_yolu, mode='w', newline='')
        self.csv_yazici = csv.writer(self.csv_dosya)
        self.csv_yazici.writerow(['t', 'psi_ref', 'psi', 'e', 'T_sol', 'T_sag', 'x', 'y'])

        # Yayincilar ve IMU aboneligi
        self.sol_pub = self.create_publisher(Float64, '/wamv/thrusters/left/thrust', 10)
        self.sag_pub = self.create_publisher(Float64, '/wamv/thrusters/right/thrust', 10)
        self.imu_sub = self.create_subscription(
            Imu, '/wamv/sensors/imu/imu/data', self.imu_callback, 10
        )

        # Durum degiskenleri
        self.imu_hazir = False
        self.psi = 0.0
        self.r = 0.0
        self.psi_0 = None
        self.baslangic_zamani = None
        self.onceki_zaman = None
        self.integral = 0.0
        self.tamamlandi = False

        # 20 Hz (0.05 s) kontrol zamanlayicisi
        self.timer = self.create_timer(0.05, self.kontrol_dongusu)
        self.get_logger().info(
            f'Yon PID baslatildi | Kp={self.kp}, Ki={self.ki}, Kd={self.kd} | Kayit: {self.csv_yolu}'
        )

    def imu_callback(self, msg):
        q = msg.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.psi = math.atan2(siny_cosp, cosy_cosp)
        self.r = msg.angular_velocity.z
        self.imu_hazir = True

    def itki_yayinla(self, t_sol, t_sag):
        sol_msg = Float64()
        sag_msg = Float64()
        sol_msg.data = float(t_sol)
        sag_msg.data = float(t_sag)
        self.sol_pub.publish(sol_msg)
        self.sag_pub.publish(sag_msg)

    def kontrol_dongusu(self):
        if self.tamamlandi or not self.imu_hazir:
            return

        sim_zaman = self.get_clock().now().nanoseconds * 1e-9
        if sim_zaman <= 0.0:
            return

        if self.baslangic_zamani is None:
            self.baslangic_zamani = sim_zaman
            self.onceki_zaman = sim_zaman
            self.psi_0 = self.psi
            self.get_logger().info(
                f'Baslangic acisi psi_0 = {math.degrees(self.psi_0):.2f} derece'
            )
            return

        dt = sim_zaman - self.onceki_zaman
        if dt <= 0.0:
            return
        self.onceki_zaman = sim_zaman

        t = sim_zaman - self.baslangic_zamani

        # 30'ar saniyelik basamak hedef dizisi: psi_0 -> +90 -> -90 -> psi_0
        if t < 30.0:
            psi_ref = aci_sar(self.psi_0)
        elif t < 60.0:
            psi_ref = aci_sar(self.psi_0 + math.pi / 2.0)
        elif t < 90.0:
            psi_ref = aci_sar(self.psi_0 - math.pi / 2.0)
        elif t < 120.0:
            psi_ref = aci_sar(self.psi_0)
        else:
            self.itki_yayinla(0.0, 0.0)
            self.csv_dosya.close()
            self.tamamlandi = True
            self.get_logger().info(
                f'120 saniyelik deney tamamlandi! Veriler kaydedildi: {self.csv_yolu}'
            )
            return

        # Hata hesabi, anti-windup ve diferansiyel itki dagitimi
        e = aci_sar(psi_ref - self.psi)
        aday_integral = self.integral + e * dt
        u_ham = self.kp * e + self.ki * aday_integral + self.kd * (-self.r)

        if -1000.0 <= (self.t0 - u_ham) <= 1000.0 and -1000.0 <= (self.t0 + u_ham) <= 1000.0:
            self.integral = aday_integral

        u = self.kp * e + self.ki * self.integral + self.kd * (-self.r)
        t_sol = sinirla(self.t0 - u)
        t_sag = sinirla(self.t0 + u)

        self.itki_yayinla(t_sol, t_sag)

        self.csv_yazici.writerow([
            round(t, 4),
            round(psi_ref, 6),
            round(self.psi, 6),
            round(e, 6),
            round(t_sol, 2),
            round(t_sag, 2),
            0.0,
            0.0,
        ])

        if int(t * 20) % 20 == 0:
            self.get_logger().info(
                f't={t:5.1f}s | Ref={math.degrees(psi_ref):6.1f} deg | '
                f'Psi={math.degrees(self.psi):6.1f} deg | Hata={math.degrees(e):6.1f} deg'
            )


def main(args=None):
    rclpy.init(args=args)
    dugum = YonPID()
    try:
        while rclpy.ok() and not dugum.tamamlandi:
            rclpy.spin_once(dugum, timeout_sec=0.1)
    except KeyboardInterrupt:
        dugum.itki_yayinla(0.0, 0.0)
    finally:
        if not dugum.csv_dosya.closed:
            dugum.csv_dosya.close()
        dugum.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
