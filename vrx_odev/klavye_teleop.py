import sys
import termios
import tty
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


def sinirla(deger, alt=-1000.0, ust=1000.0):
    return max(alt, min(ust, deger))


class KlavyeTeleop(Node):
    def __init__(self):
        super().__init__('klavye_teleop')
        self.sol_pub = self.create_publisher(Float64, '/wamv/thrusters/left/thrust', 10)
        self.sag_pub = self.create_publisher(Float64, '/wamv/thrusters/right/thrust', 10)
        self.ileri = 0.0
        self.donus = 0.0
        self.adim = 50.0  # Her tuş basışında değişecek Newton miktarı

    def itki_gonder(self):
        t_sol = sinirla(self.ileri - self.donus)
        t_sag = sinirla(self.ileri + self.donus)

        sol_msg = Float64()
        sag_msg = Float64()
        sol_msg.data = float(t_sol)
        sag_msg.data = float(t_sag)

        self.sol_pub.publish(sol_msg)
        self.sag_pub.publish(sag_msg)
        self.get_logger().info(f'T_sol: {t_sol:.1f} N | T_sag: {t_sag:.1f} N')


def tus_oku():
    fd = sys.stdin.fileno()
    eski_ayarlar = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        tus = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, eski_ayarlar)
    return tus


def main(args=None):
    rclpy.init(args=args)
    dugum = KlavyeTeleop()
    print("Kontroller: W/S (Ileri/Geri), A/D (Sol/Sag), Bosluk (Dur), Q (Cikis)")

    try:
        while rclpy.ok():
            tus = tus_oku().lower()
            if tus == 'w':
                dugum.ileri += dugum.adim
            elif tus == 's':
                dugum.ileri -= dugum.adim
            elif tus == 'a':
                dugum.donus += dugum.adim
            elif tus == 'd':
                dugum.donus -= dugum.adim
            elif tus == ' ':
                dugum.ileri = 0.0
                dugum.donus = 0.0
            elif tus in ['q', '\x03']:  # q veya Ctrl+C
                dugum.ileri = 0.0
                dugum.donus = 0.0
                dugum.itki_gonder()
                break
            dugum.itki_gonder()
    finally:
        dugum.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
