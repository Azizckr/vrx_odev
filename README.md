# VRX ile WAM-V: Kurulum, Teleop, PID ve GitHub (`vrx_odev`)

## Amaç
Bu projede Ubuntu 24.04 LTS, ROS 2 Jazzy ve Gazebo Harmonic üzerinde çalışan Virtual RobotX (VRX) simülasyonundaki WAM-V insansız suüstü aracının klavye ile teleoperasyonu, baş açısı (yaw) PID kontrolü ve otonom hedef nokta (waypoint) takibi gerçekleştirilmiştir.

## Gereksinimler
- Ubuntu 24.04 LTS
- ROS 2 Jazzy (`ros-jazzy-desktop`)
- Gazebo Harmonic
- VRX Simülasyon Paketi (`osrf/vrx` — bağımlılık olarak çalışma alanında kurulu olmalıdır, bu depoya dahil edilmemiştir)
- Python 3 ve `matplotlib`

## Kurulum ve Derleme
```bash
cd ~/vrx_ws/src
git clone [https://github.com/Azizckr/vrx_odev.git](https://github.com/Azizckr/vrx_odev.git)
cd ~/vrx_ws
source /opt/ros/jazzy/setup.bash
colcon build --merge-install
source ~/vrx_ws/install/setup.bash
```

## Çalıştırma Komutları
1. **Simülasyonu Başlatma:**
   ```bash
   ros2 launch vrx_gz competition.launch.py world:=sydney_regatta
   ```
2. **Görev 2 — Klavye Teleoperasyon:**
   ```bash
   ros2 run vrx_odev klavye_teleop
   ```
3. **Görev 3.1 — Baş Açısı (Yaw) PID Kontrolcüsü:**
   ```bash
   ros2 run vrx_odev yon_pid --ros-args -p use_sim_time:=true -p kp:=450.0 -p ki:=40.0 -p kd:=350.0
   ```
4. **Görev 3.2 — Otonom Hedef Nokta (Waypoint) Takibi:**
   ```bash
   ros2 run vrx_odev hedef_pid --ros-args -p use_sim_time:=true
   ```

---

## VRX (Virtual RobotX) İnsansız Deniz Aracı (WAM-V) Kontrol ve Simülasyon Raporu

- **Ortam:** Ubuntu 24.04 LTS, ROS 2 Jazzy, Gazebo Harmonic, VRX (`sydney_regatta`)
- **Paket Adı:** `vrx_odev`
- **Demo Video Bağlantısı:** `[Demo Ekran Kaydı](video/demo_kucuk.mp4)`

---

## 1. Sistem Mimarisi ve ROS 2 Haberleşme Yapısı

Simülasyon ortamındaki WAM-V katamaran platformu, çift diferansiyel itici (sol ve sağ thruster) ile kontrol edilmektedir. Geliştirilen `vrx_odev` paketi altında üç temel ROS 2 düğümü oluşturulmuştur:

- **Sensör Girdileri:**
  - `/wamv/sensors/imu/imu/data` (`sensor_msgs/msg/Imu`): Yönelim (quaternion) verisinden Euler baş açısı ($\psi$) hesaplanır.
  - `/wamv/sensors/gps/gps/fix` (`sensor_msgs/msg/NavSatFix`): Enlem-boylam verisi başlangıç noktasına göre yerel ENU $(x, y)$ metre koordinatlarına dönüştürülür.
- **Eyleyici Çıktıları:**
  - `/wamv/thrusters/left/thrust` (`std_msgs/msg/Float64`): Sol motor itki kuvveti ($[-1000, +1000]\text{ N}$).
  - `/wamv/thrusters/right/thrust` (`std_msgs/msg/Float64`): Sağ motor itki kuvveti ($[-1000, +1000]\text{ N}$).

---

## 2. Görev 2: Klavye Teleoperasyon (`klavye_teleop.py`)

Teknenin açık suda manuel kontrolü ve liman dubaları etrafında "8" manevrası yapabilmesi için `termios` ve `tty` tabanlı, anlık tuş okuyan (`20 Hz`) bir teleoperasyon düğümü geliştirilmiştir.

- **Kontrol Eşlemesi:** `W/S` tuşları ileri-geri doğrusal itkiyi ($F_{\text{ileri}}$), `A/D` tuşları diferansiyel dönüş momentini ($\tau_\psi$) artırıp azaltır; `C` tuşu dönüş farkını sıfırlayarak tekneyi düz hatta toplar; `Space` acil durdurma uygular.
- **Diferansiyel Mikser:** $T_{\text{sol}} = F_{\text{ileri}} - \tau_\psi$ ve $T_{\text{sağ}} = F_{\text{ileri}} + \tau_\psi$ formülüyle motor komutları sınırlandırılmıştır.

---

## 3. Görev 3.1: Baş Açısı (Yaw) PID Kontrolcüsü (`yon_pid.py`)

Tekneyi istenen referans baş açısına ($\psi_{\text{ref}}$) yönlendirmek için 120 saniyelik basamak referans profili ($0\text{ s}: 0^\circ \rightarrow 30\text{ s}: +90^\circ \rightarrow 60\text{ s}: -90^\circ \rightarrow 90\text{ s}: 0^\circ$) uygulanmış ve P, PI, PID kazançları karşılaştırılmıştır.

### 3.1. Kontrol Kanunu ve Açı Sarma (Angle Wrapping)
$\pm 180^\circ$ sınırındaki süreksizliği önlemek için açı hatası $e_\psi = \text{atan2}(\sin(\psi_{\text{ref}} - \psi), \cos(\psi_{\text{ref}} - \psi))$ ile $[- \pi, \pi]$ aralığına sarılmıştır. İntegral doygunluğunu önlemek amacıyla anti-windup sınırlaması ($[-10, +10]$) eklenmiştir.

### 3.2. Deneysel Performans Karşılaştırması ($+90^\circ$ Basamak Tepkisi)

| Kontrolcü Tipi | Kazanç Parametreleri | Yüzde Aşım (%OS) | Yerleşme Süresi ($T_s$, %2) | Kalıcı Durum Hatası ($e_{ss}$) |
| :--- | :--- | :---: | :---: | :---: |
| **P Kontrolcü** | $K_p=400, K_i=0, K_d=0$ | %7.08 | 6.40 s | 0.06 deg |
| **PI Kontrolcü** | $K_p=400, K_i=40, K_d=0$ | %20.96 | 24.10 s | 0.85 deg |
| **PID Kontrolcü** | $K_p=450, K_i=40, K_d=350$ | %12.91 | 26.00 s | 1.27 deg |

### 3.3. Sonuçların Fiziksel Yorumu
- **P Kontrolcü:** Su ortamının sağladığı doğal hidrodinamik sönümleme sayesinde tekne yalnızca $K_p=400$ ile hızlı biçimde hedefe oturmuş, sürekli yanal akıntı bulunmadığı için kalıcı hata düşük kalmıştır.
- **PI Kontrolcü:** $90^\circ$'lik büyük basamak değişimi sırasında hata sıfırlanana kadar biriken integral terimi, aşımın %20.96 seviyesine çıkmasına ve integralin geri boşalma süresinin uzamasına neden olmuştur.
- **Tam PID Kontrolcü:** Türev terimi ($K_d=350$) açısal hızı sönümleyerek PI kontrolcüdeki aşımı %20.96'dan %12.91'e düşürmüştür. Motor itki grafiğinde görülen yüksek frekanslı salınımlar, dalga hareketlerinin türev terimi üzerinden yükseltilmesinden kaynaklanmaktadır.

![Baş Açısı Basamak Cevabı](results/grafik_bas_acisi.png)

![Hata ve Motor İtki Sinyalleri](results/grafik_hata_ve_itki.png)

---

## 4. Görev 3.2: Otonom Hedef Nokta (Waypoint) Takibi (`hedef_pid.py`)

Baş açısı PID kontrolcüsünün dışına kademeli (cascaded) bir konum yönlendirme katmanı eklenerek teknenin GPS verisiyle belirlenen 4 ardışık hedef noktaya otonom seyri sağlanmıştır.

- **Yönlendirme ve Hız Ölçekleme:** Hedef bakış açısı $\psi_{\text{ref}} = \text{atan2}(y_w - y, x_w - x)$ olarak güncellenir. İleri itki kuvveti kalan mesafe ile orantılı hesaplanır ve $\max(0, \cos(e_\psi))$ çarpanıyla ölçeklenerek teknenin keskin dönüşlerde hedefi ıskalaması engellenir.
- **Hedef Geçiş Mantığı:** Ara hedeflerde $2.5\text{ m}$ yarıçapa girildiğinde integral sıfırlanarak bir sonraki hedefe geçilir; son hedefte $2.0\text{ m}$ yarıçapına ulaşıldığında itki kuvvetleri $0.0\text{ N}$ yapılarak tekne durdurulur.

| Hedef No | Göreceli Koordinat (X, Y) | Varış Zamanı | Durum |
| :--- | :---: | :---: | :--- |
| **Hedef 1** | (30.0 m, 0.0 m) |  15.20 s  | Geçildi |
| **Hedef 2** | (55.0 m, 25.0 m) |  34.25 s  | Geçildi |
| **Hedef 3** | (30.0 m, 50.0 m) |  54.50 s  | Geçildi |
| **Hedef 4** | (5.0 m, 25.0 m) |   75.85 s  | Hedef içinde durdu |

![2D Konum ve Waypoint Takibi](results/grafik_hedef_2d.png)

![Hedefe Kalan Mesafe ve İtki Kuvvetleri](results/grafik_hedef_detay.png)
