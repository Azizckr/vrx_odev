import csv
import math
import os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    sonuc_klasoru = os.path.expanduser('~/vrx_ws/src/vrx_odev/results')
    csv_yolu = os.path.join(sonuc_klasoru, 'sonuc_hedef.csv')

    t_list, hedef_no_list = [], []
    x_list, y_list, wx_list, wy_list = [], [], [], []
    mesafe_list, e_psi_deg_list = [], []
    t_sol_list, t_sag_list = [], []

    with open(csv_yolu, mode='r', newline='') as f:
        okuyucu = csv.DictReader(f)
        for satir in okuyucu:
            t_list.append(float(satir['t']))
            hedef_no_list.append(int(satir['hedef_no']))
            x_list.append(float(satir['x']))
            y_list.append(float(satir['y']))
            wx_list.append(float(satir['wx']))
            wy_list.append(float(satir['wy']))
            mesafe_list.append(float(satir['mesafe']))
            e_psi_deg_list.append(math.degrees(float(satir['e_psi'])))
            t_sol_list.append(float(satir['T_sol']))
            t_sag_list.append(float(satir['T_sag']))

    # Benzersiz hedef koordinatlarini ve varis zamanlarini cikar
    hedefler = {}
    varis_zamanlari = {}
    onceki_no = hedef_no_list[0]
    for t, h_no, wx, wy in zip(t_list, hedef_no_list, wx_list, wy_list):
        if h_no not in hedefler:
            hedefler[h_no] = (wx, wy)
        if h_no != onceki_no:
            varis_zamanlari[onceki_no] = t
            onceki_no = h_no
    varis_zamanlari[hedef_no_list[-1]] = t_list[-1]

    sirali_nolar = sorted(hedefler.keys())

    print('\n' + '=' * 74)
    print(f"{'Hedef No':<10} | {'Hedef Konum (X, Y)':<24} | {'Varis Zamani':<15} | {'Durum'}")
    print('-' * 74)
    for h_no in sirali_nolar:
        wx, wy = hedefler[h_no]
        v_t = varis_zamanlari.get(h_no, t_list[-1])
        durum = f"Durdu (Kalan: {mesafe_list[-1]:.2f} m)" if h_no == sirali_nolar[-1] else 'Gecildi'
        print(f"Hedef {h_no:<4} | ({wx:6.2f} m, {wy:6.2f} m)   | {v_t:6.2f} s        | {durum}")
    print('=' * 74)
    print(f"Toplam Sure: {t_list[-1]:.2f} s | Son Itki: Sol={t_sol_list[-1]:.1f} N, Sag={t_sag_list[-1]:.1f} N\n")

    # Grafik 1: 2D Kusbakisi Konum ve Rota Grafigi
    fig, ax = plt.subplots(figsize=(8, 8))

    ideal_x = [0.0] + [hedefler[n][0] for n in sirali_nolar]
    ideal_y = [0.0] + [hedefler[n][1] for n in sirali_nolar]
    ax.plot(ideal_x, ideal_y, 'k--', linewidth=1.4, alpha=0.75, label='Referans Rota (Kus Ucusu)')
    ax.plot(x_list, y_list, color='#1b9e77', linewidth=2.2, label='WAM-V Izlenen Rota')

    ax.scatter([0.0], [0.0], color='#2b8cbe', marker='s', s=90, zorder=5, label='Baslangic (0, 0)')
    ax.scatter([x_list[-1]], [y_list[-1]], color='#7570b3', marker='o', s=90, zorder=6, label='Son Durus Noktasi')

    for idx, h_no in enumerate(sirali_nolar):
        wx, wy = hedefler[h_no]
        yaricap = 2.0 if h_no == sirali_nolar[-1] else 2.5
        etiket = 'Hedef Noktalar (Varis Yaricapi)' if idx == 0 else None
        ax.scatter([wx], [wy], color='#d95f02', marker='*', s=180, zorder=6, label=etiket)
        cember = plt.Circle((wx, wy), yaricap, color='#d95f02', fill=False, linestyle=':', linewidth=1.3)
        ax.add_patch(cember)
        ax.annotate(
            f'H{h_no} ({wx:.0f}, {wy:.0f})',
            (wx, wy),
            textcoords='offset points',
            xytext=(8, 8),
            fontsize=9,
            fontweight='bold',
        )

    ax.set_title('WAM-V 2D Konum ve Hedef Nokta (Waypoint) Takibi')
    ax.set_xlabel('Dogu Konumu X (m)')
    ax.set_ylabel('Kuzey Konumu Y (m)')
    ax.set_aspect('equal', adjustable='datalim')
    ax.margins(0.18)
    ax.grid(True, linestyle=':', alpha=0.7)
    ax.legend(loc='best')
    plt.tight_layout()

    grafik1_yolu = os.path.join(sonuc_klasoru, 'grafik_hedef_2d.png')
    plt.savefig(grafik1_yolu, dpi=200)
    plt.close()

    # Grafik 2: Hedefe Kalan Mesafe ve Motor Itki Sinyalleri
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7), sharex=True)

    ax1.plot(t_list, mesafe_list, color='#1b9e77', linewidth=1.8, label='Aktif Hedefe Kalan Mesafe (m)')
    ax1.axhline(2.5, color='#d95f02', linestyle='--', linewidth=1.1, label='Ara Hedef Varis Esigi (2.5 m)')
    ax1.axhline(2.0, color='#7570b3', linestyle=':', linewidth=1.1, label='Son Hedef Durma Esigi (2.0 m)')
    ax1.set_title('Hedef Nokta Takibi: Kalan Mesafe ve Motor Itkileri')
    ax1.set_ylabel('Mesafe (m)')
    ax1.grid(True, linestyle=':', alpha=0.7)
    ax1.legend(loc='best')

    ax2.plot(t_list, t_sol_list, color='#2b8cbe', linewidth=1.4, label='Sol Motor Itkisi (T_sol)')
    ax2.plot(t_list, t_sag_list, color='#e34a33', linewidth=1.4, label='Sag Motor Itkisi (T_sag)')
    ax2.axhline(0.0, color='black', linestyle='--', linewidth=0.9)
    ax2.set_xlabel('Zaman t (s)')
    ax2.set_ylabel('Itki Kuvveti (N)')
    ax2.grid(True, linestyle=':', alpha=0.7)
    ax2.legend(loc='best')

    plt.tight_layout()
    grafik2_yolu = os.path.join(sonuc_klasoru, 'grafik_hedef_detay.png')
    plt.savefig(grafik2_yolu, dpi=200)
    plt.close()

    print(f"Grafikler kaydedildi:\n  1) {grafik1_yolu}\n  2) {grafik2_yolu}\n")


if __name__ == '__main__':
    main()

