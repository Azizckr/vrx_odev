import csv
import math
import os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def aci_sar(aci):
    return math.atan2(math.sin(aci), math.cos(aci))


def veri_oku(dosya_yolu):
    t_list, ref_list, psi_list, e_list, t_sol_list, t_sag_list = [], [], [], [], [], []
    with open(dosya_yolu, mode='r', newline='') as f:
        okuyucu = csv.DictReader(f)
        for satir in okuyucu:
            t_list.append(float(satir['t']))
            ref_list.append(float(satir['psi_ref']))
            psi_list.append(float(satir['psi']))
            e_list.append(float(satir['e']))
            t_sol_list.append(float(satir['T_sol']))
            t_sag_list.append(float(satir['T_sag']))

    psi_0 = ref_list[0]
    bagil_ref = [math.degrees(aci_sar(r - psi_0)) for r in ref_list]
    bagil_psi = [math.degrees(aci_sar(p - psi_0)) for p in psi_list]
    hata_deg = [math.degrees(err) for err in e_list]

    return {
        't': t_list,
        'bagil_ref': bagil_ref,
        'bagil_psi': bagil_psi,
        'hata_deg': hata_deg,
        't_sol': t_sol_list,
        't_sag': t_sag_list,
    }


def metrik_hesapla(veri):
    # 30. saniyedeki +90 derecelik basamak adimini analiz et (30 <= t < 60)
    adim_verisi = [
        (t, e_d) for t, e_d in zip(veri['t'], veri['hata_deg']) if 30.0 <= t < 60.0
    ]
    basamak_genligi = 90.0
    bant_limiti = basamak_genligi * 0.02  # %2 yerlesme bandi = 1.8 derece

    # 1. Yuzde Asim (%OS): e = psi_ref - psi oldugu icin asim aninda e negatif olur
    maks_asim_deg = max([0.0] + [-e_d for _, e_d in adim_verisi])
    yuzde_asim = (maks_asim_deg / basamak_genligi) * 100.0

    # 2. Yerlesme Suresi (Ts, %2 bandi)
    bant_disi_zamanlar = [t for t, e_d in adim_verisi if abs(e_d) > bant_limiti]
    if not bant_disi_zamanlar:
        yerlesme_str = '0.00 s'
    elif bant_disi_zamanlar[-1] >= 59.7:
        yerlesme_str = '> 30.00 s (Yerlesmedi)'
    else:
        yerlesme_suresi = bant_disi_zamanlar[-1] - 30.0
        yerlesme_str = f'{yerlesme_suresi:.2f} s'

    # 3. Kalici Durum Hatasi (ess): Adimin son 5 saniyesindeki (55-60 s) ortalama mutlak hata
    son_hatalar = [abs(e_d) for t, e_d in adim_verisi if 55.0 <= t < 60.0]
    kalici_hata = sum(son_hatalar) / len(son_hatalar) if son_hatalar else 0.0

    return {
        'asim_deg': maks_asim_deg,
        'yuzde_asim': yuzde_asim,
        'yerlesme': yerlesme_str,
        'kalici_hata': kalici_hata,
    }


def main():
    sonuc_klasoru = os.path.expanduser('~/vrx_ws/src/vrx_odev/results')
    deneyler = [
        ('P Kontrolcu (Kp=400)', 'sonuc_p.csv', '#d95f02'),
        ('PI Kontrolcu (Kp=400, Ki=40)', 'sonuc_pi.csv', '#7570b3'),
        ('PID Kontrolcu (Kp=450, Ki=40, Kd=350)', 'sonuc_pid.csv', '#1b9e77'),
    ]

    okunanlar = []
    print('\n' + '=' * 86)
    print(f"{'Kontrolcu Tipi':<38} | {'Asim (%)':<12} | {'Yerlesme (%2)':<20} | {'Kalici Hata':<10}")
    print('-' * 86)

    for etiket, dosya_adi, renk in deneyler:
        tam_yol = os.path.join(sonuc_klasoru, dosya_adi)
        veri = veri_oku(tam_yol)
        m = metrik_hesapla(veri)
        okunanlar.append((etiket, veri, renk, m))
        print(
            f"{etiket:<38} | %{m['yuzde_asim']:<10.2f} | {m['yerlesme']:<20} | {m['kalici_hata']:.2f} deg"
        )

    print('=' * 86 + '\n')

    # Grafik 1: Bas Acisi Takibi (Referans vs P, PI, PID)
    plt.figure(figsize=(12, 5))
    ilk_veri = okunanlar[0][1]
    plt.plot(ilk_veri['t'], ilk_veri['bagil_ref'], 'k--', linewidth=2.0, label='Referans (psi_ref)')
    for etiket, veri, renk, _ in okunanlar:
        plt.plot(veri['t'], veri['bagil_psi'], color=renk, linewidth=1.6, label=etiket)

    plt.title('WAM-V Bas Acisi (Yaw) Basamak Cevabi Karsilastirmasi')
    plt.xlabel('Zaman t (s)')
    plt.ylabel('Bagil Bas Acisi (derece)')
    plt.grid(True, linestyle=':', alpha=0.7)
    plt.legend(loc='best')
    plt.tight_layout()
    grafik1_yolu = os.path.join(sonuc_klasoru, 'grafik_bas_acisi.png')
    plt.savefig(grafik1_yolu, dpi=200)
    plt.close()

    # Grafik 2: Yonelim Hatasi ve Motor Itki Kuvvetleri (2 Alt Grafik)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

    for etiket, veri, renk, _ in okunanlar:
        ax1.plot(veri['t'], veri['hata_deg'], color=renk, linewidth=1.5, label=etiket)
    ax1.axhline(0.0, color='black', linestyle='--', linewidth=1.0)
    ax1.set_title('Bas Acisi Hatasi (e) ve Motor Itki Komutlari')
    ax1.set_ylabel('Aci Hatasi (derece)')
    ax1.grid(True, linestyle=':', alpha=0.7)
    ax1.legend(loc='best')

    pid_veri = okunanlar[-1][1]
    ax2.plot(pid_veri['t'], pid_veri['t_sol'], color='#2b8cbe', linewidth=1.4, label='PID Sol Motor (T_sol)')
    ax2.plot(pid_veri['t'], pid_veri['t_sag'], color='#e34a33', linewidth=1.4, label='PID Sag Motor (T_sag)')
    ax2.axhline(1000.0, color='gray', linestyle=':', linewidth=1.0, label='Itki Siniri (+-1000 N)')
    ax2.axhline(-1000.0, color='gray', linestyle=':', linewidth=1.0)
    ax2.set_xlabel('Zaman t (s)')
    ax2.set_ylabel('Itki Kuvveti (N)')
    ax2.grid(True, linestyle=':', alpha=0.7)
    ax2.legend(loc='best')

    plt.tight_layout()
    grafik2_yolu = os.path.join(sonuc_klasoru, 'grafik_hata_ve_itki.png')
    plt.savefig(grafik2_yolu, dpi=200)
    plt.close()

    print(f'Grafikler kaydedildi:\n  1) {grafik1_yolu}\n  2) {grafik2_yolu}\n')


if __name__ == '__main__':
    main()
