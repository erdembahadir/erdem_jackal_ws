#!/usr/bin/env python3
"""Generates TREADMILL_SIM_BASLATMA.txt (Turkish startup guide) from the README of erdem_treadmill_tools.

The commands are taken from the README ("### Terminal N: ..." code blocks), so the guide and the README cannot differ.
Writes docs/TREADMILL_SIM_BASLATMA.txt; with --desktop also a copy on the desktop (xdg-user-dir DESKTOP).
usage: python3 docs/make_baslatma.py [--desktop]
"""
import argparse
import os
import re
import subprocess
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
README = os.path.join(HERE, '..', 'src', 'treadmill', 'erdem_treadmill_tools', 'README.md')
NAME = 'TREADMILL_SIM_BASLATMA.txt'
TREADMILL_YAML = os.path.join(HERE, '..', 'src', 'treadmill', 'erdem_treadmill_description', 'config', 'treadmill.yaml')
with open(TREADMILL_YAML, encoding='utf-8') as _f:
    MIN_KMH = yaml.safe_load(_f)['treadmill']['speed']['min_kmh']['value']
MIN_TEXT = f'{MIN_KMH:g} km/h (≈{MIN_KMH / 3.6:.3f} m/s)'

# Turkish text per terminal number: (title, what it does, what to expect)
TERMINALS = {
    1: ('Simulator (Gazebo + RViz + estimator)',
        'Gazebo penceresi (bant uzerinde hareket eden beyaz cizgiler), RViz (robot, lidar, TF, kirmizi x0 isareti) ve '
        'konum kestirici acilir. Kontrolcu BU TERMINALDE BASLAMAZ.',
        ['Ilk acilis 30-60 sn surer. Robot bant uzerinde x0 noktasinda (x = 0.03 m) durur.',
         'RViz\'de robot bant yuzeyinde gorunur. Simulasyon "Successfully switched controllers" ve '
         '"lidar_localizer: scan ..." ve "lidar_watchdog: lidar OK: first scan ..." satirlarindan sonra hazirdir.',
         '15 sn icinde lidar taramasi gelmezse "NO LIDAR SCANS ..." hatasi yazar: Ctrl-C, sim_kill, tekrar baslat.',
         'Referans (lidar) HENUZ alinmadi: konsolda "no reference captured: press r" gorursunuz. Bu normaldir.']),
    2: ('Kontrolcu ve guvenlik denetleyicisi',
        'controller_node (devre disi baslar) ve safety_supervisor acilir. Supervisor baslangictan itibaren konum '
        'sinirlarini izler (durum: monitor).',
        ['Logda "controller_node: pid, input /treadmill/estimate" gorunur. Robot hareket etmez.']),
    3: ('Station keeping konsolu',
        'Tek satirlik durum cubugu: mod, x, y (mm), yaw hatasi, bant hizi tahmini (vb), tahmin gecerli mi (ve neden degil), '
        'supervisor durumu, son cevap/ret nedeni. Her servis cevabi (kabul veya ret) ayrica durum cubugunun USTUNDE kendi satirinda '
        'tam olarak yazilir (saat ile).',
        ['Basta: DISENGAGED ... est INVALID: no reference captured: press r ... sup monitor']),
    4: ('Bant klavyesi',
        'Bant hizini ve egimi komut eder (/treadmill/cmd_speed, /treadmill/cmd_incline).',
        ['Durum satiri: cmd 0.00 m/s 0 % | actual 0.00 m/s 0.0 %. Acilmasi bandi degistirmez; tusa basinca calisir.']),
    5: ('Elle surus (teleop klavyesi) - istege bagli',
        'Robotu elle oynatmak icin. teleop_twist_keyboard son komutu TEKRARLAR: durmak icin k tusu. '
        'r tusuna basmadan once bu terminali Ctrl-C ile KAPATIN.',
        ['i ileri, , geri, j/l don, k dur. Teleop kontrolcunun onundedir; engaged iken herhangi bir teleop komutu '
         'kontrolcuyu otomatik devre disi birakir (konsol: "disengaged by teleop").']),
}


def read_terminals():
    text = open(README, encoding='utf-8').read()
    out = {}
    for m in re.finditer(r'^### Terminal (\d+): [^\n]*\n(.*?)```bash\n(.*?)\n```', text, re.S | re.M):
        out[int(m.group(1))] = m.group(3).strip()
    return out


def build(cmds):
    L = []
    w = L.append
    w('TREADMILL SIMULASYONU BASLATMA REHBERI')
    w('=' * 60)
    w('(Bu dosya src/treadmill/erdem_treadmill_tools/README.md dosyasindan docs/make_baslatma.py ile uretilir.)')
    w('')
    w('GENEL')
    w('- Her terminalde komutlar asagida tam olarak verilmistir (source + sim_mode dahil); oldugu gibi yapistirin.')
    w('- Terminalleri BU SIRAYLA acin. Sim penceresi hazir olmadan 2. terminali acmayin (en az 30-60 sn bekleyin).')
    w('- Robot x0 = 0.03 m noktasindadir. Bant HAREKETSIZ iken referans alinmalidir.')
    w('- Ayni anda yalnizca BIR simulasyon: sim.launch.py, ayni ROS domain\'inde (42) baska bir simulasyon calisiyorsa')
    w('  baslamayi reddeder ("another erdem_treadmill sim is already running ... sim_kill"). O zaman once:')
    w('      source ~/erdem_jackal_ws/install/setup.bash && ros2 run erdem_treadmill_sim sim_kill')
    w('')
    for n in sorted(TERMINALS):
        title, what, expect = TERMINALS[n]
        w('-' * 60)
        w(f'TERMINAL {n}: {title}')
        w('-' * 60)
        w('Komut:')
        w('')
        w('    ' + cmds[n])
        w('')
        w('Ne yapar: ' + what)
        w('Ne beklenir:')
        for e in expect:
            w('  * ' + e)
        w('')
    w('=' * 60)
    w('CALISMA AKISI')
    w('=' * 60)
    w('1) Terminal 1-4 acik. (Istersen Terminal 5 ile robotu elle surup x0 civarina getir; bitince k, sonra Ctrl-C ile Terminal 5\'i KAPAT.)')
    w('2) Bant dururken konsolda   r   -> lidar referansi alinir ve kestirici sifirlanir (yaklasik 3 sn).')
    w('   Ustte "reference captured: ... still: lidar X mm" satiri ve durum cubugunda "est OK" gormelisin.')
    w('   Bant calisiyorsa veya robot hareket ediyorsa r reddedilir; nedeni kendi satirinda yazar.')
    w('3) Konsolda   e   -> kontrolcu devreye girer (ENGAGED). Gecersiz tahmin veya x0 cevresi disinda ise reddedilir ve nedeni yazilir')
    w('   (guvenli bolge: x0 +-0.15 m, y +-0.08 m, yaw +-20 derece).')
    w('4) Bant terminalinde bant hizlarini degistir: 3 (0.5 m/s), sonra PgUp, Up, Up (0.8), 1 (0.3), bosluk (0).')
    w('5) Konsolda rahatsiz edici itmeler (sadece simulasyon): i/k, j/l, u/o. Durum cubugu "peak y / yaw" ile tepki gorunur.')
    w('   NOT: y yonundeki duzeltme bant hareketi ister (robot nonholonomik; y direksiyonla duzeltilir). Bant hizi 0 iken')
    w('   dusuk hiz modu gecerlidir: x ve yaw tutulur, yanal itme sonrasi y kalir.')
    w('6) Elle mudahale: Terminal 5\'te herhangi bir tus -> kontrolcu DISENGAGED olur. Tekrar devreye almak icin konsolda e.')
    w('')
    w('=' * 60)
    w('TUS TABLOLARI')
    w('=' * 60)
    w('Konsol (Terminal 3):')
    w('  e        devreye al (engage)')
    w('  d        devre disi birak (disengage)')
    w('  r        lidar referansi al + kestiriciyi sifirla (bant dururken, robot x0\'da, kontrolcu disengaged)')
    w('  x        supervisor estop\'unu sifirla')
    w('  i / k    it +x (ileri) / -x (geri)          (sadece simulasyon)')
    w('  j / l    it +y (sol) / -y (sag)             (sadece simulasyon)')
    w('  u / o    yaw darbesi + (sol) / - (sag)      (sadece simulasyon)')
    w('  q        konsoldan cik (kontrolcu modu degismez)')
    w('')
    w('Bant klavyesi (Terminal 4):')
    w('  Yukari / Asagi      hiz +-0.05 m/s')
    w('  PgUp / PgDn         hiz +-0.2 m/s')
    w('  Sag / Sol           egim +-1 %')
    w('  1 .. 8              hiz 0.3 .. 1.0 m/s')
    w('  bosluk              hiz 0')
    w('  i                   egim 0   (konsoldaki i ile KARISTIRMAYIN: o itme tusudur)')
    w('  q                   hiz 0 yap ve cik')
    w('  Hiz ya 0 ya da >= 0.28 m/s olabilir; 0\'dan yukari 0.28\'e atlar, 0.28\'in altina inince 0 olur.')
    w(f'  (0.28 m/s bu aracin minimumudur; simulator ve kosu bandi minimumu {MIN_TEXT}.)')
    w('')
    w('Teleop (Terminal 5):  i ileri   , geri   j sola don   l saga don   k DUR')
    w('')
    w('=' * 60)
    w('ESTOP KURTARMA')
    w('=' * 60)
    w('Robot bant ucuna / motor kaputuna cok yaklasirsa supervisor estop ister; bant durur ve hiz komutlari yok sayilir.')
    w('Konsol durumu "sup estop" olur. Kurtarma:')
    w('  1) Bant terminalinde  bosluk  (hiz 0)')
    w('  2) Konsolda           x       (estop sifirla)')
    w('  3) Robotu x0\'a getir (Terminal 5 ile elle; k ile durdur, sonra Terminal 5\'i kapat), robot dursun')
    w('  4) Gerekirse konsolda r (tahmin gecersizse), sonra  e  (tekrar devreye al)')
    w('')
    w('=' * 60)
    w('KAPATMA SIRASI')
    w('=' * 60)
    w('  1) Bant terminalinde bosluk, sonra q (bant 0).')
    w('  2) Konsolda d (devre disi), sonra q.')
    w('  3) Terminal 5 (varsa): Ctrl-C.')
    w('  4) Terminal 2 (kontrolcu): Ctrl-C.')
    w('  5) Terminal 1 (simulator): Ctrl-C ve kapanmasini bekle (10-20 sn).')
    w('')
    w('TEMIZLIK (kapattiktan sonra; en kolayi):')
    w('  source ~/erdem_jackal_ws/install/setup.bash && ros2 run erdem_treadmill_sim sim_kill')
    w('  Simulasyonu, tum ROS dugumlerini ve gz sim\'i durdurur, kullanilmayan Fast DDS paylasimli bellegini siler ve kalanlari yazar:')
    w('  "left in domain 42: 0" ve "gz sim processes on this machine (any domain): 0" gormelisin. Terminallere dokunmaz.')
    w('  Sadece listelemek icin: ros2 run erdem_treadmill_sim sim_kill --list')
    w('')
    w('TEMIZLIK KONTROLU (elle)')
    w('  pgrep -fc "gz sim"')
    w('Sonuc 0 olmali. Daha genis kontrol:')
    w('  pgrep -fa "gz sim|erdem_treadmill|parameter_bridge|rviz2|ros2 launch"')
    w('Bos donmeli. sim_kill sonrasinda bile bir sey kaldiysa TAM TEMIZLIK (sirayla):')
    w('  pkill -INT -f "ros2 launch"; sleep 8')
    w('  pkill -f "gz sim"; pkill -f "ruby.*gz"; sleep 2')
    w('  pkill -9 -f "gz sim|erdem_treadmill|ros_gz|parameter_bridge|rviz2|twist_mux|j100_0000|ekf_node|marker_server|joy_linux|imu_filter"')
    w('  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null     # artik Fast DDS paylasimli bellek')
    w('  ros2 daemon stop')
    w('Sonra tekrar: pgrep -fa "gz sim|erdem_treadmill|rviz2" -> bos olmali.')
    w('')
    w('SORUN GIDERME')
    w('  * "est INVALID: no reference captured": henuz r basilmadi.')
    w('  * r "belt is running" derse: bant terminalinde bosluk, hiz 0 olana kadar bekle.')
    w('  * "reference rejected: robot moved relative to the lab ... (lidar: X mm ...; limits 10.0 mm ...)": robot laboratuvara gore\n'
      '    hareket etti (bant veya surus). Bandi durdur, robot dursun, r\'yi tekrarla. Hareketsiz robotta olculen deger ~2-3 mm.')
    w('  * Sim baslatildiktan sonra "NO LIDAR SCANS ..." (lidar_watchdog): Ctrl-C, sim_kill, tekrar baslat.')
    w('  * "ros2 param list /lidar_localizer" -> "Node not found" (dugum calisiyor): sim_mode her terminalde ros2 daemon\'u\n'
      '    durdurur; ilk komut grafi 0.5 sn icinde tam goremeyebilir. Kesfe zaman ver:\n'
      '        ros2 param list /lidar_localizer --spin-time 5\n'
      '    (veya once bir kez "ros2 node list" calistir). Durganlik sinirlari: ros2 param get /lidar_localizer still_max_translation')
    w('  * Kontrolcu devre disiyken gelen "Velocity command timed out. Braking." uyarisi (yaklasik her 1-1.5 sn) normaldir:\n'
      '    komut gelmedigi icin surekli tekrarlanan (simulasyon saniyesinde bir) bir uyaridir; robota komut gonderen yoktur.')
    w('  * e "outside the safe zone": robotu x0\'a yaklastir (Terminal 5).')
    w('')
    return '\n'.join(L)


def main():
    ap = argparse.ArgumentParser(description='Generate docs/TREADMILL_SIM_BASLATMA.txt from the erdem_treadmill_tools README.')
    ap.add_argument('--desktop', action='store_true', help='also write a copy on the desktop (default: repo copy only)')
    args = ap.parse_args()
    cmds = read_terminals()
    missing = [n for n in TERMINALS if n not in cmds]
    if missing:
        sys.exit(f'README has no code block for terminal(s) {missing}')
    extra = [n for n in cmds if n not in TERMINALS]
    if extra:
        sys.exit(f'README has terminal(s) {extra} without a Turkish description in make_baslatma.py')
    text = build(cmds)
    path = os.path.join(HERE, NAME)
    open(path, 'w', encoding='utf-8').write(text)
    print('wrote', path)
    if args.desktop:
        desktop = subprocess.run(['xdg-user-dir', 'DESKTOP'], capture_output=True, text=True).stdout.strip()
        if desktop and os.path.isdir(desktop):
            open(os.path.join(desktop, NAME), 'w', encoding='utf-8').write(text)
            print('wrote', os.path.join(desktop, NAME))


if __name__ == '__main__':
    main()
