---
title: "Koşu bandında kaymalı yönlendirmeli (skid-steer) mobil robotun konum tutması"
subtitle: "Proje özeti (yaşayan belge), 2 Kasım 2026 itibarıyla"
author: |
  Erdem Bahadır, M.Sc.\
  Doktora öğrencisi, Mekatronik Mühendisliği, İstanbul Teknik Üniversitesi
date: "2 Kasım 2026"
lang: tr
figure-prefix: Şekil
table-prefix: Tablo
toc-title: İçindekiler
---

# Amaç ve çerçeve

Bir Clearpath Jackal (j100-0948), çalışan bir koşu bandının üzerinde yere göre sabit bir konumu ve yönü tutmaktadır. Bant hızı
ölçülmez ve koşu bandından okunmaz; yalnızca robotun kendi algılayıcılarıyla (başlangıç konumunda öğretilen referansa göre
lidar konumlandırma, tekerlek hızları ve platform jiroskopu) bir EKF içinde kestirilir. Problem, gemilerdeki dinamik konum
tutmanın (DP) kara robotu karşılığıdır: bant akıntının, tekerlek hızı iticinin, lidar konumu ise konum referansının yerini alır.
Proje, yazarın İTÜ'deki Sistem Dinamiği ve Kontrol yüksek lisansı sırasında başlamıştır.

**Bant verisi kuralı.** Dış bant hızı kaynakları (FTMS Bluetooth servisi, konsol, simülatörün komut hızı) yalnızca
değerlendirme için kullanılabilir; kestiriciye, denetleyiciye veya denetçiye asla girdi olamaz. Kural üç yolla korunur: statik
test (`test_no_belt_inputs.py`), çalışma zamanı abonelik testi (`test_no_belt_subscriptions.py`) ve her robot oturumundan önce
`ros2 node info` ile canlı kontrol. FTMS kaydedicisi salt okunurdur.

Durum işaretleri: **[ölçüldü]** robot veya simülatör verisinden; **[ön sonuç]** tek koşu, bağımsız referans yok veya çıkarımla
bulunmuş bir parametre; **[doğrulanmadı]** tasarlandı/uygulandı ama gereken yerde test edilmedi. Saatler aksi belirtilmedikçe
UTC'dir.

# Sistem

Robot: Jackal J100 (çamurluklarla 0.508 x 0.43 m), Hesai XT32 lidar (10 Hz, ~128 000 nokta), platform IMU (50 Hz), robot
bilgisayarı i7-13700TE, ROS 2 Jazzy, zenoh. Koşu bandı: Voit Pro Z10, yürüme yüzeyi 1.40 x 0.50 m (yanlarda 3.5 cm boşluk).
Yazılım yedi ROS 2 paketinden oluşur: model, mesajlar, kestirici (lidar konumlandırıcı + EKF), kontrol (PID eklentisi +
güvenlik denetçisi), araçlar (operatör konsolu, kayıt, sistem tanılama, görselleştirme aktarıcısı), salt okunur FTMS
kaydedicisi ve simülatör. Denetleyici çıkışı robotun `twist_mux`'ının en düşük öncelikli girişine gider; joystick ve diğer
teleop girişleri onu ezer, platform acil stopu kilitler. Koordinat sistemi: orijin bant yüzeyinde, bant merkezinin altında; +x
konsola doğru. Ayar noktası $x_0 = +0.03$ m'dir ve referans robot bu noktadayken öğretilir. Yazılım mimarisi @fig:yazrobot ve @fig:yazpc'de, kontrol döngüsü @fig:blok'te gösterilmiştir.

![Yazılım mimarisi, robot tarafı (canlı oturum). Konular tür, hız ve QoS ile (R güvenilir, BE best effort, TL transient local). Gri: Clearpath / üretici düğümleri. Turuncu çerçeve: PC tarafının da okuduğu konular.](figures/diag_software_robot.png){#fig:yazrobot width=100% docx-width=96%}

![Yazılım mimarisi, PC tarafı. Kırmızı: bant verisi; konsolda ve kayıtta biter, koruma denetimi onu döngünün dışında tutar.](figures/diag_software_pc.png){#fig:yazpc width=100% docx-width=94%}

![Robottaki kontrol döngüsü. Kırmızı kesikli yol: lidar zaman ofsetinin bant hızı kestirimi ve ileri besleme üzerinden kapattığı ikinci döngü.](figures/diag_control_block.png){#fig:blok width=100% docx-width=92%}

# Kestirim

Konumlandırıcı, robot hareketsizken ve bant dururken 20 taramadan bir referans bulutu yakalar (hareketsizlik yalnızca robot
algılayıcılarıyla denetlenir) ve sonraki her taramayı buna 3 serbestlik dereceli (x, y, sapma) GICP ile kaydeder. EKF'nin durumu
$[x, y, \psi, v_b]$'dir; tahmin 100 Hz'de tekerlek hızı ve jiroskopla yapılır, lidar konumları 3 s'lik bir geçmiş içinde kendi
zaman damgalarına (artı `lidar_time_offset`) uygulanır ve sonraki adımlar yeniden yayılır.

**Voksel sapması.** Simülasyonda kestirim hatasının kaynağı, kaynak bulutunun voksel ızgarasından gelen ve robot konumuna göre
periyodik (periyot = voksel boyu) bir kayıt sapmasıydı: 0.08 m'de 9 mm genlik. Voksel 0.02 m'ye indirildi; simülasyonda
kestirici hatası 9.0 mm'den 2.1 mm'ye düştü [ölçüldü, sim]. Robotta tarama başına gecikme p95 45.2 ms'dir (ölçüt 50 ms).

**Gerçek robot doğruluğu.** Recording B'de (26 Ekim, bant duruyor, robot elle bant işaretlerine konuldu) durağan gürültü ve
sürüklenme milimetrenin altındadır (x std 0.38 mm, y 0.33 mm, sapma 0.003°). Elle verilen kaydırmalar kestirici hatasını yerleştirme
hatasından ayıramaz; mutlak doğruluk **doğrulanmadı**. G0 kapısında (`run_20261028_133125_g0`, robot e-stop ile sabit) **1 mm ve 2 dakika ölçütleri sağlanmadı**
(lidar konumunda en büyük |x| 2.13 mm, |y| 1.26 mm; 116.7 s lidar konumu). İptal ölçütü ("2 mm'den fazla sürüklenme") BRINGUP'ta kesin tanımlı değildir: lidar konumunda, yavaş eğilim olarak (son ve ilk 2 s) sürüklenme x'te −0.41 mm, y'de +0.13 mm; ayar noktasına uzaklık olarak tepe değer 2.13 mm'dir; `/treadmill/estimate`'te, G0'dan sonra belirlenen tanıma göre (kestirimin 1 s kayan ortalamasının ilk 2 s ortalamasına uzaklığı) tepe değer 1.93 mm'dir. Gecikme p95 (46.3 ms) ve kestirim geçerliliği sağlandı. Durağan
lidarda x std 0.60 mm olduğundan, ~2 dakikada 1 mm tepe ölçütü yalnız algılayıcı gürültüsü nedeniyle sağlanamazdı; sonraki kapılar ölçülen
gürültüden (RMS veya $3\sigma$) tanımlanmalıdır. PC'deki `run_20261028_163037_g0` yanlışlıkla başlatılmış, referans yakalanmadan önce
durdurulmuş bir kayıttır. G0, G1 ve G1b sayıları ham kayıtlardan `analysis/lab_20261028/verify_g0_g1.py` ile yeniden üretilir (arşiv:
`docs/bag_archive.md`).

Robot sabit tutulan G0, lidar konumunda x'te yavaş bir gezinme gösterir (1 s ortalama std 0.53 mm; 0.20 mm tarama-tarama gürültüsü dahil ham std 0.60 mm); bunun çoğu tarama düzleştirmesiyle (yunuslama/yalpa) ilişkilidir. G1b farklıdır: düzleştirme x gezinmesinin küçük bir bölümünü açıklar, gezinme G1'dekinin yaklaşık iki katıdır ve keskin bir 0.128 Hz bileşeni vardır; bu, tekerlek takıl-kay hareketi gibi gerçek bir harekete uygundur [ölçüldü, tek koşu; neden doğrulanmadı].

# Kontrol tasarımı

Boylamsal eksende ileri besleme + PI kullanılır: $v = (\hat v_b + u_x)/\cos\hat\psi$, $u_x = -k_p e_x - I$, geri hesaplamalı
doyma önleme; robot ayarı $\omega_n$ = 1.0 rad/s, $\zeta$ = 0.9. Yanal eksen doğrusallaştırıldığında $\dot y = v_b\psi$,
$\dot\psi = \omega$ olur; kontrol edilebilirlik matrisi $v_b = 0$'da birinci derecedendir: bant durunca yanal konum düzgün geri
beslemeyle kontrol edilemez. Yanal yasa $\omega = -2\zeta\omega_n e_\psi - (\omega_n^2/|v_{ff}|) e_y$ bant hızıyla
programlanır; 0.15 m/s'nin altında (0.05 histerezisle) düşük hız kipine geçilir ve yalnızca x ile yön tutulur. 26 Ekim sistem
tanılamasında ölçülen eyleyiciyle ($K e^{-Ts}/(\tau_m s+1)$, basamaklarda $\tau_m$ 0.083 s, T 0.08 s) $\omega_n$ = 1.0'da faz
payı ~54°, gecikme payı ~0.5 s'dir.

**Arıza davranışı.** Çalışan bant üzerinde durmak güvenli değildir: tekerlekler durunca bant robotu geriye taşır. Kestirim
geçerliyken `fault_track` konum tutmaya devam eder; kestirim yoksa robot son bant hızı kestirimiyle açık döngüde 1.5 s "yürür",
ardından yavaşlar. Bandı yalnızca güvenlik anahtarı veya konsol durdurabilir.

# Simulink modeli ve doğrulama

Tekerlek ölü bölgesi (0.010 m/s) varsayılmış bir değerdir: G1b koşusunda tekerlekler sürenin %83'ünde durdu, bu örneklerin %98'inde komut 5 mm/s'nin altındaydı, ancak 11.6 mm/s'ye kadar olan komutlarda da durdu; koşu (≥ 10 mm/s'de 5 örnek) ölü bölgeyi belirlemek için çok kısadır. Etkisi bir duyarlılık çalışmasıyla denetlenecektir. Lidar sapma gürültüsü (0.01°) ihtiyatlıdır; durağan G0 ve G1 koşuları 0.003–0.004° verir.

`~/treadmill_matlab/simulink/` altındaki model programla kurulur ve parametrelerini kurulu robot ayarlarından okur. EKF ve
denetleyici portları robot kayıtlarına karşı açık döngüde denetlendi: bant hızı kestiriminde 0.2–1.7 mm/s RMS, komutta
0.2–1.2 mm/s RMS fark. Kapalı döngüde, yalnızca gerçek bant hızıyla sürülen model G2c'de robotla x'te 1.5 mm RMS farkla örtüşür;
bant kalkışında tepe hata robotta −64.3 mm, modelde −63.9 mm'dir. G2r'de 0.79 m/s'deki doyma (robot −212 mm, model −211 mm) ve
yanal itme yeniden üretilir; itmelerin boylamsal bileşeni üretilemez.

::: {#tbl:salinim}
Table: G2 sınır çevrimi (100–124 s, bant 0.278 m/s): model ve robot.

| durum | x genliği 1–2.5 Hz [mm] | tepe [Hz] | bant hızı kestirimi std [m/s] | kip değişimi |
|---|---|---|---|---|
| robot G2 (zaman ofseti telafisi yok) | 13.1 | 1.67 | 0.047 | 81 |
| model, G2 denetleyicisi, telafi yok | 6.6 | 1.67 | 0.031 | 80 |
| model, G2 denetleyicisi, telafi 0.19 s | 0.4 | yok | 0.003 | 0 |
| robot G2c (telafi 0.19 s, güncel denetleyici) | 2.0 | çevrim yok | 0.006 | 0 |
:::

@fig:osc'te telafili ve telafisiz modelin bu çevrimdeki yanıtı robot ölçümüyle karşılaştırılıyor.

**Doğrusal analiz.** Simulink Control Design ile, EKF kararlı hal doğrusal eşdeğeriyle değiştirilerek yapılan doğrusallaştırma:
kestiricisiz döngüde faz payı 70°; telafili EKF ile 61° ve 16.4 dB kazanç payı; **telafisiz EKF ile kazanç payı −1.7 dB, kapalı
döngü 1.94 Hz'de kararsız**. Neden: 0.19 s erken damgalanan lidar konumu, EKF'nin 0.19 s önceki tahminiyle karşılaştırılır; aradaki
fark $m\,\dot x$ bant hızı olarak yazılır ve ileri besleme bunu kazanç 1 ile komuta ekler. Bu yol bir türev alıcı gibi davranır
($|L_{ff}| \approx 0.18\,\omega$). Robottaki yeniden giriş hız sınırı ve 0.5 m/s² ivme sınırı genliği sınırlayarak çevrimi
1.67 Hz'de tutmuştur. Yalnız 0.3 s'lik ileri besleme süzgeci de döngüyü kararlı yapar (1.8 dB, 27°), ancak robotta **denenmedi**.

![G2 sınır çevrimi: telafili ve telafisiz model, robotla karşılaştırma.](figures/slx_oscillation.png){#fig:osc width=90%}

# Laboratuvar çalışmaları

* **26 Ekim:** sistem tanılama, robotta zamanlama, Recording B, ZED sürücüsünün çökmesi (döngü ZED'i kullanmaz).
* **FTMS ayar noktasını bildirir**, bant hızını değil. Tekerlek + lidardan bulunan gerçek hızlar FTMS'den −%2 ile +%11 arasında
  farklıdır (yüksek hızlarda FTMS ~%11 düşük okur); gerçek rampalar +0.13..0.22 / −0.20 m/s²'dir.
* **Güvenlik anahtarı** bandı 0.83 m/s'den 1.88 s'de durdurdu (~−0.44 m/s²) [ön sonuç: tek kronometre ölçümü]. Arıza zarfı
  1-B modelle hesaplandı; 1.5 s yürüme süresi seçildi, bant çalışırken gevşek bir emniyet ipi takılır.
* **Kapılar (28 Ekim):** G1 geçersiz (robotun acil stopu açıktı), G1b geçti; G2'de 1.67 Hz sınır çevrimi, v_max üstünde doyma ve
  kestirim geçerliyken robotu durduran yanal arıza görüldü. Kök neden: EKF'de lidar ile tekerlek/IMU verisi arasında 0.19 s zaman
  ofseti. Çevrimdışı tekrar oynatma, simülatör ve Simulink modeli bunu doğruladı. `lidar_time_offset` = 0.19 s, 0.3 s ileri
  besleme süzgeci ve histerezisli kip eşiği birlikte uygulandı; **G2c'de çevrim kayboldu** (x RMS 9.5 → 2.0 mm). Düzeltmeler
  birlikte uygulandığı için robot verisi hangisinin çevrimi kaldırdığını ayıramaz.
* **G2r:** `fault_track` robotta çalıştı (yanal itmeden sonra y ~0.4 s'de 10 mm içine döndü); 0.79 m/s'de yine doyma.
* **Acil stop sırasında integratör birikmesi:** robotun acil stopu kilitliyken denetleyici devredeydi; PI biriktirdi ve bırakılınca
  robot ~10 cm ileri sıçradı. Düzeltme 2 Kasım'da uygulandı (`6eb8bd0`): acil stop etkinken veya durumu bilinmiyorken devreye alma reddedilir,
  devredeyken integratörler dondurulur ve komut sıfırda tutulur, bırakılınca tekerlek hızından yeniden başlar; konsol "komut var, tekerlek
  dönmüyor" uyarısı verir. Simülasyonda doğrulandı (aşım +48.9 → +8.9 mm) [ölçüldü, sim]; **robotta henüz denenmedi**.

# İlgili çalışmalar ve özgünlük

Claude Science ile yapılan literatür taraması (`sources/novelty_check_treadmill_dp.md`; [V] doğrulandı, [UNVERIFIED]
doğrulanmadı) en yakın çalışmaları şöyle sıralar: hareketli montaj hatlarında tekerlekli robotlar (Unhelkar vd. [V]; hat hızı
dışarıdan ölçülüyor), koşu bandı ve eylemsiz olmayan zeminde **bacaklı** robotlar, yol simülatörlerinde ölçekli araçlar ve gemi
DP'si. Eski notlara düzeltmeler: 2026 taraması (arXiv 2604.20990) **yalnızca bacaklı robotları** kapsar; T-Mech'teki değişmez
süzgeç makalesi **Gao, Yuan ve Gu 2022**'dir ve o da bacaklı robotlar içindir. İki sensörden kaynaşmış bir bozucu kestiriminin
ileri beslenmesinde sensörler arası zaman ofsetinin yarattığı kararsızlık için yayımlanmış bir kararlılık koşulu bulunamadı.

# Planlanan makale

Çerçeve: "Yüzeyi ölçmeden hareketli yüzeyde dinamik konum tutma". Ana katkı: kestirime dayalı ileri beslemede zaman ofsetinin
yol açtığı kararsızlık; zaman ofseti için bir kararlılık sınırı, zaman ofsetinin çevrimiçi kestirimi ve konum tutma altında gözlenebilirliği
(iyi konum tutma zaman ofsetini gözlenemez kılar). İkincil katkı: IMU ile bant ivmesi (kalkış hatasını azaltmak için). Hedef dergi:
Control Engineering Practice. Hakemlerin soracağı eksikler: bağımsız referans (bant hızı algılayıcısı, dış konum ölçümü),
robotta zaman ofseti taraması (0–0.25 s) ve tekrarlı denemeler (şu an her robot sonucu tek koşudur).

# Açık konular

Bağımsız referans; ölçülen gürültüye dayalı kapı ölçütleri, G3/G4 ve tekrarlar; robotta zaman ofseti taraması ve
çevrimiçi kestirim; acil stop düzeltmesinin robotta denenmesi; IMU ile bant yavaşlaması algılama; güvenlik anahtarının bağımsız ölçümü ve kaput mesafesi; simülatörde bant
rampasının kalibrasyonu ve v1.3 temel matrisi; Simulink modelinde yanal bozucu ve itme kuvveti modeli; Simulink modelinde tekerlek ölü bölgesi ile lidar x / sapma gürültüsü için duyarlılık çalışması.

Ayrıntılar ve kaynak dosyalar için İngilizce rapora (`report_en.pdf`) bakınız.

# Teşekkür {-}

Yazılım, analiz ve bu raporun yazımında Claude Code (Anthropic) desteği alınmıştır; tüm sonuçlar yazar tarafından denetlenmiştir.
