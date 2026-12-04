# FBWX — Ayar (Tuning) Prosedürü ve Uçuş Test Kartı

Bu belge ArduPlane FBWX modunu (mod numarası 27, `MODE_FBWX_ENABLED`) yeni bir
uçağa adım adım devreye almak içindir. İki bölümden oluşur: ayar prosedürü ve
sorti bazlı uçuş test kartları.

> **Önemli sınırlamalar**
>
> - Varsayılan parametreler ve bu belgedeki başlangıç değerleri yalnızca SITL
>   uçak modellerinde doğrulanmıştır. Gerçek bir uçakta doğrulanmamıştır;
>   başlangıç noktası olarak alın, sonuç olarak değil.
> - Departure **mantığı** SITL'de test edilmiştir (algılama, roll girdisinin
>   yok sayılması, limit içine dönünce kurtarma), ancak SITL uçak modeli
>   gerçek bir departure/spin üretmez; test, limitler kaydırılarak yapılmıştır.
>   Gerçek bir departure'dan kurtarma uçuşta ilk kez denenecektir; ilgili test
>   noktası aşağıda "ilk kez" olarak işaretlidir.
> - SITL nozzle modeli basittir ve nozzle çiftli uçakta hava hızı yokken yaw
>   kontrolü yoktur (yaw nozzle'ı veya pervane akışında rudder gerekir).
> - Uçuş profilleri (`AP_PLANE_PROFILES_ENABLED`, Aşama F) yalnızca SITL'de
>   test edilmiştir. Uçuşta servo yapılandırması değiştirmek, yanlış kurulmuş
>   bir profilde kontrol kaybına yol açabilir; Kart 7'deki yer kontrolleri
>   atlanmamalıdır.
> - Belgedeki irtifa, hız ve tolerans değerleri öneridir. Kendi uçağınız,
>   sahanız ve emniyet kurallarınıza göre test sorumlusu tarafından
>   onaylanmalıdır.

---

## Bölüm 1 — Ayar prosedürü

### 1.0 Ön koşullar

FBWX kendi iç döngü PID'lerine sahip değildir; ArduPlane'in roll, pitch ve yaw
**rate** kontrolcülerini kullanır. Bu yüzden önce standart ayar bitmiş olmalıdır.

| # | Koşul | Nasıl doğrulanır |
|---|---|---|
| 1 | MANUAL ve FBWA'da uçak trimli ve sorunsuz uçuyor | Uçuş |
| 2 | Roll ve pitch AUTOTUNE tamamlandı (`RLL_RATE_*`, `PTCH_RATE_*`) | Log: `PIDR`, `PIDP` takip iyi |
| 3 | `YAW_RATE_ENABLE = 1` ve yaw rate PID ayarlı (`YAW_RATE_*`) | AUTOTUNE'da rudder ekseni; log `PIDY` |
| 4 | Hava hızı sensörü kalibre | `ARSPD_RATIO`, rüzgârlı günde daire uçuşu |
| 5 | `AIRSPEED_MIN` ve `AIRSPEED_MAX` gerçek değerlere ayarlı | Stall hızı testi (FBWA, emniyetli irtifa) |
| 6 | `SCALING_SPEED` normal seyir hızına yakın | — |
| 7 | Mod anahtarında FBWX'ten **tek hareketle** MANUAL ve FBWA'ya dönüş var | Yerde kontrol |

`AIRSPEED_MIN`/`MAX` özellikle önemlidir: g/pitch-rate geçiş hızı
(`FBWX_XOVER_SPD = 0` iken 1.5 × `AIRSPEED_MIN`), düşük hız gaz koruması ve
aşırı hız koruması bu iki değerden türetilir.

Yaw yüzeyi yoksa veya `YAW_RATE_ENABLE = 0` ise mod yine çalışır, ancak
sideslip komutu, knife-edge tutma ve yaw nozzle'ı devre dışı kalır; rudder
çubuğu yaw damper çıkışına eklenir.

### 1.1 Yer kontrolleri

1. **Minimum yüzey kontrolü.** FBWX roll ve pitch otoritesi yoksa devreye
   girmez ve `FBWX: no roll control surface` / `no pitch control surface`
   mesajı verir. Servo fonksiyonlarını atadıktan sonra yerde moda girip bu
   mesajın **gelmediğini** doğrulayın.
2. **Yüzey yönleri.** FBWX'te, çubuklar nötr:
   - Burnu elle yukarı kaldırın → elevatör burun aşağı yönde sapmalı.
   - Sağ kanadı aşağı yatırın → aileronlar sola yatış yönünde sapmalı.
   - Burnu sağa çevirin → rudder sola sapmalı.
   Çubuk yönleri MANUAL ile aynı olmalı.
3. **AoA / sideslip kanatçıkları (varsa).**
   - `FBWX_AOA_PIN`, `FBWX_SSA_PIN`: analog pin numaraları (−1 = sensör yok,
     AHRS tahmini kullanılır).
   - Kanatçığı gövde referansına göre 0°'ye getirin, voltajı okuyun →
     `FBWX_AOA_VZERO` / `FBWX_SSA_VZERO`.
   - Bilinen bir açıya (ör. ±20°, açıölçerle) getirin →
     `SCALE = açı farkı / voltaj farkı` (derece/volt). Burun hava akışına göre
     yukarıdayken voltaj düşüyorsa ölçek negatiftir. Sideslip, hava akışı
     **sağdan** gelirken pozitiftir.
   - Kanatçığı elle oynatıp logda `FBWX.AoA` ve `FBWX.SSA`'nın doğru işaret ve
     büyüklükte değiştiğini görün.
   - AoA sınırlayıcı ve departure algılama **yalnızca** AoA sensörü takılı,
     sağlıklı ve AHRS tahminiyle uyumluyken çalışır. Sensör tahminden 1 s
     boyunca 15°'den fazla saparsa `FBWX: AoA sensor fault, using estimate`
     mesajı gelir ve tahmine dönülür.
4. **Thrust vectoring (varsa).**
   - Servo fonksiyonları: 190 ThrustVectorPitch, 191 ThrustVectorYaw veya
     192/193 ThrustVectorLeft/Right çifti.
   - FBWX'te burnu elle aşağı itin → nozzle, itkiyi burnu **kaldıracak** yönde
     saptırmalı (elevatörle aynı yönde tepki). Ters ise `SERVOn_REVERSED`.
   - Nozzle çiftinde sağ kanadı elle aşağı yatırın → sol nozzle burun yukarı,
     sağ nozzle burun aşağı yönde sapmalı (uçağı sola yatırarak düzeltir;
     elevonlarla aynı mantık).
   - İlk uçuşlarda `FBWX_TVC_GAIN = 0` (nozzle ortada).
5. **Show anahtarı (kullanılacaksa).** `FBWX_SHOW_CH` kanalı 1800 PWM üstünde
   show alt modunu seçer. İlk sortilerde `FBWX_SHOW_CH = 0` bırakın.

### 1.2 Aşamalı devreye alma

Her aşamada yalnızca bir özellik açılır. Bir aşamanın uçuş kartı (Bölüm 2)
geçilmeden sonrakine geçmeyin.

#### Aşama A — Rate komutu ve tutum tutma

Başlangıç parametreleri:

| Parametre | Değer | Neden |
|---|---|---|
| `FBWX_RLL_RATE` | 90 | Varsayılan 180; yarısıyla başla |
| `FBWX_PIT_RATE` | 60 | Varsayılan 120 |
| `FBWX_YAW_RATE` | 0 | Rudder doğrudan + yaw damper |
| `FBWX_XOVER_SPD` | −1 | g komutu kapalı, her hızda pitch rate |
| `FBWX_SSA_MAX` | 0 | Sideslip komutu kapalı |
| `FBWX_KE_GAIN` | 0 | Knife-edge tutma kapalı |
| `FBWX_TVC_GAIN` | 0 | Nozzle ortada |
| `FBWX_HOLD_TC` | 0.2 | Varsayılan |
| `FBWX_OPTIONS` | 7 | Tüm korumalar açık (eksenel roll kapalı) |

Ne aranır (log `FBWX`): `RDes`↔`R` ve `PDes`↔`P` örtüşmeli; çubuk bırakılınca
`HOLD_ROLL`/`HOLD_PITCH` bayrakları gelmeli ve tutum sabit kalmalı.

| Belirti | Düzeltme |
|---|---|
| Rate takibi gecikmeli/yumuşak | Sorun FBWX'te değil: `RLL_RATE_FF/P`, `PTCH_RATE_FF/P` ayarını gözden geçirin |
| Hızlı salınım | Rate PID `P`/`D` fazla; AUTOTUNE'u tekrarlayın |
| Çubuk bırakınca geri sekme (overshoot) | `FBWX_HOLD_TC` düşürün (0.1) |
| Yüzey doyduktan sonra tutum kayıyor | `FBWX_HOLD_TC` artırın (0.3–0.4) |
| Dik tırmanış/dalışta burun yana kayıyor | Rudder nötrde bırakılmalı; yaw rate PID ayarını kontrol edin |

Takip iyiyse `FBWX_RLL_RATE` ve `FBWX_PIT_RATE`'i kademeli olarak hedef
değerlere çıkarın.

#### Aşama B — g komutu ve pitch-rate/g harmanı

`FBWX_XOVER_SPD = 0` (1.5 × `AIRSPEED_MIN`) veya bilinçli bir hız. Bu hızın
%80'inin altında çubuk pitch rate, %120'sinin üstünde yük faktörü ister;
arada harmanlanır (log `FBWX.W`: 0 = rate, 1 = g).

Başlangıç: `FBWX_G_MAX = 3`, `FBWX_G_MIN = −1`, `FBWX_NZ_P = 10`,
`FBWX_NZ_I = 20`, `FBWX_TCOMP_ANG = 60`.

Ne aranır: `NzD`↔`Nz` örtüşmeli. Nötr çubukta uçak uçuş yolunu tutar; yatışta
`FBWX_TCOMP_ANG`'e kadar dönüş kompanzasyonu ile irtifa korunur.

| Belirti | Düzeltme |
|---|---|
| g'ye yavaş ulaşıyor | `FBWX_NZ_P` artır (adım 2) |
| g'de kalıcı hata / nötrde yavaş irtifa kayması | `FBWX_NZ_I` artır (adım 5) |
| Pitch'te yavaş salınım (1–2 s periyot) | `FBWX_NZ_I` düşür, sonra `NZ_P` |
| Geçiş hızı civarında çubuk hissi sıçrıyor | `FBWX_XOVER_SPD`'yi normal manevra hızlarının dışına taşıyın |
| Dönüşte irtifa kaybı | `FBWX_TCOMP_ANG` kontrol; hava hızı kalibrasyonu |

Sonra `FBWX_G_MAX`/`G_MIN`'i **yapısal limitin altında** kalan hedef değerlere
çıkarın. `G_LIMIT` bayrağı talebin sınıra dayandığını gösterir.

**Sabit yarıçaplı loop (isteğe bağlı): `FBWX_RAD_SPD`.** Varsayılan 0'da çubuk
hızdan bağımsız yük faktörü ister; sabit çubukla loop yuvarlak olmaz, çünkü
sabit g'de yarıçap hızın karesiyle değişir. `FBWX_RAD_SPD > 0` yapılırsa
çubuğun eklediği yük faktörü `(hız / RAD_SPD)²` ile ölçeklenir, yani çubuk
uçuş yolu yarıçapını ister. `RAD_SPD`, tam çubuğun `G_MAX` verdiği hızdır.

- `RAD_SPD`'yi loop'a giriş hızının biraz üstüne ayarlayın. Hız bunun üstüne
  çıkarsa (loop'un iniş yarısı) talep g limitine dayanır ve yarıçap büyür.
- Loop tepesindeki hız, `FBWX_XOVER_SPD` harman bölgesinin (geçiş hızının
  %120'si) üstünde kalmalı; altına düşerse çubuk pitch rate'e döner ve tepe
  sıkışır. Gerekirse `FBWX_XOVER_SPD`'yi düşürün.
- Bu modda düşük hızda tam çubuk daha az g verir; çubuk hissi değişir.

#### Aşama C — Koordinasyon, sideslip komutu, knife-edge

`FBWX_YAW_RATE = 60`, `FBWX_SSA_P = 2`, `FBWX_SSA_MAX = 10`, sonra
`FBWX_KE_GAIN = 3`.

Ne aranır: rudder nötrde yuvarlanmalarda `SSA` sıfıra yakın; rudder çubuğu ile
`SSAD`↔`SSA` örtüşmeli (`SSA_COMMAND` bayrağı). `FBWX_TCOMP_ANG` ötesi yatışta
`KNIFE_EDGE` bayrağı ile sideslip talebi uçuş yolunu tutmalı.

| Belirti | Düzeltme |
|---|---|
| Dönüş girişinde kayma (top dışarıda) | `FBWX_SSA_P` artır (adım 0.5) |
| Yaw'da salınım / kuyruk sallama | `FBWX_SSA_P` düşür; `YAW_RATE_*` PID kontrol |
| Knife-edge'de irtifa kaybı | `FBWX_KE_GAIN` artır; `FBWX_SSA_MAX` yeterli mi? |
| Knife-edge'de yunuslama (yavaş salınım) | `FBWX_KE_GAIN` düşür |
| Sideslip sensörü yokken tutarsızlık | AHRS tahmini ivmeölçerden gelir; kazançları düşük tutun |

#### Aşama D — Zarf koruması

1. **Stall AoA'sını ölçün** (AoA sensörü şart). Kanatçık okuması yalnızca
   `FBWX` log mesajında, yani FBWX modundayken kaydedilir (`AOA` log mesajı
   AHRS tahminidir, kanatçık değildir). Bu yüzden: `FBWX_AOA_MAX`'ı geçici
   olarak beklenen stall açısının üstüne alın (sınırlayıcı etkisiz kalır),
   emniyetli irtifada FBWX'te gazı kısıp yavaşça stall'a yaklaşın, kırılma
   anındaki `FBWX.AoA` değerini logdan okuyun. Kurtarma MANUAL veya FBWA ile.
   Ters uçuş yapılacaksa negatif stall için de tekrarlayın. Bu uçuşta AoA
   koruması **yoktur**; Kart 4'ün irtifa kuralları geçerlidir.
2. `FBWX_AOA_MAX = stall AoA − 3°`, `FBWX_AOA_MIN = negatif stall + 3°`.
   `AOA_MAX ≤ AOA_MIN` yapılırsa AoA sınırlayıcı kapanır.
3. `FBWX_AOA_P = 4` ile başlayın. Pitch rate talebi
   `(AOA_MAX − AoA) × AOA_P` ile sınırlanır.
4. Show alt modu: `FBWX_AOA_SHOW` (varsayılan 25°) show kanalı seçiliyken
   `AOA_MAX` yerine geçer; departure limitleri de onunla kayar.

| Belirti | Düzeltme |
|---|---|
| AoA limiti aşıyor (overshoot) | `FBWX_AOA_P` düşür (sınırlama daha erken başlar) |
| Limite yaklaşırken pitch tepkisi çok erken kesiliyor | `FBWX_AOA_P` artır |
| Yanlış `sensor fault` mesajları | Kanatçık kalibrasyonu; kanatçık pervane/gövde akışında mı? |
| Yanlış `departure, recovering` | `AOA_MAX/MIN` çok dar; sensör gürültüsü |

Diğer korumalar (`FBWX_OPTIONS` bitleri):

- bit 0 **LowSpeedThrottle**: hava hızı `AIRSPEED_MIN`'in %115'inden
  `AIRSPEED_MIN`'e düşerken gaz tam güce doğru yükseltilir. Gaz çubuğu
  rölantideyken **çalışmaz** (bilinçli tasarım; rölantide düşük hız koruması
  yoktur).
- bit 1 **Overspeed**: `AIRSPEED_MAX` ile %110'u arasında gaz kısılır ve ufka
  doğru en fazla 1 g eklenir.
- bit 2 **AHRSFailsafe**: AHRS 2 s sağlıksız kalırsa FBWA'ya geçilir.
- bit 3 **AxialRoll** (koruma değil, kontrol kanunu seçeneği; **varsayılan
  kapalı**): roll çubuğu
  azami roll hızının %30'undan fazlasını isterken ve pitch/rudder çubukları
  nötrken pitch ve yaw **tutumu** tutulur; uçak kendi ekseni etrafında döner ve
  hattında kalır (%15–%30 arasında yumuşak geçiş). Kapalıyken nötr pitch çubuğu
  roll boyunca yük faktörüyle uçuş yolunu tutmaya çalışır ve hızlı roll'da
  irtifa kaybeder. SITL'de yalnız roll çubuğuyla 2 s'lik roll'da irtifa kaybı
  yaklaşık yarıya indi (15 m → 8 m). Ancak gövdeye açılı (insidanslı veya
  kamburlu) kanat, burun sabit tutulunca ters konumda uçağı hattından iter:
  F3A P23 simülasyonunda bu seçenek açıkken hat hataları arttı (18/18 yerine
  17/18). Simetrik, sıfır insidanslı kanatlı uçaklarda deneyin; pilot hattı
  çubukla düzeltiyorsa kapalı bırakın. Ters uçuşta burnun tutulabilmesi için
  `FBWX_AOA_MIN` kanadın negatif taşıma açısına yer bırakmalıdır.

Departure: AoA limitlerin 10° dışına veya (sideslip sensörü varsa) sideslip
`SSA_MAX + 20°` üstüne 0.3 s çıkarsa roll ve rudder girdileri sıfırlanır, 1 s limit içinde kalınınca
`FBWX: recovered` gelir.

#### Aşama E — Kontrol tahsisi ve thrust vectoring

- **Elevon / V-kuyruk:** ayar parametresi yoktur. Pitch önceliklidir; roll
  (elevon) veya yaw (V-kuyruk) talebi pitch'in bıraktığı sapmaya kısılır
  (`ALLOCATION` bayrağı). Doyma eşiği `MIXING_GAIN`'e bağlıdır.
- **Nozzle:** `FBWX_TVC_GAIN = 0.5` ile başlayın, 1.0'a, gerekirse üstüne
  çıkın. Nozzle aynı eksenin yüzey talebini izler.
- `FBWX_TVC_SPD`: nozzle bu hıza kadar tam, iki katında sıfır. Yüksek hızda
  nozzle + yüzey birlikte aşırı kazanç veriyorsa seyir hızının altına ayarlayın.
  0 = her hızda aktif.

| Belirti | Düzeltme |
|---|---|
| Nozzle açıkken yüksek hızda pitch salınımı | `FBWX_TVC_SPD` ayarla veya `TVC_GAIN` düşür |
| Düşük hızda burun tutulamıyor | `TVC_GAIN` artır; itki/ağırlık yeterli mi? |
| Nozzle çiftinde roll yok | Pitch önceliklidir; pitch talebi doymuşsa roll'a pay kalmaz |

#### Aşama F — Uçuş profilleri

Profil, seçiliyken temel parametrelerin bir kısmının yerine geçen bir değer
setidir. **Profil 0 temel parametre setidir (Normal)** ve geri düşüş
profilidir; profil 1–3 onun üstüne biner. Derleme bayrağı
`AP_PLANE_PROFILES_ENABLED` (SITL'de açık, kartlarda varsayılan kapalı),
çalışma anında `PRF_ENABLE = 1` ve yeniden başlatma gerekir.

**Kurulum sırası:** önce Aşama A–E'yi temel parametrelerle (profil 0)
tamamlayın. Profilleri ondan sonra, birer birer ekleyin.

`PRFn_USE` bit maskesi profilin hangi grupları devraldığını seçer. Seçilmeyen
grup temel parametreleri kullanır; seçilen grubun **bütün** değerleri
doldurulmalıdır.

| Bit | Grup | Profil parametreleri | Yerine geçtiği |
|---|---|---|---|
| 0 | Servo çıkışları | `PRFn_S1_`…`S16_` (`CH`, `FUNC`, `MIN`, `MAX`, `TRIM`, `REV`) | `SERVOx_` |
| 1 | Rate kontrolcü ayarı | `PRFn_RLL_/PIT_/YAW_` × `P, I, D, FF, IMAX` | `RLL_RATE_`, `PTCH_RATE_`, `YAW_RATE_` |
| 2 | Rate ve expo | `PRFn_RLL_RATE, PIT_RATE, YAW_RATE, EXPO_R/P/Y` | `ACRO_*_RATE`, `FBWX_*_RATE`, `MAN_EXPO_*` |
| 3 | FBWX limitleri | `PRFn_G_MAX, G_MIN, AOA_MAX, AOA_MIN, OPTIONS, XOVER_SPD, RAD_SPD` | aynı adlı `FBWX_` |
| 4 | FBWX kazançları | `PRFn_NZ_P, NZ_I, SSA_P, AOA_P, KE_GAIN, HOLD_TC` | aynı adlı `FBWX_` |
| 5 | Mikser | `PRFn_MIX_GAIN, DSP_RUDRT` | `MIXING_GAIN`, `DSPOILR_RUD_RATE` |
| 6 | Thrust vectoring | `PRFn_TVC_GAIN` (0 = kapalı), `TVC_SPD` | `FBWX_TVC_` |

**Seçim** (öncelik sırasıyla):

1. Otomatik modlar (AUTO, RTL, LOITER, GUIDED, CIRCLE…) ve radyo failsafe'i:
   `PRF_AUTO` (varsayılan 0).
2. AUTOTUNE ve verici üzerinden ayar (`TUNE_PARAM` ≠ 0): her zaman profil 0.
3. Profil anahtarı, `RCx_OPTION = 187`: alçak = profil 0, orta = profil 1,
   yüksek = profil 2. Aynı fonksiyon GCS'den `MAV_CMD_DO_AUX_FUNCTION` ile de
   tetiklenebilir.
4. Uçuş modu anahtarı: `PRF_MODE1..6`, o konuma gelindiğinde seçilecek profil
   (−1 = değiştirme). Profil anahtarı atanmışsa bu eşleme kullanılmaz.
5. `PRF_DEFAULT`.

Profiller MANUAL, STABILIZE, TRAINING, ACRO, FBWA, FBWB, CRUISE ve FBWX
modlarında geçerlidir.

**Geçiş.** Yerde (disarm) anlıktır. Uçuşta kazanç, rate ve limitler
`PRF_BLEND_T` (varsayılan 0,5 s) boyunca harmanlanır. Servo yapılandırması ve
mikser tek adımda değişir; her çıkıştaki sıçrama ölçülür, roll/pitch/yaw
talebiyle karşılanabilen kısmı rate integratörlerine aktarılır, kalanı
`PRF_BLEND_T` boyunca söndürülür. `FBWX_OPTIONS` bitleri geçişin ortasında
değişir.

**Servo yuvaları için kurallar.** Kurala uymayan profil arming'i engeller ve
uçuşta seçilirse reddedilir (`Profile n refused: …`).

- Yalnız kontrol yüzeyi fonksiyonları atanabilir; temel ayarda motor veya gaz
  olan bir çıkış devralınamaz.
- Profil uygulandığında roll ve pitch yüzeyi kalmalıdır.
- Bir çıkış profilde bir kez kullanılır; `MIN < MAX` ve `MIN ≤ TRIM ≤ MAX`.
- Yuva, çıkışın bütün değerlerini değiştirir: temel ayarda `REVERSED = 1` olan
  bir servo için yuvada da `REVERSED = 1` yazılmalıdır.

**Farklı yüzey gücü.** Bir profil roll veya pitch gücünü değiştiriyorsa
(ör. flaplar flaperon olunca roll gücü artar), o eksenin kazançlarını aynı
oranda küçültün (`PRFn_USE` bit 1). Aksi halde profilde o eksen salınır.

**Bekleme.** Silahlıyken FBWX departure toparlaması, sağlıksız AHRS veya radyo
failsafe'i sırasında profil değişmez (`Profile n waiting`). Durum 5 s içinde
geçmezse istek düşer (`Profile n dropped`) ve profilin yeniden seçilmesi
gerekir.

> **Parametre kaydı uyarıları**
>
> - Profil değerleri temel parametrelere yalnızca bellekte yazılır. Profil
>   etkinken GCS parametre listesi **profilin** değerlerini gösterir.
> - Profil etkinken GCS'den tek bir parametre yazarsanız, yazdığınız değer
>   temel değer olur ve profil değeri yeniden uygulanır.
> - Profil etkinken parametre listesinin **tamamını** araca geri yazmayın veya
>   dosyaya kaydedip sonra yüklemeyin: profil değerleri temel değer olarak
>   kalıcı hale gelir. Parametre yedeğini profil 0'da alın.
> - Servo yapılandırmasını değiştiren bir profil etkinken `SERVO_AUTO_TRIM`
>   çalışmaz.

**Log.** `PRF` mesajı: `From`, `To`, `Rsn` (0 açılış, 1 profil anahtarı,
2 mod anahtarı, 3 otomatik mod, 4 ayar), `Ok` (1 uygulandı, 0 reddedildi,
2 bekledikten sonra düştü).

| Belirti | Düzeltme |
|---|---|
| Profil seçilince `refused: no roll surface` | Yuvalar roll yüzeyini kaldırıyor; fonksiyonları kontrol et |
| Arming: `Profile n: output is not a control surface` | Yuva motor/gaz çıkışını gösteriyor; `CH` yanlış |
| Geçişte pitch sarsıntısı | `PRF_BLEND_T` artır; profilin `TRIM` değerlerini temel ayarla karşılaştır |
| Profilde bir eksen salınıyor | Yüzey gücü arttı; o eksenin `P/I/D/FF` değerlerini küçült |
| Profilde yüzey ters çalışıyor | Yuvadaki `REVERSED` temel ayardakiyle aynı değil |
| Anahtar oynatılıyor, profil değişmiyor | Otomatik mod, AUTOTUNE veya `TUNE_PARAM` ≠ 0; ya da istek düşmüş, anahtarı geri alıp yeniden seçin |

### 1.3 `FBWX.Flg` bit tablosu

| Bit | Değer | Anlam |
|---|---|---|
| 0 | 0x0001 | HOLD_ROLL |
| 1 | 0x0002 | HOLD_PITCH |
| 2 | 0x0004 | HOLD_YAW |
| 3 | 0x0008 | YAW_RATE_CONTROL |
| 4 | 0x0010 | G_COMMAND |
| 5 | 0x0020 | G_LIMIT |
| 6 | 0x0040 | AOA_SENSOR |
| 7 | 0x0080 | SSA_SENSOR |
| 8 | 0x0100 | AIR_DATA_FAULT |
| 9 | 0x0200 | SSA_COMMAND |
| 10 | 0x0400 | KNIFE_EDGE |
| 11 | 0x0800 | AOA_LIMIT |
| 12 | 0x1000 | SPEED_PROTECTION |
| 13 | 0x2000 | DEPARTURE |
| 14 | 0x4000 | SHOW |
| 15 | 0x8000 | ALLOCATION |

---

## Bölüm 2 — Uçuş test kartları

### 2.0 Her sorti için ortak kurallar

**Kayıt:** `LOG_DISARMED = 0`, `LOG_FILE_RATEMAX = 0` (FBWX mesajı tam hızda),
log bit maskesinde ATTITUDE_FAST ve IMU açık.

**Go / No-Go (uçuş öncesi):**

- [ ] Bölüm 1.1 yer kontrolleri bu konfigürasyonda yapıldı
- [ ] Parametre dosyası kaydedildi, bu sortide değişen parametreler karta yazıldı
- [ ] Mod anahtarı: FBWX → FBWA ve FBWX → MANUAL yerde denendi
- [ ] Rüzgâr ve türbülans test noktası için uygun (ilk sortiler: sakin hava)
- [ ] Test irtifası (H_test) ve asgari irtifa (H_min) belirlendi: ______ / ______
- [ ] Pilot ve test sorumlusu abort çağrısında anlaştı

**Abort kriterleri (herhangi biri → hemen FBWA, düzelmezse MANUAL):**

- Büyüyen salınım (herhangi bir eksen)
- Komutla ters yönde tepki
- H_min altına iniş
- Beklenmeyen `departure`, `sensor fault` veya `AHRS unhealthy` mesajı
- Pilotun "kontrol bende değil" hissi

**Her test noktası sonrası:** sonuç (G/K), pilot yorumu, log zamanı.

---

### Kart 1 — Rate komutu ve tutum tutma (Aşama A)

Konfigürasyon: Aşama A tablosu. Giriş: H_test, seyir hızı, düz uçuş, FBWA'dan FBWX'e geçiş.

| # | Test noktası | Uygulama | Geçme kriteri | G/K |
|---|---|---|---|---|
| 1.1 | Moda giriş | Düz uçuşta FBWX seç | Sıçrama yok; tutum sabit | |
| 1.2 | Nötr tutma | 10 s eller serbest | Roll/pitch kayması < 5° | |
| 1.3 | Roll basamağı | ¼ çubuk, 2 s, bırak (sol/sağ) | `R` ≈ `RDes`; bırakınca açı tutulur, overshoot < 5° | |
| 1.4 | Pitch basamağı | ¼ çubuk çek/it, 1 s, bırak | `P` ≈ `PDes`; tutum tutulur | |
| 1.5 | Yarım ve tam roll çubuğu | ½, sonra tam | Rate orantılı; salınım yok | |
| 1.6 | 45° yatışta bırakma | Yatır, bırak, 5 s | Yatış açısı tutulur | |
| 1.7 | Tam aileron roll | Tam çubuk 360°, pitch/rudder nötr | Eksen düzgün; çıkışta tutum tutulur. İrtifa kaybını kaydedin | |
| 1.7b | Eksenel roll (isteğe bağlı) | `FBWX_OPTIONS` bit 3 açık, 1.7 tekrarı | `HOLD_PITCH` bayrağı roll boyunca; irtifa kaybı ve hattan sapma 1.7 ile karşılaştırılır | |
| 1.8 | Hız taraması | 1.3–1.5 yavaş ve hızlı seyirde tekrar | Her hızda benzer tepki | |
| 1.9 | Moddan çıkış | FBWA, sonra MANUAL | Sıçrama yok | |

Geçilirse: rate'leri hedefe çıkar, 1.3–1.7'yi tekrarla.

### Kart 2 — g komutu (Aşama B)

Konfigürasyon: `FBWX_XOVER_SPD = 0`, `G_MAX = 3`, `G_MIN = −1`. Giriş: geçiş hızının %120'si üstünde düz uçuş.

| # | Test noktası | Uygulama | Geçme kriteri | G/K |
|---|---|---|---|---|
| 2.1 | Nötr uçuş yolu tutma | 15 s eller serbest | İrtifa kayması küçük; `Nz` ≈ 1 | |
| 2.2 | g basamağı | ½ çubuk çek, 2 s | `Nz` → `NzD`, overshoot < 0.3 g | |
| 2.3 | Tam çekiş | Tam çubuk | `Nz` ≤ `G_MAX` + 0.3; `G_LIMIT` bayrağı | |
| 2.4 | İtiş | ½ çubuk it | `Nz` → `NzD`; `G_MIN` aşılmaz | |
| 2.5 | Düz dönüş | 45° ve 60° yatış, pitch nötr | İrtifa tutulur (dönüş kompanzasyonu) | |
| 2.6 | Sabit çubuk loop | Sabit çekişle tam loop | Yarıçap yaklaşık sabit; tepede yumuşak geçiş | |
| 2.6b | Sabit yarıçap (kullanılacaksa) | `FBWX_RAD_SPD` ayarlı, sabit çubukla loop | 2.6'ya göre daha yuvarlak; çıkış irtifası girişe yakın | |
| 2.7 | Harman bölgesi | Geçiş hızı civarında yavaşlayıp hızlanırken küçük çubuk girdileri | `W` 0↔1 yumuşak; çubuk hissinde sıçrama yok | |
| 2.8 | Düşük hız | Geçiş hızının %80'i altında | Çubuk pitch rate verir (`G_COMMAND` yok) | |

### Kart 3 — Koordinasyon, sideslip, knife-edge (Aşama C)

Konfigürasyon: `FBWX_YAW_RATE = 60`, `SSA_P = 2`, `SSA_MAX = 10`; 3.5'ten itibaren `KE_GAIN = 3`.

| # | Test noktası | Uygulama | Geçme kriteri | G/K |
|---|---|---|---|---|
| 3.1 | Koordineli dönüş | Rudder nötr, 45° yatışa gir/çık | `SSA` < 3°; top ortada | |
| 3.2 | Hızlı yatış değişimi | 45° sol ↔ 45° sağ | Ters yaw yok; `SSA` < 5° | |
| 3.3 | Sideslip basamağı | ½ rudder, 3 s | `SSA` → `SSAD`; kanatlar düz tutulur | |
| 3.4 | Tam rudder | Tam rudder, 3 s | `SSA` ≈ `SSA_MAX`; salınım yok | |
| 3.5 | Knife-edge | 90° yatış, çubuklar nötr, 5 s | `KNIFE_EDGE` bayrağı; irtifa kaybı kabul sınırında | |
| 3.6 | Yavaş roll | 4–5 s'de 360° | Uçuş yolu düz; irtifa tutulur | |
| 3.7 | Dik tırmanış | 70°+ tırmanış, rudder nötr, 3 s | Burun yana kaymaz (yaw tutumu) | |
| 3.8 | Dik dalış | 70°+ dalış, gaz rölanti | Aynı; hız `AIRSPEED_MAX` altında | |

### Kart 4 — Zarf koruması (Aşama D)

Konfigürasyon: AoA sensörü kalibre, `AOA_MAX/MIN` ölçülen stall'a göre.
**H_test bu kartta artırılmalı** (stall ve spin kurtarmaya yetecek irtifa).

| # | Test noktası | Uygulama | Geçme kriteri | G/K |
|---|---|---|---|---|
| 4.1 | AoA sensör kontrolü | Düz uçuş, yavaş çekiş | `AOA_SENSOR` bayrağı; AoA okuması makul | |
| 4.2 | Yavaş AoA yaklaşımı | Gaz kıs, yavaşça tam çek | AoA ≤ `AOA_MAX` + 2°; `AOA_LIMIT` bayrağı; stall yok | |
| 4.3 | Ani tam çekiş | Seyir hızında tam çubuk | AoA overshoot ≤ 3° | |
| 4.4 | Negatif AoA | Tam itiş | AoA ≥ `AOA_MIN` − 2° | |
| 4.5 | Limitte roll | AoA limitindeyken tam roll çubuğu | Roll rate azaltılmış; kanat düşmesi yok | |
| 4.6 | Düşük hız gaz koruması | Gaz %30, burnu kaldırıp yavaşla | Gaz kendiliğinden artar; `SPEED_PROTECTION`; hız ≈ `AIRSPEED_MIN` üstünde | |
| 4.7 | Rölantide yavaşlama | Gaz rölanti, yavaşla | Gaz **artmaz** (tasarım); AoA limiti stall'ı önler | |
| 4.8 | Aşırı hız | Sığ dalışta `AIRSPEED_MAX`'a yaklaş | Gaz kısılır, burun kalkar; hız ≤ 1.1 × `AIRSPEED_MAX` | |
| 4.9 | Show alt modu | Show kanalı açık, yavaş tam çekiş | AoA ≤ `AOA_SHOW` + 2°; `SHOW` bayrağı | |
| 4.10 | Show'dan çıkış | Yüksek AoA'da show kapat | Burun `AOA_MAX`'a yumuşak iner | |
| 4.11 | **İlk kez (gerçek departure):** departure kurtarma | Yalnızca test sorumlusu onayıyla; yüksek irtifa | `departure, recovering` → `recovered`; kurtarma irtifa kaybını kaydet | |
| 4.12 | AHRS failsafe | Uçuşta kasıtlı tetiklenmez; yalnızca yerde/benchte | 2 s sonra FBWA | |

4.11'in mantığı SITL'de doğrulanmış, gerçek departure dinamiği doğrulanmamıştır. Pilot MANUAL kurtarmaya hazır olmalı; kurtarma
mantığı beklenildiği gibi davranmazsa hemen MANUAL.

### Kart 5 — Tahsis ve thrust vectoring (Aşama E)

| # | Test noktası | Uygulama | Geçme kriteri | G/K |
|---|---|---|---|---|
| 5.1 | Elevon/V-kuyruk doyması | Düşük hızda tam roll (veya rudder) + ½ çekiş | `ALLOCATION` bayrağı; pitch rate korunur; roll azalır ama sıfır değil | |
| 5.2 | V-kuyruk: yaw kısma | Tam rudder + çekiş | Pitch korunur | |
| 5.3 | Nozzle yönü (uçuşta) | `TVC_GAIN = 0.5`, küçük pitch basamakları | Tepki artar, ters değil | |
| 5.4 | Nozzle ile rate takibi | `TVC_GAIN = 1`, Kart 1.3–1.5 tekrarı | Salınım yok | |
| 5.5 | Yüksek hız | Seyir üstünde pitch basamağı | Salınım yok; gerekirse `TVC_SPD` | |
| 5.6 | Yüksek AoA / düşük hız | Show modunda yavaş uçuş | Nozzle ile pitch otoritesi sürer | |
| 5.7 | Dik burun tutma | 80° burun yukarı, hız sıfıra, gaz hover | Burun 60° üstünde tutulur | |
| 5.8 | Yaw nozzle'ı / nozzle çifti | Küçük rudder (veya roll) girdileri, düşük hız | Doğru yönde tepki | |
| 5.9 | Moddan çıkış | FBWA | Nozzle ortalanır | |

### Kart 6 — Gösteri manevraları

Yalnızca Kart 1–5 geçildikten sonra. SITL'de F3A P23 programının 18 figürü
simüle pilotla uçurulmuştur (`FBWXF3AP23` otomatik testi); bu, kontrol
kanunlarının figürleri uçurabildiğini gösterir, gerçek uçakta geometri
kalitesini göstermez.

| # | Manevra | Not | G/K |
|---|---|---|---|
| 6.1 | Loop, Immelmann, Split-S | Sabit çubuk = sabit yarıçap | |
| 6.2 | Yavaş roll, nokta roll (4-nokta) | Tutum tutma noktaları keskinleştirir | |
| 6.3 | Knife-edge geçiş | `KE_GAIN` ile irtifa | |
| 6.4 | Humpty bump, stall turn | Dik hatlarda rudder nötr | |
| 6.5 | Yüksek AoA geçiş (show) | `AOA_SHOW` | |
| 6.6 | Hover / dik tutma (nozzle varsa) | İtki/ağırlık > 1 gerekir | |

### Kart 7 — Uçuş profilleri (Aşama F)

Yalnızca Kart 1–5 profil 0 ile geçildikten sonra. Her profil için ayrı ayrı
uygulayın. SITL'de dört otomatik testle doğrulanmıştır (`FlightProfiles`,
`FlightProfilesServos`, `FlightProfilesBlend`, `FlightProfilesSafety`); gerçek
uçakta ilk kez denenecektir.

**Yerde (pervane sökülü veya motor emniyette):**

| # | Test noktası | Uygulama | Geçme kriteri | G/K |
|---|---|---|---|---|
| 7.1 | Arming kontrolü | Bütün profiller kurulu, arm et | Profil hatası yok | |
| 7.2 | Profil seçimi | Anahtarı üç konuma al | GCS'de `Profile 0/1/2`; `PRF` logu | |
| 7.3 | Yüzey yönleri, her profilde | MANUAL'da roll, pitch, rudder çubukları | Her yüzey doğru yönde; hiçbiri ters değil | |
| 7.4 | Stabilizasyon yönleri, her profilde | FBWA'da uçağı elle yatır ve burnunu kaldır | Yüzeyler düzeltici yönde | |
| 7.5 | Servo sınırları, her profilde | Tam çubuk sapmaları | Mekanik dayanma yok | |
| 7.6 | Nötr konum farkı | Çubuklar nötrken profiller arasında geç | Yüzeylerin yer değiştirmesi beklenen kadar; not al | |
| 7.7 | Geçersiz profil | Bir profilde aileron çıkışını boş bırak, seç | `refused`; yüzeyler değişmez; sonra düzelt | |
| 7.8 | Parametre yedeği | Profil 0'da parametreleri kaydet | Yedek profil 0'da alındı | |

**Uçuşta (emniyet irtifasında, düz uçuştan başlayarak):**

| # | Test noktası | Uygulama | Geçme kriteri | G/K |
|---|---|---|---|---|
| 7.9 | İlk geçiş (**ilk kez**) | FBWA, düz uçuş, `PRF_BLEND_T = 2`; profil 0 → 1 | Sarsıntı küçük; uçak kontrol altında. Değilse hemen profil 0 | |
| 7.10 | Geri dönüş | Profil 1 → 0 | Aynı | |
| 7.11 | Profilde uçuş karakteri | Profil 1'de Kart 1.3–1.5 (rate basamakları) | Salınım yok, rate takibi iyi | |
| 7.12 | Harman süresini kısalt | `PRF_BLEND_T` 1, sonra 0,5; 7.9–7.10 tekrarı | Düz uçuşta ±0,2 g ve ±3° içinde (SITL: 0,07 g) | |
| 7.13 | FBWX'te geçiş | FBWX, düz uçuş, iki yönde | Aynı ölçüt | |
| 7.14 | Yatışta geçiş | FBWX, 60° yatış, eller serbest, iki yönde | Yatış ±3°, yük ±0,2 g | |
| 7.15 | Çekişte geçiş | FBWX, sabit çekiş sırasında | g'de belirgin basamak yok | |
| 7.16 | Rate limitleri | Her profilde tam roll çubuğu | Roll hızı profilin `RLL_RATE` değerinde | |
| 7.17 | Mod ile profil | `PRF_MODEn` kuruluysa mod anahtarını gez | Beklenen profil; profil anahtarı önceliklidir | |
| 7.18 | Otomatik mod | Profil 1'deyken RTL, sonra geri | RTL'de `PRF_AUTO`; dönüşte profil 1 | |
| 7.19 | Radyo failsafe'i | Profil 1'deyken vericiyi kapat (saha kuralları izin veriyorsa) | Failsafe modunda `PRF_AUTO`; radyo gelince profil 1 | |
| 7.20 | Diğer profiller | 7.9–7.16'yı profil 2 ve 3 için tekrarla | Aynı | |

**Durdurma kriteri:** bir geçişte uçak beklenmedik yönde hareket ederse veya
salınım başlarsa profil anahtarını alçak konuma (profil 0) alın; düzelmezse
MANUAL. O profil yerde yeniden kontrol edilmeden uçulmaz.

### Ek — JSBSim F-22 ile simülasyon

SITL'in kendi uçak modeli basit katsayılarla çalışır. Kontrol yasasını
tablo tabanlı aerodinamiği, devir alma süresi olan motoru, hız sınırlı
aktüatörü ve iniş takımı olan bir modelde de denemek için JSBSim'in F-22
modeli JSON arayüzüyle bağlanmıştır
(`libraries/SITL/examples/JSON/jsbsim_f22`, kurulum: `pip install jsbsim`).
Modelde yapılan değişiklikler ve sınırları oradaki README'de yazılıdır;
en önemlileri: modelin kendi fly-by-wire sistemi çıkarılmıştır ve pitch'te
kararsız olan uçağa pozitif statik marj verilmiştir. Yani bu, gerçek
F-22 değil, F-22 kütlesinde ve aerodinamiğinde kararlı bir uçaktır.

Testler: `JSBSimF22FBWX` ve `JSBSimF22Profiles`
(`Tools/autotest/autotest.py test.Plane.JSBSimF22FBWX`). `jsbsim` kurulu
değilse atlanırlar. Parametreler: `Tools/autotest/models/plane-jsbsim-f22.parm`.

| Ölçüm (28 t, 175–195 m/s) | Sonuç |
|---|---|
| Çubuklar ortada tırmanma hızı sapması, 10 s | 0,2 m/s |
| 50° yatışta, çubuklar ortada, 10 s | 0,4 m/s |
| Tam roll çubuğu, `FBWX_RLL_RATE = 150` | 150 °/s |
| Tam çekiş, `FBWX_G_MAX = 3,5` | tepe 3,91 g, tutulan 3,70 g |
| Tam çekişle loop, `FBWX_AOA_MAX = 15` | en çok 14,5° (hız 0,6 × `AIRSPEED_MIN` üstündeyken) |
| Profil geçişi, düz uçuş, `PRF_BLEND_T = 0,5` | 0,01–0,02 g |
| Aynı geçiş, `PRF_BLEND_T = 0` | 1,05–1,25 g |
| Roll hızı: temel 90 °/s, profil 180 °/s | 86 ve 173 °/s |

Bu modelden çıkan ayar dersleri:

* **`FBWX_NZ_P` ve `FBWX_NZ_I` hızlı uçakta düşürülmelidir.** 1 g'lik
  hata için gereken pitch hızı g/V'dir: 20 m/s'de 28 °/s, 190 m/s'de 3 °/s.
  Varsayılan 10 ve 20 ile jet, 3,5 g sınırını 4,03 g'ye kadar aştı;
  2,5 ve 5 ile tepe 3,91 g oldu. Jet için başka değer denenmedi, bir
  formül doğrulanmadı.
* **Düşük hız koruması yalnızca gaz ekler.** Gaz çubuğu tam kapalıyken
  devreye girmez (iniş için). Tam çekiş dikeye kadar tutulursa ve itki
  ağırlıktan azsa uçak `AIRSPEED_MIN`'in yarısının altına düşer; orada
  hücum açısı sınırı da kalkar. Jette gaz kapalı tam çekişte hız 14 m/s'ye,
  hücum açısı 43°'ye gitti. İtkisi ağırlığından az uçakta dikey manevrada
  bu korumaya güvenmeyin.
* Analog hava hızı sensörü simülasyonu yaklaşık 80 m/s'de doyar; hızlı
  uçak için `ARSPD_TYPE = 100` kullanılır.

### Sorti kayıt formu

| Alan | Değer |
|---|---|
| Tarih / saha | |
| Uçak / ağırlık / CG | |
| Firmware commit | |
| Kart no | |
| Değişen parametreler | |
| Rüzgâr / sıcaklık | |
| H_test / H_min | |
| Log dosyası | |
| Geçen / kalan noktalar | |
| Abort oldu mu, neden | |
| Sonraki sorti için parametre değişikliği | |

---

## Ek — SITL'de çalıştırma

FBWX'i ve uçuş profillerini bilgisayarda denemek için gerekenlerin hepsi bu
depodadır: kod, bu belge ve hazır bir parametre dosyası
(`Tools/autotest/default_params/plane-fbwx.parm`).

Derleme ve çalıştırma (Linux ya da Windows'ta WSL):

```
git clone --recurse-submodules -b fbwx-mode https://github.com/acanak/ardupilot
cd ardupilot
Tools/environment_install/install-prereqs-ubuntu.sh -y    # yalnızca ilk kurulumda
./waf configure --board sitl
./waf plane
build/sitl/bin/arduplane --model plane --speedup 1 \
    --home -35.363261,149.165230,584,353 \
    --defaults Tools/autotest/models/plane.parm,Tools/autotest/default_params/plane-fbwx.parm
```

Yer istasyonu TCP ile `127.0.0.1:5760` adresine bağlanır. Kayıtlı ayarları
silip dosyadaki değerlere dönmek için komuta `-w` eklenir.

`plane-fbwx.parm` şunları kurar:

- Mod anahtarı (RC8): 1 FBWX, 2 FBWA, 3 RTL, 4 LOITER, 5 STABILIZE, 6 MANUAL.
- FBWX parametreleri varsayılan başlangıç değerlerinde.
- Uçuş profilleri açık; RC7 üç konumlu profil anahtarı (`RC7_OPTION = 187`):
  alt konum Normal, orta konum profil 1, üst konum profil 2.
- Profil 1 (canlı): roll 300°/s, pitch 180°/s, +6/−3 g, AoA +15°/−10°.
- Profil 2 (sakin): roll 90°/s, pitch 60°/s, +2,5/−1 g, AoA +10°/−6°.

Dosya Mission Planner'ın parametre listesinden "dosyadan yükle" ile de
yüklenebilir. Değerler yalnızca SITL uçak modelinde denenmiştir; gerçek bir
uçak için başlangıç noktası değildir.
