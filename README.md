# GTM Design MPC Projesi

Bu proje, NASA GTM T2 benzetim modeli (`gtm_design.slx`) uzerine eklenmis
gain-scheduled, boyuna/enine ayrik MPC kontrol katmanidir. Amac; ucagi uc
trim bolgesinde kapali cevrimde tutmak, hiz/irtifa/banka komutlarini
takip etmek ve nonlinear Simulink modeli uzerinde kalite kapilarindan
gecebilen bir kontrol altyapisi saglamaktir.

Bu README projeyi sifirdan devralacak kisi icin yazildi. Kod ve model
yapisi Simulink uzerinden incelendi; MATLAB R2025a / Simulink R2025a
oturumu ile nonlinear step senaryolari, offline MPC takip analizi ve
kalite audit'i kosturuldu. Sayisal kabul icin alttaki MATLAB komutlari
tekrar calistirilabilir.

## Kisa Ozet

- Ana model: `gtm_design.slx`
- Ucak modeli: `GTM_T2`, 6-DOF nonlinear Simulink modeli
- Kontrol mimarisi: ayrik boyuna MPC + ayrik enine MPC
- Schedule noktalar: 75, 95, 120 kt EAS
- Nominal/base trim: 95 kt bolgesi (`base_idx = 2`)
- MPC ornekleme zamani: `Ts_mpc = 0.05 s`
- Scheduler: olculen EAS yerine hiz komutuna dayali, stateless secim
- Boyuna kontrol: elevator + simetrik throttle
- Enine kontrol: aileron + rudder
- Dogrulama: trim-hold, offline MPC step cevaplari, nonlinear step-case
  matrisi ve MIL-F-8785C referans raporu

## Hizli Baslangic

MATLAB calisma klasorunu proje kokune alin:

```matlab
cd('/Users/tft/Desktop/BİTİRME KAYNAK/gtm_design_MPC')
setup
```

Codex/Simulink MCP ile calisiliyorsa MATLAB oturumu her acilista
paylasilmalidir:

```matlab
run('start_simulink_mcp_session.m')
```

Bu script proje klasorune gecer, Simulink Agentic Toolkit yolunu ekler ve
`satk_initialize` ile mevcut MATLAB oturumunu MCP server'a gorunur hale
getirir. MCP canli degilse ilk kontrol edilecek yer budur.

Hazir MPC verisiyle modeli calistirmaya hazirlamak:

```matlab
setup
gtm_mpc_prepare_model('gtm_design', 'mpc_data.mat');
```

Tek bir nonlinear senaryo kosmak:

```matlab
result = gtm_mpc_run_step_case(2, struct('altitude_ft', 50), 40, 5);
result.metrics
```

Trim tutma kontrolu:

```matlab
result = gtm_mpc_trim_hold_check(2, 40);
```

Kalite kapisini kosmak:

```matlab
report = gtm_mpc_quality_audit("gate");
report.summary
```

Unit/regresyon testleri:

```matlab
runtests('test_gtm_mpc_regression.m')
runtests('test_gtm_mpc_quality_gate.m')
```

MPC tasarimini bastan uretmek:

```matlab
setup
mpc_design_gtm
```

`mpc_design_gtm` basarili olursa `mpc_data.mat` yeniden kaydedilir ve
Simulink modeli guncel MPC blok ayarlariyla hazirlanir.

## Gereken Ortam

Proje MATLAB/Simulink odaklidir. Asgari olarak sunlar gerekir:

- MATLAB
- Simulink
- Control System Toolbox
- Model Predictive Control Toolbox
- Stateflow
- Simulink Test veya MATLAB Unit Test altyapisi
- MIL/Flying qualities yardimci fonksiyonlari icin ilgili MathWorks toolbox
  kurulumu (`computeLongitudinalFlyingQualities`,
  `computeLateralDirectionalFlyingQualities`)

`obj/` klasorunde Windows, Linux ve Intel macOS icin bazi MEX S-function
dosyalari bulunur. Apple Silicon MATLAB veya farkli bir platformda MEX
uyumlulugu sorun cikarirsa ilgili S-function'larin yeniden derlenmesi
gerekebilir.

## Sistem Akisi

```mermaid
flowchart LR
    A["GTM_T2 nonlinear plant"] --> B["Feedback / Sensors bus"]
    B --> C["Input Generator / Subsystem1"]
    C --> D["Sensor adapter: y_abs - TD(idx)"]
    C --> E["Reference adapter: r_abs - TD(idx)"]
    E --> F["Command-based scheduler"]
    F --> G["MPC_LON / MPC_LAT switch idx"]
    D --> G
    E --> G
    G --> H["MPC delta controls"]
    F --> I["Trim command lookup"]
    H --> J["delta + TD(idx).trim - TD(base_idx).trim"]
    J --> K["Control command bus"]
    K --> A
```

Kontrol mantigi su invariant uzerine kuruludur:

- Olcum MPC koordinati: `y_mpc = y_abs - y_trim(idx)`
- Referans MPC koordinati: `r_mpc = r_abs - y_trim(idx)`
- Komut cikisi: `u_cmd = u_mpc_delta + u_trim(idx) - u_trim(base_idx)`
- Ayni `idx`; MPC blok secimi, olcum trim cikarma, referans trim cikarma,
  komut trim ekleme ve irtifa rate selector taraflarinin hepsinde ayni
  anda kullanilir.

Bu invariant bozulursa scheduler gecislerinde trim ofseti hatasi olusur.
Ozellikle hiz komutlari icin sabit bir `+10 kt` perturbasyonunu her trim
bolgesinde ayni sekilde kullanmak yanlistir; aktif trim degistiginde
referans perturbasyonu da aktif `TD(idx).tas` etrafinda yeniden
hesaplanmalidir.

## Ana Simulink Modeli

`gtm_design.slx` kok seviyesinde su ana bloklardan olusur:

- `Input Generator`: kontrol komut bus'ini ve ruzgar girdisini uretir.
- `GTM_T2`: nonlinear ucak modeli, komut ve ruzgar girdilerini alir.
- `SelectOutputs` / `NamedStore1`: simulasyon cikislarini `logsout` /
  `SimOut` icin formatlar.
- `Trimming Input` ve `Linearizing Input`: trim ve linearizasyon modlari
  icin model girisleri.

`Input Generator/Subsystem1` bu projenin MPC entegrasyon bolgesidir.
Bu alt sistemin cikislari ana `Input Generator` icinde komut bus'ina
dagitilir:

| Subsystem1 cikisi | Anlam |
| --- | --- |
| `thrt_cmd` | Sol/sag throttle komutu |
| `elev_cmd` | Elevator komutu |
| `aile_cmd` | Aileron komutu |
| `rudder_cmd` | Rudder komutu |
| `r_vec` | Eski/yardimci referans vektoru, ust seviyede terminate edilir |

### Subsystem1 Icindeki Ana Bloklar

- `Sensors`: feedback bus'tan sensorleri secer, trim cikarir ve MPC
  olcum vektorlerini olusturur.
- `References_lon`: boyuna referans step bloklari, hiz/irtifa command
  shaping ve trim cikarma.
- `References_lat`: enine referans step bloklari ve banka acisi rate
  limiter.
- `scheduler`: MATLAB Function/Stateflow chart; hiz komutuna gore aktif
  MPC indeksini secer.
- `1-D Lookup`: aktif `idx` icin `TD` trim degerlerini cikarir.
- `MPC_LON_Block`: `mpclib/Multiple MPC Controllers`, `MPC_LON`
  degiskenini kullanir.
- `MPC_LAT_Block`: `mpclib/Multiple MPC Controllers`, `MPC_LAT`
  degiskenini kullanir.
- `Subsystem`: aktif trim komutlari ile base trim komutlari arasindaki
  ofseti hesaplar.
- `Demux1`, `Demux2`: MPC cikislarini elevator/throttle ve aileron/rudder
  kanallarina ayirir; `lon_mv(*)` ve `lat_mv(*)` olarak loglanir.

### Sensor Vektorleri

`Sensors` blogu feedback bus'tan su sinyalleri alir:

- `AirData.KTAS`
- `AirData.alpha_deg`
- `MAG3.q_deg`
- `MIDG.theta_deg`
- `AirData.altitude_ft`
- `AirData.beta_deg`
- `MAG3.p_deg`
- `MAG3.r_deg`
- `MIDG.phi_deg`

Boyuna MPC olcum vektoru:

```text
y_lon = [
  (KTAS - TD(idx).tas) * 1.6878,
  (alpha_deg - TD(idx).alpha_trim) * pi/180,
  (q_deg - TD(idx).q_trim) * pi/180,
  (theta_deg - TD(idx).theta_trim) * pi/180,
  altitude_ft - TD(idx).altitude
]
```

Enine MPC olcum vektoru:

```text
y_lat = [
  beta_deg * pi/180,
  p_deg * pi/180,
  r_deg * pi/180,
  phi_deg * pi/180
]
```

Mevcut uc trim noktasi level-flight oldugu icin lateral trim degerleri
sifir kabul edilir. Bu nedenle Simulink tarafinda enine olcumler dogrudan
rad/rad/s birimine cevrilir. `gtm_mpc_adapter.m` daha genel kullanim icin
`beta_trim`, `p_trim`, `r_trim` ve `phi_trim` cikarma mantigini da
destekler.

`gtm_mpc_adapter.m` ayni koordinat donusumunu MATLAB tarafinda
belgeler ve test/analiz icin tekrar kullanilabilir hale getirir.

### Referans Vektorleri

Boyuna MPC referansi:

```text
r_lon = [
  (KTAS_ref - TD(idx).tas) * 1.6878,
  (alpha_ref - TD(idx).alpha_trim) * pi/180,
  (q_ref - TD(idx).q_trim) * pi/180,
  (theta_ref - TD(idx).theta_trim) * pi/180,
  altitude_ref - TD(idx).altitude
]
```

`References_lon` icinde:

- `r_tas`, `r_alpha`, `r_q`, `r_theta` ve `r_alt` Step bloklari
  sayisal literal kullanmaz; `gtm_mpc_ref_*` workspace degiskenlerini
  kullanir.
- Bu degiskenler `gtm_mpc_reference_variables.m` ile uretilir ve
  `setup`/`gtm_mpc_prepare_model` tarafindan base workspace'e yuklenir.
- `r_tas` once `SpeedRateLimiter`'dan gecer.
- `SpeedRateLimiter` cikisi hem `tas_cmd_abs` olarak scheduler'a gider
  hem de aktif trimden cikarilip MPC hiz referansina donusur.
- `r_alt` uc farkli `RateLimiter`'dan gecer:
  - 75 kt bolgesi: `altitude_slew_schedule_ftps(1)`
  - 95 kt bolgesi: `altitude_slew_schedule_ftps(2)`
  - 120 kt bolgesi: `altitude_slew_schedule_ftps(3)`
- `AltitudeRateSelector`, aktif `idx` ile dogru irtifa slew limitli
  referansi secer.

Enine MPC referansi:

```text
r_lat = [beta_ref, p_ref, r_ref, phi_ref]
```

Bu vektor rad/rad/s birimindedir. `r_phi`, `PhiRateLimiter` ile
sinirlanir. `References_lat` Step bloklari da `gtm_mpc_ref_*`
degiskenlerini kullanir. Varsayilan banka slew rate `phi_slew_rate_dps`
degiskeninden gelir ve blokta `phi_slew_rate_dps*pi/180` olarak
degerlendirilir.

### Scheduler

Aktif kontrolcu secimi `gtm_mpc_scheduler_command.m` ile yapilir.
Bu scheduler olculen EAS yerine mutlak hiz komutunu kullanir:

```matlab
thresholds_kts = [80, 116];

if ktas_cmd_abs < 80
    idx = 1;
elseif ktas_cmd_abs < 116
    idx = 2;
else
    idx = 3;
end
```

Bunun nedeni, olculen hizla scheduling yapildiginda su ek hybrid geri
besleme dongusunun olusmasidir:

```text
kontrol -> airspeed -> scheduler -> kontrolcu/trim koordinatlari
```

Boundary civarinda bu dongu chatter veya limit-cycle uretebilir.
Komut tabanli scheduler daha deterministik ve test edilebilir davranir.
`gtm_mpc_scheduler_measured.m` ve `gtm_mpc_scheduler_hysteresis.m`
karsilastirma/deney amaciyla tutulmustur; aktif modelde
`gtm_mpc_scheduler_command` kullanilmalidir.

Guncel optimizasyon notu: 95 kt trimden `+20 kt` hiz komutu
115.7 kt hedef urettigi icin eski 115 kt ust esigi komutu erken idx=3
ailesine geciriyor ve TAS limit-cycle olusturuyordu. Ust esik 116 kt
yapilarak bu komut idx=2'de tutuldu; 200 s nonlinear testte TAS tail
salinimi yaklasik 0.06 kt p-p seviyesine indi. Daha yuksek hiz ailesine
gecislerde bumpless/blended scheduling hala gelistirme adayi olarak
izlenmelidir; 117 kt idx=3 gecisinde kisa gate gecse de uzun ufukta tail
salinimi gorulebilir.

Not: `.slx` dosyasindaki Stateflow chart kaydi eski sample-time
ayarlarini icerebilir. `setup` ve `gtm_mpc_prepare_model`, chart script'ini
ve blok ayarlarini her MATLAB oturumunda normalize eder. Bu yuzden modeli
dogrudan acip `setup` calistirmadan compile etmekten kacinin.

## MPC Tasarimi

MPC nesneleri `mpc_design_gtm.m` ile uretilir.

Akis:

1. `gtm_mpc_control_calibration()` merkezi kalibrasyonu okur.
2. EAS trim noktalari: `[75, 95, 120]`, `gamma = 0`.
3. Her nokta icin `init_design('GTM_T2')` ile temiz model workspace kurulur.
4. `trimgtm(struct('eas', eas, 'gamma', 0), 'elev', 0)` ile trim bulunur.
5. `linmodel(MWS, 1)` ile V/alpha/beta koordinatlarinda lineer model
   cikarilir.
6. Boyuna bitki:
   - Cikislar: `[tas, alpha, q, theta, Alt]`
   - Girdiler: `[elevator, symmetric throttle]`
   - Sol/sag throttle kanallari tek simetrik throttle kanalinda toplanir.
7. Enine bitki:
   - Cikislar: `[beta, p, r, phi]`
   - Girdiler: `[aileron, rudder]`
8. `minreal` ile gereksiz durumlar ayiklanir.
9. Bitkiler `Ts = 0.05 s` ile ayriklastirilir.
10. `MPC_LON` ve `MPC_LAT` cell array'leri olusturulur.
11. `mpc_data.mat` kaydedilir.
12. `gtm_mpc_prepare_model` ile model ve base workspace guncellenir.

Boyuna MPC ayarlari:

| Parametre | Deger |
| --- | --- |
| `Ts` | `0.05 s` |
| `Np_lon` | `[300, 200, 240]` |
| `Nc_lon` | `[20, 20, 15]` |
| OV scale | `[5 kt, 1 deg, 5 deg, 1 deg, 25 ft]` uygun birimlere cevrilmis |
| MV scale | `[5 deg elevator, 10 % throttle]` |

Boyuna kisitlar:

| Kanal | Limit | Rate limit |
| --- | --- | --- |
| Elevator | `[-30, +30] deg` mutlak limite gore trim-relative | `+-20 deg/s` |
| Throttle | `[0, 100] %` mutlak limite gore trim-relative | `+-30 %/s` |

Enine MPC ayarlari:

| Parametre | Deger |
| --- | --- |
| `Np_lat` | `100` |
| `Nc_lat` | `15` |
| OV scale | `[1 deg beta, 10 deg/s p, 10 deg/s r, 5 deg phi]` |
| MV scale | `[5 deg aileron, 5 deg rudder]` |

Enine kisitlar:

| Kanal | Limit | Rate limit |
| --- | --- | --- |
| Aileron | `[-20, +20] deg` mutlak limite gore trim-relative | `+-15 deg/s` |
| Rudder | `[-30, +30] deg` mutlak limite gore trim-relative | `+-15 deg/s` |

## Merkezi Kalibrasyon

`gtm_mpc_control_calibration.m` tek kaynak dosyadir. Buradaki degerler
tasarim script'i, Simulink model hazirlama fonksiyonlari ve testler
tarafindan ortak kullanilir.

Mevcut kalibrasyon:

```matlab
eas_schedule_kts = [75, 95, 120];
scheduler_thresholds_kts = [80, 116];
altitude_slew_schedule_ftps = [4.1, 5.0, 5.45];
speed_slew_rate_ktsps = 1.0;
phi_slew_rate_dps = 10.0;
```

MPC agirliklari da ayni dosyadadir:

- `longitudinal_mpc.output_weights`
- `longitudinal_mpc.mv_weights`
- `longitudinal_mpc.mv_rate_weights`
- `lateral_mpc.output_weights`
- `lateral_mpc.mv_weights`
- `lateral_mpc.mv_rate_weights`

Bir kalibrasyon degisikliginden sonra onerilen islem:

```matlab
setup
mpc_design_gtm
runtests('test_gtm_mpc_regression.m')
report = gtm_mpc_quality_audit("gate");
```

## `mpc_data.mat` Icerigi

`mpc_data.mat` calisan modelin ana veri dosyasidir.

Beklenen degiskenler:

| Degisken | Amac |
| --- | --- |
| `MPC_LON` | Uc schedule noktasina ait boyuna MPC nesneleri |
| `MPC_LAT` | Uc schedule noktasina ait enine MPC nesneleri |
| `TD` | Trim tablosu, lineer modeller ve trim komutlari |
| `Ts_mpc` | MPC ornekleme zamani |
| `eas_sched` | Schedule EAS noktalarinin listesi |
| `base_idx` | Model workspace'in yuklendigi base trim indeksi |
| `altitude_slew_schedule_ftps` | Schedule-aware irtifa command shaping |
| `speed_slew_rate_ktsps` | Global KTAS command shaping |
| `phi_slew_rate_dps` | Banka acisi command shaping |
| `calibration` | Tasarimda kullanilan merkezi kalibrasyon snapshot'i |

`TD(k)` alanlari:

- `sys_lon`, `sys_lat`: trim noktasindaki lineer bitkiler
- `eas`, `tas`: trim hizlari
- `alpha_trim`, `beta_trim`, `theta_trim`, `phi_trim`
- `p_trim`, `q_trim`, `r_trim`
- `altitude`
- `elevator`, `aileron`, `rudder`, `throttle`
- `MWS`: o trim noktasinin model workspace yapisi

## Setup ve Model Hazirlama

`setup.m` projenin oturum baslatma script'idir:

1. `config/`, `mfiles/`, `obj/`, `libs/` path'e eklenir.
2. Acik `gtm_design` modeli varsa temizce kapatilir.
3. `gtm_mpc_prepare_model('gtm_design', 'mpc_data.mat')` cagrilir.
4. `mpc_data.mat` yoksa MPC alt sistemi gecici olarak comment edilir.
5. Nominal `GTM_T2` model workspace'i kurulur.
6. 95 kt, `gamma = 0` trim bulunur ve model workspace'e eklenir.

`gtm_mpc_prepare_model.m` su kritik isleri yapar:

- `mpc_data.mat` dosyasini okur.
- `MPC_LON`, `MPC_LAT`, `TD`, `eas_sched`, `base_idx`, `Ts_mpc`
  degiskenlerini base workspace'e atar.
- `mmpc_ts = Ts_mpc` degiskenini olusturur.
- Command shaping kalibrasyonlarini base workspace'e atar.
- Referans Step/Gain/Rate Limiter bloklarinin sayisal literal yerine
  workspace degiskenlerini kullanmasini garanti eder.
- Multiple MPC Controller bloklarinda `x0s = {[],[],[]}` ayarini yapar.
- Scheduler chart'ini `gtm_mpc_scheduler_command` kullanan stateless
  yapiya ceker.
- `gtm_mpc_upgrade_model` ile model yapisini guncel tutar.
- Varsayilan referans degiskenlerini aktif base trimde hold edecek
  sekilde kurar.

## Dogrulama ve Kalite Kapilari

### Lokal MPC Dogrulama

`gtm_mpc_local_validation.m`, nonlinear plant olmadan MPC nesnesinin
cevabini test eder. Eger burada theta/altitude/hiz hareket etmiyorsa
sorun MPC formulasyonundadir. Burada hareket var ama nonlinear modelde yoksa
sorun Simulink adapter, port sirasi veya trim-ofset mimarisindedir.

```matlab
results = gtm_mpc_local_validation('mpc_data.mat', 2);
```

Boyuna step takip analizi icin:

```matlab
report = gtm_mpc_longitudinal_step_tracking_analysis(2, true);
```

Bu analiz `MPC_LON` nesnesi uzerinde TAS, alpha, q ve altitude referans
kanallarini ayri ayri surer; final takip hatasi, yerlesme zamani ve
elevator/throttle tepe degerlerini raporlar.

Guncel nominal bulgu: TAS ve altitude kanallari takip edilen komut olarak
davranir. Alpha ve q kanallari MPC maliyetinde izlenen/cezalandirilan
durumlardir; tek baslarina step komutu verildiginde bagimsiz steady-state
takip kanali gibi davranmazlar. Bu nedenle offline raporda alpha/q
`tracks_reference = false` diagnostik senaryo olarak isaretlenir.

### Trim-Hold

`gtm_mpc_trim_hold_check.m`, tum referanslar trim degerindeyken nonlinear
kapali cevrimin trimde sakin kalip kalmadigini olcer.

Kontrol edilen metriklerden bazilari:

- `peak_ktas_dev_kts`
- `peak_alpha_dev_deg`
- `peak_theta_dev_deg`
- `peak_altitude_dev_ft`
- final hiz/alpha/theta/irtifa hatalari
- tail p2p lateral sessizlik metrikleri
- `lat_mv(1)`, `lat_mv(2)` salinimlari

### Step-Case

`gtm_mpc_run_step_case.m`, tek bir nonlinear senaryoyu kosar ve ortak
metrik fonksiyonu `gtm_mpc_step_case_metrics.m` ile raporlar.

Ornekler:

```matlab
gtm_mpc_run_step_case(2, struct('altitude_ft', 50), 40, 5)
gtm_mpc_run_step_case(2, struct('tas_kts', 10), 40, 5)
gtm_mpc_run_step_case(2, struct('phi_deg', 15), 25, 5)
gtm_mpc_run_step_case(3, struct('altitude_ft', 50), 40, 5)
```

### Kalite Audit'i

`gtm_mpc_quality_audit(profile, mpcDataFile)` uc parcayi birlestirir:

1. Nonlinear kapali cevrim scenario matrix
2. Scheduled trim plantleri uzerinde MIL-F-8785C modal referans raporu
3. Augmented controller icin closed-loop Level-1 proxy gate

`gate` profili zorunlu release senaryolarini kosar. `full` profili buna
ek olarak turbulence ve ek edge senaryolari ekler.

Zorunlu gate senaryolari:

| Senaryo | Trim indeksleri | Komut |
| --- | --- | --- |
| `altitude_plus_50` | 1, 2, 3 | `+50 ft` |
| `altitude_minus_50` | 1, 2, 3 | `-50 ft` |
| `tas_plus_10` | 2 | `+10 kt` |
| `tas_plus_20` | 2 | `+20 kt`, scheduler-boundary stress |
| `tas_minus_10` | 2 | `-10 kt` |
| `phi_plus_15` | 2 | `+15 deg` |
| `phi_minus_15` | 2 | `-15 deg` |
| `combo_altitude_phi` | 2 | `+50 ft`, `+15 deg phi` |
| `combo_altitude_tas` | 2 | `+50 ft`, `+10 kt` |
| `scheduler_low_retention` | 2 | 84 kt mutlak hiz komutu, idx 2 beklenir |
| `scheduler_high_boundary` | 2 | 117 kt mutlak hiz komutu, idx 3 beklenir |

Basarili release icin:

```matlab
report.summary.nonlinear_required_passed == true
report.summary.failed_required_case_count == 0
report.summary.controller_level1_complete == true
```

## MATLAB Testleri

`test_gtm_mpc_regression.m` su alanlari denetler:

- Scheduler chart script'i ve sample-time guvenligi
- Merkezi kalibrasyon threshold tutarliligi
- Schedule-aware irtifa shaping mimarisi
- Speed/Phi rate limiter bloklari
- MPC MV signal logging isimleri
- Offline nominal altitude tracking
- Offline TAS/alpha/q/altitude takip diagnostigi
- Nonlinear nominal trim-hold
- Nonlinear high-speed altitude step
- Nonlinear nominal bank-angle step

`test_gtm_mpc_quality_gate.m`:

- `gtm_mpc_quality_audit("gate")` sonucunun zorunlu senaryolarda
  pass oldugunu denetler.
- MIL raporunun uc trim noktasi icerdigini ve temel mod alanlarini
  urettigini denetler.

Not: `test_gtm_mpc_quality_gate.m`, audit'i iki farkli test icinde
cagirdigi icin uzun surebilir.

## Dosya Rehberi

### Proje Koku

| Dosya | Amac |
| --- | --- |
| `setup.m` | MATLAB path, model hazirligi ve nominal trim yukleme |
| `gtm_design.slx` | Ana Simulink modeli |
| `gtm_design.slx.r2019b` | Eski MATLAB surumu icin model kopyasi |
| `mpc_design_gtm.m` | MPC tasarimini trim/linearizasyon ile bastan uretir |
| `mpc_data.mat` | Uretilmis scheduled MPC verisi |
| `gtm_mpc_control_calibration.m` | Schedule, slew ve agirlik kalibrasyonlarinin tek kaynagi |
| `gtm_mpc_prepare_model.m` | MPC verisini base workspace'e yukler, bloklari normalize eder |
| `gtm_mpc_upgrade_model.m` | Simulink MPC entegrasyon bloklarini yapisal olarak gunceller |
| `gtm_mpc_reference_variables.m` | Step bloklari icin trim-tabanli referans degiskenlerini uretir |
| `gtm_mpc_adapter.m` | Mutlak sensor/referans sinyallerini MPC perturbasyon koordinatina cevirir |
| `gtm_mpc_command_adapter.m` | MPC delta cikislarini base-trim-relative komutlara cevirir |
| `gtm_mpc_scheduler_command.m` | Aktif, komut-tabanli scheduler |
| `gtm_mpc_scheduler_measured.m` | Olculen hiz tabanli alternatif scheduler |
| `gtm_mpc_scheduler_hysteresis.m` | Hysteresis/dwell iceren deneysel scheduler |
| `gtm_mpc_quality_requirements.m` | Gate/full scenario tanimlari ve metrik esikleri |
| `gtm_mpc_quality_audit.m` | Ana nonlinear kalite ve MIL audit'i |
| `gtm_mpc_run_step_case.m` | Tek senaryo nonlinear kosucu |
| `gtm_mpc_step_case_metrics.m` | Ortak metrik hesaplayici |
| `gtm_mpc_longitudinal_step_tracking_analysis.m` | TAS/alpha/q/altitude offline takip analizi |
| `gtm_mpc_trim_hold_check.m` | Nonlinear trim-hold kontrolu |
| `gtm_mpc_local_validation.m` | Offline MPC nesnesi validasyonu |
| `gtm_mpc_nonlinear_validation.m` | Eski/fokus nonlinear validation yardimcisi |
| `gtm_mpc_audit.m` | Tasarim tutarliligi ve trim/ref invariant raporu |
| `test_gtm_mpc_regression.m` | Regresyon testleri |
| `test_gtm_mpc_quality_gate.m` | Release gate testleri |
| `tmp_speed_slew_sweep.m` | Speed slew kalibrasyonu icin gecici sweep script'i |
| `Linearization.m` | Eski grid linearizasyon uretimi |
| `LinearModels.mat` | Eski linearizasyon grid verisi |
| `Compare_*.m`, `XX_example*.m` | NASA GTM ornekleri ve karsilastirma script'leri |
| `rga.m` | Relative Gain Array yardimcisi |

### `mfiles/`

| Dosya | Amac |
| --- | --- |
| `init_design.m` | GTM_T2 model workspace yapisini olusturur |
| `trimgtm.m` | Nonlinear model trim optimizasyonu |
| `linmodel.m` | Trim noktasindan lineer state-space model cikarir |
| `loadmws.m` | Model workspace'i bir struct ile tamamen degistirir |
| `appendmws.m` | Model workspace'e alan ekler/gunceller |
| `grabmws.m` | Mevcut model workspace'i struct olarak alir |
| `clearmws.m` | Model workspace'i temizler |
| `seteomic.m` | EOM initial condition alanlarini ayarlar |
| `euler321.m` | 3-2-1 Euler DCM yardimcisi |
| `CreateSimOut.m` | `logsout` dataset'ini struct'a donusturur |

### `config/`

| Dosya | Amac |
| --- | --- |
| `AC_baseparams_T2.m` | GTM T2 kutle, geometri, motor ve temel parametreler |
| `AC_calcparams_T2.m` | Ek hesapli ucak/sensor parametreleri |
| `Cal_params_T2.m` | Kalibrasyon ve uplink/downlink donusumleri |
| `DamageModels_T2.m` | Hasar senaryolari: yuzey kaybi, mass/CG/inertia farklari |
| `NoiseParams_T2.m` | Sensor noise/bias/scale parametreleri |
| `init_turbulence.m` | Dryden turbulence gainleri ve switch ayarlari |
| `T2_polynomial_aerodatabase.mat` | Aerodinamik veri tabani |
| `GTMtiny.png` | Model mask gorseli |

### Diger Klasorler

| Klasor | Amac |
| --- | --- |
| `docs/` | NASA/GTMSim referans dokumanlari ve tablolar |
| `libs/` | Kullanici kutuphane modeli |
| `obj/` | Platforma bagli MEX/S-function dosyalari |
| `utils/Xlink/` | X-Plane baglanti plugin ve yardimci dosyalari |
| `slprj/`, `gtm_design.slxc` | Simulink cache/build artefaktlari |

`slprj/`, `.slxc`, `.autosave`, `tmp_*` ve benzeri artefaktlar kaynak
tasarimin ana referansi degildir. Degisiklik yaparken asil kaynak olarak
`.m`, `.slx`, `.mat` tasarim verisi ve bu README'yi dikkate alin.

## Sik Yapilan Degisiklikler

### MPC Agirliklarini Degistirmek

1. `gtm_mpc_control_calibration.m` icindeki ilgili weight matrisini
   degistirin.
2. Gerekirse `mpc_design_gtm.m` icindeki horizon/scale/kisitlari guncelleyin.
3. `setup`, sonra `mpc_design_gtm` calistirin.
4. `gtm_mpc_audit`, `test_gtm_mpc_regression` ve `gtm_mpc_quality_audit`
   ile kontrol edin.

### Scheduler Esiklerini Degistirmek

1. `gtm_mpc_control_calibration.m` icinde
   `scheduler_thresholds_kts` alanini degistirin.
2. `gtm_mpc_scheduler_command.m` thresholdlari bu fonksiyondan okudugu
   icin ayrica degistirmeyin.
3. Boundary senaryolarini tekrar kosun:

```matlab
report = gtm_mpc_quality_audit("gate");
```

### Yeni Schedule Noktasi Eklemek

Mevcut mimari uc schedule noktasina gore kuruludur. Sadece
`eas_schedule_kts` listesine nokta eklemek yetmez.

Degismesi gereken alanlar:

- `mpc_design_gtm.m` horizon/weight boyutlari
- `mpc_data.mat` icerigi
- Simulink lookup tablolarinin `[1,2,3]` breakpoint yapisi
- Multiple MPC block `x0s` boyutu
- `gtm_mpc_prepare_model` ve default schedule validation mantigi
- Altitude slew selector blok sayisi
- Testlerdeki uc nokta varsayimlari

Bu is orta buyuklukte yapisal bir refaktordur.

### Hasar Senaryolari

Hasar modelleri `config/DamageModels_T2.m` icinde tanimlidir.
Mevcut kalite kapisi nominal ucak icindir. Hasar kampanyasi icin once:

```matlab
report = gtm_mpc_quality_audit("gate");
assert(report.summary.ready_for_damage_campaign)
```

Sonra ilgili `MWS.DamageCase` ve `MWS.DamageOnsetTime` alanlariyla
senaryo kosulabilir. `XX_example6.m` hasar modeli orneklerine bakilabilir.

## Kontrol Mantigi Teyidi

Statik incelemede su noktalar tutarli gorunuyor:

- `mpc_design_gtm.m`, `mpc_data.mat` icin gerekli tum ana alanlari
  uretiyor: `MPC_LON`, `MPC_LAT`, `TD`, `Ts_mpc`, `eas_sched`,
  `base_idx` ve command-shaping kalibrasyonlari.
- `gtm_mpc_prepare_model.m`, Simulink bloklarinin ihtiyac duydugu base
  workspace degiskenlerini yukluyor ve eksik eski veri varsa default
  kalibrasyonlara dusuyor.
- `Input Generator/Subsystem1` icinde scheduler cikisi ayni anda
  Multiple MPC bloklarina, trim lookup bloklarina, command offset
  subsystem'ine ve altitude-rate selector'a dagitiliyor.
- Olculen EAS scheduler girdisi olmaktan cikarilmis ve `eas_unused`
  terminator'a baglanmis; scheduler `References_lon` icindeki
  rate-limited mutlak hiz komutunu kullaniyor.
- Boyuna ve enine MPC koordinatlari `gtm_mpc_adapter.m`, `Sensors`,
  `References_lon` ve `References_lat` ile ayni birim mantigini izliyor.
- Komut cikisi, base trim farkini ekleyerek plant'in model workspace
  bias mantigiyle uyumlu hale getiriliyor.
- Testler, hem yapisal blok varligini hem de nonlinear davranis metriklerini
  kapsayacak sekilde yazilmis.

Fiilen kosulmasi gereken son kabul:

```matlab
setup
runtests('test_gtm_mpc_regression.m')
runtests('test_gtm_mpc_quality_gate.m')
report_step = gtm_mpc_longitudinal_step_tracking_analysis(2, true);
report = gtm_mpc_quality_audit("gate");
```

Bu komutlar gecmeden proje "release-ready" kabul edilmemelidir.

## Bakim Notlari

- Her MATLAB oturumunda once `setup` calistirin.
- `mpc_data.mat` ile `gtm_design.slx` ayrik kaynaklardir; ikisinin
  uyumsuz kalmasini engelleyen ana mekanizma `gtm_mpc_prepare_model`dir.
- `setup`, `mpc_data.mat` yoksa MPC alt sistemini comment ederek trim ve
  linearizasyonun henuz uretilmemis MPC degiskenlerine takilmasini onler.
- `mpc_design_gtm.m`, tasarim sirasinda `Input Generator/Subsystem1`
  alt sistemini gecici comment eder ve is bitince eski durumuna alir.
- `tmp_speed_slew_sweep.m` kalibrasyon denemesi icindir; release akisi
  degildir.
- Bu klasor mevcut durumda bir Git deposu olarak gorunmuyor. Devralan ekip
  versiyon takibi icin once temiz bir repository yapisi kurmali ve uretilmis
  cache dosyalarini ayri ele almalidir.
