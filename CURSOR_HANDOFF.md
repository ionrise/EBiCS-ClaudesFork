# Zadání pro Cursor – Lishui 1.9 a LCD8H 1.7

Pokračuj ve vývoji mého firmwaru Lishui FOC a displeje KT-LCD8H.

## Repozitáře a výchozí větve

| Projekt | Větev | Výchozí commit |
|---|---|---|
| [Controller](https://github.com/ionrise/EBiCS-ClaudesFork) | [bench/dpwmmin-95](https://github.com/ionrise/EBiCS-ClaudesFork/tree/bench/dpwmmin-95) | `332f998` |
| [Displej](https://github.com/ionrise/iondisp-LCD8H) | [bench/lcd8h-1.6](https://github.com/ionrise/iondisp-LCD8H/tree/bench/lcd8h-1.6) | `acf22c6` |

Nejdřív si přečti celý tento soubor včetně [dosavadních výsledků](#lishui-traction-handoff), [LISHUI.md](LISHUI.md), [README.md](README.md) a [ionrise/ABS_CURRENT.md](ionrise/ABS_CURRENT.md).

Pracuj přímo nad uvedenými větvemi. Obsahují předchozí úpravy ChatGPT i Cursoru včetně změn z PR #2, #3 a #4. Nevycházej ze starého masteru. Zachovej veškeré dosavadní funkce a před zahájením práce zkontroluj novější commity. Uvedené commity označují výchozí stav. Použij aktuální špičky větví.

## Hlavní cíl

Prověř a pokud to fyzické možnosti hardwaru dovolují, implementuj **50 A špičkového fázového proudu při záběru s nadproudovou ochranou 75 A bez úprav hardwaru**.

Požaduji funkčnost při rozjezdu z místa, při plném plynu pod zatížením, při opětovném přidání plynu, s vypnutým i zapnutým field weakeningem a při přechodu mezi Hall senzory a observerem.

Rekuperaci nepoužívám. Ponech ji vypnutou. Počítej ale s proudovými přechody při ubrání plynu, doběhu motoru a překročení dostupného napětí.

## Aktuální hardware

- Lishui STM32F103C6, 32 KB flash, 10 KB RAM
- 30 464 bajtů dostupných pro program, 256 bajtů settings block
- 36V baterie, maximálně 42 V
- MOSFETy označené 110 A, jejich skutečné provozní možnosti ověř samostatně
- Tři proudové měřicí kanály, dva současně vzorkované ADC
- CAL_I = 38 mA/count
- Naměřené nulové hodnoty ADC přibližně A = 1012, B = 1041, C = 1063
- Fáze B vykazuje občasné špičky
- PWM přibližně 15,8 kHz
- DPWMMIN s maximální modulací 0,95
- Dynamický výběr měřených fází
- Hybrid Hall + flux observer

## Aktuální nastavení

- Firmware Lishui 1.8 a LCD8H 1.6
- PI 102/5, dříve 107/6
- Battery current 17,5 A
- Current ramp 200 ms
- Field weakening je v nahraném profilu vypnutý. Pro testy se zapnutým FW počítej s maximálně 12 A Id.
- Battery limit při FW 10 A
- FW voltage threshold 75 %
- FW ramp 500 ms
- Maximálně 30 000 eRPM
- Převod 50
- Rekuperace 0 A

| Aktuální omezení | ADC counts | Proud |
|---|---:|---:|
| Profil | 973 | 36,974 A |
| Proudový vektor | 789 | 29,982 A |
| Nadproudová ochrana | 989 | 37,582 A |

## Problém měření

ADC má nesymetrický rozsah. Záporná strana saturuje přibližně při 38–40 A, kladná podle výpočtu kolem 115 A. Skutečnou linearitu zesilovačů při vysokém proudu je nutné ověřit.

Prověř možnosti rekonstrukce proudů, dynamického výběru měřených fází, časování ADC, DPWMMIN a řízení proudového vektoru. Prozkoumej i další vhodné metody.

Předchozí simulace ukázala, že při ideálním úhlu lze při 36 V a 17,5 A bateriového proudu dosáhnout přibližně 50 A při 10–80 elektrických Hz. Při chybě úhlu ale došlo ve 26 ze 108 scénářů k saturaci měřeného kanálu, a to i při samotném záběru.

Nejdříve ověř správnost simulátoru, polaritu proudů, transformace, časování vzorkování a reálnou pozorovatelnost každé fáze.

Nepovažuj rekonstrukci třetí fáze za platnou, pokud některý ze dvou skutečně měřených proudů saturuje.

Nesmíš odstranit ochranu proti saturaci ADC, ignorovat neplatná měření ani pouze přepsat konstanty limitů. Pokud nelze 75 A spolehlivě detekovat ve všech potřebných provozních stavech, dolož důvod a implementuj nejvyšší prokazatelně měřitelný provozní rozsah.

## Simulátor

Prostuduj a rozšiř zejména [tools/motor_sim.py](tools/motor_sim.py), [tools/dpwm_bench.py](tools/dpwm_bench.py), [tools/traction50.py](tools/traction50.py), [setup_app/ion_lab.py](setup_app/ion_lab.py), [tests/lishui](tests/lishui/) a [firmware/lishui-1.8](firmware/lishui-1.8/).

Využij uložená reálná měření a předchozí záznamy tripů.

Otestuj minimálně

- 30–42 V a 0–500 elektrických Hz
- celý elektrický úhel rotoru a více počátečních poloh rotoru
- chyby úhlu ±5°, ±10°, ±15° a ±30°
- rozjezd, zatížení, uvolnění a opětovné přidání plynu
- nízkou i vysokou modulaci
- field weakening 0–12 A
- změny napětí baterie
- saturaci napěťového i proudového regulátoru
- chyby Hall senzorů a observeru
- skutečné zpoždění PWM a ADC
- naměřený šum jednotlivých proudových kanálů
- zablokovaný rotor a poruchové stavy.

Rozlišuj mezi požadovaným proudem, skutečně dosaženým proudem, proudem baterie a mezí měřitelnosti ADC. Výsledky ukládej do CSV včetně důvodů selhání. Porovnej původní 1.8 s novými variantami. Ověř shodu simulátoru se skutečným C kódem.

## Fáze B

Prověř příčinu špiček fáze B. Dosavadní měření ukázalo, že prodloužení vzorkovací doby samo o sobě problém nevyřešilo. Medián při nulové kalibraci snížil počet velkých odchylek z 22 na 2 ve 3000 čteních.

Prozkoumej časování ADC, DMA, přeslechy kanálů, souběh regular a injected převodů, kalibraci obou ADC a rušení od PWM. Zachovej okamžitou ochranu před skutečným nadproudem.

## Displej a setup aplikace

Po ověření funkčního řešení uprav také firmware LCD8H, Python Setup aplikaci, Windows IonRiseSetApp.exe, simulátor v aplikaci, Android aplikaci a ESP32 konfigurátor, pokud používají stejné nastavení.

Požaduji samostatné nastavení těchto položek

- Phase current
- Maximum phase current / overcurrent trip
- Battery current
- Field weakening current
- Field weakening battery current
- Field weakening RPM limit
- Current ramp

Displej musí ukazovat skutečný aktivní limit jednotky a respektovat ověřené možnosti konkrétního firmwaru.

Nechci provizorní editor ani fiktivní hodnoty. Zachovej české a anglické celé názvy, skupiny nastavení, synchronizaci profilů a opravené hlášení komunikace.

## Zachovej dosavadní funkce

- Hybrid Hall + observer
- Autodetekci motoru a PI
- STOP během autodetekce
- Detekci zablokování a selhání učení
- Ochrany proti nadproudu, přepětí a ztrátě komunikace
- Opravené opětovné přidání plynu
- Field weakening a omezení eRPM
- Synchronizaci nastavení
- Pojmenovatelné profily
- Diagnostiku a volitelné funkce z PR #4

## Git a pracovní postup

**Po každé dokončené logické změně**

1. Zkontroluj `git diff`.
2. Spusť příslušné testy.
3. Aktualizuj `CURSOR_HANDOFF.md` o výsledky a další práci. Zachovej toto zadání.
4. Proveď `git commit` s výstižným popisem.
5. Okamžitě proveď `git push` do příslušné větve.
6. Ověř, že vzdálený commit odpovídá lokálnímu.

Nečekej s pushem až na konec celé práce. Nepoužívej force push. Nepřepisuj neuložené změny ostatních agentů. Nezveřejňuj osobní konfigurace, přístupové údaje ani kompletní soukromé zálohy RAM.

Vytvoř novou experimentální verzi **Lishui 1.9 a LCD8H 1.7**. Původní funkční verze ponech dostupné pro návrat.

Po dokončení přilož sestavené BIN soubory, aktualizované EXE, testovací profil, výsledky simulací, SHA256 a aktualizované README.

Pracuj autonomně, řeš nalezené chyby a pokračuj až k ověřenému výsledku. Nezastavuj se po analýze.

**Do fyzické jednotky ani displeje nic nenahrávej, dokud nepotvrdím připojení a připravenost k testu. První fyzické ověření proveď s deaktivovaným pohonem.**

## Závěrečná zpráva v češtině

- Jaký proud je skutečně dosažitelný bez úpravy HW.
- Za jakých otáček a podmínek.
- Jak funguje měření při odbuzování.
- Jaká je skutečně garantovatelná hranice ochrany.
- Co přesně se změnilo oproti verzi 1.8.
- Které testy prošly a které selhaly.
- Odkazy na poslední commity obou repozitářů.

---

# Lishui traction handoff

Continue on **bench/dpwmmin-95** in ionrise/EBiCS-ClaudesFork. Local worktree is Lishui-Cursor-d707119, separate from the original EBiCS_Firmware checkout. The published baseline includes controller PRs 2, 3 and 4 and local 1.7 work. The matching [LCD8H branch](https://github.com/ionrise/iondisp-LCD8H/tree/bench/lcd8h-1.6) is bench/lcd8h-1.6. Push completed changes to the corresponding branch. No merge to master or main yet.

## Installed hardware

* Controller bab01d5, Hall 1.8 DPWMMIN. The 30 KiB image and [profile](firmware/lishui-1.8/profile.json) were verified by readback. The active block matched the LCD8H stored block. Battery 17.5 A, PI 102/5, ramp 200 ms, gear 50, electrical speed cap 30000 eRPM. Weakening disabled, threshold 75%, weakening battery cap 10 A. Regen disabled.
* Display acf22c6, 1.6-trip. Application verified over SWD, profile page unchanged. Running version after a full power cycle has not been independently checked.
* Neither device has been flashed again for the 50 A study. No placeholder editor. No loaded validation of 1.8. The PC executable matches the 1.8 baseline. The new study is a separate Python CLI.
* The Hall request cap is 973 counts (36.974 A), drive vector cap 789 (29.982 A), absolute trip 989 (37.582 A), raw rail guard 17..4078. Source files are Src/ionrise_hall_main.inc, Src/ionrise_hall_display_ionrise.inc, Src/settings.c. LCD checks are in src/ion_desc.c, src/menu.c and src/ionlink.c.
* At idle the raw B channel still spikes. Median filtering is confined to regular calibration readings. Instantaneous injected protection is unfiltered. No proof under drive that this is the root cause of trips.

## Traction only, no regen

The goal is 50 A phase at launch with a 75 A trip, with weakening both disabled and enabled. Both values are hypothetical in this study. Keep current sensing valid in all sectors and preserve raw ADC protection. The owner declined an editor that only previews unsupported settings.

Run from repository root with Python 3.

    python tools/traction50.py firmware/lishui-1.8/traction50.csv
    python tools/traction50.py firmware/lishui-1.8/traction-stress.csv --stress
    python tools/traction50.py firmware/lishui-1.8/traction-angles.csv --angles

The test uses fixed electrical frequency, an averaged motor model, 55 milliohms, 71 microhenries, 11.06 mWb, PI 102/5 and a 200 ms current ramp. Offset counts are 1012/1041/1063. Deliberate abrupt electrical angle errors are sensitivity tests, not measurements of actual rotor error. The centred case assumes different analog sensing hardware. No switching ripple, component heating or transistor SOA model. Complete means no simulated protection trip. Check torque sign, achieved current and rail clearance separately.

With an ideal angle, 36 V and 17.5 A bus limit the candidate reaches about 50 A at 40 and 80 Hz, 44.5 A at 100 Hz and 29.6 A at 180 Hz. At low speed enabling weakening does not activate Id. At 240 Hz and 11.97 A of weakening, Iq is about 13 A. At imposed 300 Hz negative torque is possible. Tapering from 50 A at 40 Hz to 30 A at 80 Hz still hits ADC rails for some angle steps. The existing firmware was left unchanged. Check actual rotor angle tracking, ADC gain, waveform and amplifier headroom on a current-limited instrumented bench before changing drive limits.

## Initial rotor angle sweep at 36 V

ADC rail events across 12 starting angles per case. Speed in electrical Hz. Weakening enabled at 240 Hz.

| Hz | -15 deg | 0 deg | +15 deg |
|---|---|---|---|
| 40 | 4 | 0 | 0 |
| 80 | 12 | 0 | 1 |
| 240 | 0 | 0 | 9 |
