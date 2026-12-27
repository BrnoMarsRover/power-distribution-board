# Napájecí deska rev3 (BrnoMarsRover): přehled funkcí

**Stav:** navržená, nakreslená a zkontrolovaná (DRC bez chyb). Výrobní podklady jsou připravené, deska zatím
není vyrobená. KiCad 10, 4 vrstvy, 150 × 150 mm.

## Vstup z baterií a nabíjení
- Dva bateriové packy 10S (30–42 V), každý na vlastním XT90. Pojistka a BMS jsou v packu, ne na desce.
- **Výměna za jízdy:** jeden pack se dá vytáhnout a vyměnit, zatímco druhý napájí rover. Každý pack jde na společnou
  sběrnici přes „ideální diodu“ (LM5050-1 a 2 MOSFETy), takže proud teče jen z packu ven. Plný pack nikdy nenabíjí prázdný
  a vadný pack nestáhne druhý.
- **Nabíjení přes desku:** nabíječka se zapojuje do XT60 „CHARGE 42V“ a nabíjí oba packy, dřív ten prázdnější. Když je
  zapojený jen jeden pack, smí nabíječka dávat nejvýš asi 5 A (tři paralelní řady článků po 1,6 A).
- Každý pack má vlastní měření (INA228, bočník 1 mΩ): napětí, proud, výkon, náboj (Ah) a energii (Wh), při jízdě i při
  nabíjení.
- Piny prázdného konektoru jsou bez napětí. Výjimka: když je zapojená nabíječka, je na nich její napětí.
- Obráceně zapojený pack desku nezničí. Nesmí být ale současně zapojená nabíječka.
- Packy zapojovat konektorem XT90-S (proti jiskření).
- Na sběrnici je TVS dioda (SMBJ45A) a filtrační kondenzátory.
- **Brzdný odpor musí být vždy zapojený:** energie z brzdění se do packů vrátit nemůže.

## Spínané větve (5× eFuse)
- Každou větev tvoří řadič TPS48111-Q1, výkonové N-MOSFETy IPB042N10N3G a bočník.
- Větve:
  - 42 V pohony: 3× XT90 (pojezd a natáčení kol; vypínač motorů vypne všechny)
  - 42 V napájení měničů: 2× XT90. Přes rozbočku i tři AK60-39 na manipulátoru, takže rameno drží i po vypnutí motorů
  - 24 V: 6× Deans T
  - 12 V: 6× XT60
  - 5 V: 6× XT30
- Externí měniče (24 V 360 W, 12 V 120 W, 5 V 50 W) se vracejí zpět na desku a teprve odtud jdou přes eFuse na
  výstupy.
- Náběh výstupu (pre-charge) obstarává druhý MOSFET s omezovacím rezistorem, takže hlavní tranzistor nikdy nepracuje
  v lineárním režimu.
- Ochrany:
  - nadproud s časovačem 0,5 s a zablokováním větve
  - zkratová ochrana 1,2 µs u větví napájených přímo z baterie
  - hlídání teploty MOSFETu
  - přepěťová ochrana 24, 12 a 5 V větve: když se měnič prorazí a pustí na výstup napětí baterie, větev se do
    zhruba 12 µs odpojí (práh 28,6 / 14,9 / 5,9 V)
- Každá větev měří proud (IMON) a napětí na vstupu i výstupu.
- Po zapnutí jsou všechny větve vypnuté. Zapíná je postupně ESP32.
- Každý 24/12/5 V výstup má svou PTC pojistku. Osazené jsou 3A typy; výstup pro Jetson (J20, označený ORIN) má 7A. Výstup, který
  potřebuje víc, dostane větší.

## 54 V pro switch Zyxel
- Boost LM5122 z 42 V větve měničů dává 54 V / 100 W pro PoE switch Zyxel XMG-105HP. Výstup je jištěný tavnou
  pojistkou 3 A.
- Hardwarová přepěťová ochrana vypne boost nad zhruba 60 V.

## Brzdný chopper
- Při brzdění vracejí motory energii do 42 V větve pohonů. Když ji baterie nepřijme, chopper připne externí brzdný
  rezistor (XT60). Spíná při 47,5 V a vypíná při 45 V.
- Je čistě hardwarový (komparátor TLV1805). Svůj stav hlásí do ESP32.

## Bezpečnost a vypínání
- **E-STOP** vypíná celou baterii přes soft-start BMS, nezávisle na desce.
- **Vypínač motorů** na zadním panelu hardwarově vypne větev pohonů (klopný obvod 74LVC1G74). Jetson a zbytek roveru
  běží dál. Po opětovném sepnutí se motory samy nerozjedou, musí je povolit firmware.
- **Měkké vypnutí:** dvoupólové aretační tlačítko s podsvíceným kroužkem.
  - Po vypnutí tlačítka požádá ESP32 Jetson o složení manipulátoru a vypnutí.
  - Teprve potom uvolní PhotoMOS (AQY212S), který drží BMS zapnutý. Nejpozději to udělá po 120 s.
- **Podsvícení tlačítka:** LED na 6, 12 nebo 24 V se volí osazením jedné diody (D28 / D29 / D30). Obvod je jištěný
  PTC pojistkou.

## Řízení a komunikace
- ESP32-S3-WROOM-1U s externí anténou (u.FL).
- Na sběrnici I²C:
  - expandér TCA9535, který drží stav spínačů i během resetu ESP32
  - 2× ADC128D818 pro proudy a napětí větví
  - 2× INA228, pro každý pack jeden
- UART 3,3 V přímo do Jetsonu AGX Orin (JST-XH 3pin, s ESD ochranou).
- CAN (TCAN1044AV) pro motory: 2× JST-XH 4pin shora, zakončovací rezistor na pájecích propojkách.
- USB-C shora, pro programování a ladění.
- Bluetooth LE pro ovladač Xbox (Bluepad32).

## Panel a chlazení
- Displej Sharp Memory LCD 2,7" (SPI) nahrazuje panelový voltampérmetr.
- Konektor pro dva 12 V PWM ventilátory (Noctua), napájený z 12 V větve přes PTC.
- Displej a LED tlačítka napájí 5 V s proudovým omezením (TPS2553, asi 180 mA). Zkrat v kabelu panelu tak neshodí
  ESP32.

## Pomocné napájení
- Buck LM5017 z 42 V na 5,3 V a LDO na 3,3 V napájejí logiku. Běží vždy, nezávisle na spínaných větvích.

## Vrstvy ochran (od baterie k výstupu)
1. Pojistka a BMS v kabeláži.
2. TVS diody na sběrnici a na vstupech větví.
3. Zkratová ochrana 42 V větví (1,2 µs).
4. Proudové omezení externích měničů.
5. Přepěťová ochrana 24, 12 a 5 V větví (asi 12 µs).
6. Nadproud eFuse jednotlivých větví (0,5 s, zablokování).
7. PTC pojistka na každém výstupu.
8. Hlídání teploty MOSFETů.
9. Firmware: opakované pokusy, hlášení událostí, telemetrie.

## Kde co najít (v repozitáři)
- Schéma: `pdf/PowerBoard_rev3_schematic.pdf`
- Deska: `kicad/PowerBoard_rev3.kicad_pcb` (KiCad 10)
- Návrh a zdůvodnění rozhodnutí: `docs/design.md` (anglicky)
- Poslední review: `docs/review_2026-12-09.md`
- Výrobní podklady: `kicad/fab/jlc`, `kicad/fab/pcbway`
