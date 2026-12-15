# Závěrečná zpráva projektu: Manipulátor SCARA

*Řízení lineárních časově invariantních systémů, projekt týmu*

| **Tým**                      | Ivakhniuk Roman (257888), Hejna Radim (257868) |
| ---------------------------- | ---------------------------------------- |
| **Téma**                     | D2 – Dvouramenný manipulátor SCARA       |
| **Repozitář**                | odkaz doplníme později                   |

---

# Část A: Stav projektu

## A1. Zadání a cíle

**Autor:** Ivakhniuk R., Hejna R.

- **Co soustava dělá:** Dvouramenný manipulátor SCARA pohybuje hrotem s fixou ve vodorovné rovině. Uživatel zadá polohu hrotu $(x, y)$ nebo dráhu (úsečku, později obrazec). Inverzní kinematika z ní spočítá úhly obou kloubů a každý kloub drží vlastní kaskádní regulátor polohy a rychlosti. Servo zvedá a spouští fixu, takže robot může kreslit přerušované čáry.
- **Stupně volnosti a regulované veličiny:**
  1. $\theta_1$ – úhel kloubu 1 (rameno 1 vůči základně), ° , za běhu $-140°$ až $+140°$. Mechanický doraz o stojan je přibližně při $\pm 149°$ (CAD). Trochu větší rezerva je kvůli kabelům vedeným po jedné straně ramene.
  2. $\theta_2$ – úhel kloubu 2 (rameno 2 vůči rameni 1), $-180°$ až $+180°$. Kloub nemá doraz, omezují ho kabely serva vedené přes kloub.
- **Akční veličina a akční člen:** střída PWM $u$ (bez jednotky) pro každý motor. Plný rozsah je $-1$ až $1$, softwarově je omezen na $\pm 0{,}6$ (omezení proudu, viz A7). Akční člen je budič TB6612FNG (H-můstek, PWM 20 kHz) a stejnosměrný motor GA25-370 s převodovkou a enkodérem.
- **Poruchy:**
  - vůle převodovek motorů (motory pohánějí klouby přímo, takže vůle se přenáší až na hrot);
  - tření fixy o papír a vůle v jejím uložení;
  - dynamická vazba ramen (pohyb ramene 2 působí na kloub 1 reakčním momentem a mění jeho moment setrvačnosti);
  - tah kabelů;
  - náraz do překážky.
- **Rozsah projektu:** základní varianta s rozšířením. Základ tvoří najetí na bod a kreslení obrazců fixou. Rozšíření:
  - živá vizualizace polohy robota v PC a 3D přehrávání záznamu;
  - kreslení obrazce podle černobílého obrázku (podle času, viz A10).
- **Realizace:** vlastní konstrukce (3D tištěné díly), elektronika a motory stejného typu jako ve stanici ze cvičení.
- **Kritéria úspěchu:**

| Kritérium                                                      | Požadovaná hodnota | Jak se ověří                                                                                |
| -------------------------------------------------------------- | ------------------ | ------------------------------------------------------------------------------------------- |
| Překmit polohy kloubu při skoku žádané hodnoty o 45°           | pod 1 %            | simulace (A5) a měření na robotu, záznam $\theta$ z enkodéru                                |
| Doba ustálení do pásma ±2 % při skoku o 45°                    | do 1,5 s           | stejný záznam jako u překmitu                                                               |
| Odchylka rohů kresleného čtverce 100 × 100 mm od zadaných bodů | do 3 mm            | změření nakresleného čtverce na papíře a výpočet polohy hrotu z enkodérů (přímá kinematika) |

Poslední kritérium je oproti projektovému dotazníku (1,5 mm) zmírněno na 3 mm. Důvody:

- Fixa kreslí čáru širokou přibližně 2 až 3 mm, takže polohu rohu na papíře nelze změřit přesněji než zhruba na milimetr.
- Tření fixy o papír a vůle v jejím uložení přidávají chybu, kterou regulace kloubů z enkodérů nevidí.

## A2. Systém jako celek

**Autor:** Ivakhniuk R.

**Blokové schéma smyčky** (obr. 1). Obě osy mají stejnou strukturu. Na obrázku je jedna kaskáda pro kloub $i$ ($i = 1, 2$):

![Bloková struktura řízení jednoho kloubu](diagramy/blokove_schema.drawio.svg)

*Obr. 1: Bloková struktura řízení jednoho kloubu. Inverzní kinematika běží v PC, profil a kaskáda na desce Nucleo.*

**Popis funkce:**

1. Uživatel v MATLABu zadá bod nebo dráhu hrotu (funkce `jed_na_bod`, `kresli_primku`).
2. Inverzní kinematika v PC přepočte polohu hrotu na žádané úhly $w_1, w_2$ a pošle je na desku jako parametry modelu (Simulink External mode přes sériovou linku).
3. Na desce STM32 Nucleo-F401RE běží s periodou vzorkování $T_s = 1$ ms kód vygenerovaný ze Simulinku:
   - čtení enkodérů obou motorů;
   - lichoběžníkový rychlostní profil, který skok žádané hodnoty převede na plynulý průběh $r_i(t)$;
   - dvě kaskády (vnější P regulátor polohy, vnitřní PI regulátor rychlosti s dopřednou vazbou);
   - ochrany: omezení střídy, softwarové limity úhlu, hlídač zaseknutí motoru.
4. Střída jde přes budič TB6612FNG na motory.

Regulace tedy běží celá na mikrokontroléru. PC jen zadává žádané hodnoty a zobrazuje a zaznamenává data. Dráhy (úsečka) se kreslí tak, že PC posílá body dráhy jako sled žádaných hodnot.

**Hranice systému:**
- **Převzato ze cvičení CV3 a CV4:** struktura kaskády s profilem a ochrany (hlídač zaseknutí, omezení střídy).
- **Vlastní práce:**
  - mechanika robota;
  - druhá osa;
  - kinematika a generování dráhy;
  - servo pro fixu;
  - živá vizualizace a 3D přehrávání záznamu (pomocí knihoven Simscape Multibody a Simulink 3D Animation).

## A3. Rozklad na podsystémy a komponenty

**Autor:** Ivakhniuk R. a Hejna R.

**Úroveň 1: podsystémy**

```text
SCARA manipulátor
├── Mechanika
│   ├── stojan s konzolí, přišroubovaný k pracovní desce
│   ├── rameno 1 (nese motor M2), rameno 2
│   └── uchycení fixy a serva
├── Pohony kloubů (2×)
│   ├── motor GA25-370 s převodovkou, přímý náhon kloubu
│   └── inkrementální enkodér na hřídeli motoru
├── Výkonová elektronika a napájení
│   ├── budič TB6612FNG, pojistky v přívodu motorů
│   └── zdroj 12 V / 3 A pro motory; 5 V pro servo z USB přes Nucleo
├── Zvedání fixy: servo SG90, fixa
├── Řídicí jednotka: Nucleo-F401RE, firmware ze Simulinku (Ts = 1 ms)
│   ├── čtení enkodérů, profil žádané hodnoty
│   ├── kaskádní regulátory kloubů 1 a 2
│   └── ochrany: omezení střídy, limity úhlu, hlídač zaseknutí
├── PC (MATLAB)
│   ├── inverzní kinematika a generování dráhy
│   ├── komunikace External mode (USART2)
│   └── živá vizualizace, záznam dat, 3D přehrávání záznamu
└── Model a simulace: model kloubu, 3D model z CAD v Simscape Multibody
```

Odpovědnost za jednotlivé oblasti je uvedena v A4.

**Úroveň 2: komponenty**

| Komponenta                       | Účel a klíčové parametry                                                                                                                                                                                             | Stav                           |
| -------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------ |
| STM32 Nucleo-F401RE              | řídicí deska, Cortex-M4 84 MHz (CubeMX), napájení a komunikace přes USB (ST-LINK)                                                                                                                                    | hotovo                         |
| Budič TB6612FNG                  | 2 kanály H-můstku, 1,2 A trvale na kanál (katalog), PWM 20 kHz                                                                                                                                                       | hotovo                         |
| 2× motor GA25-370 s enkodérem    | pohon kloubů 1 a 2, 12 V (katalog), převod přibližně 1:45 (katalog), 11 pulzů na otáčku motoru v jednom kanálu (katalog); 1975 a 1976 kvadraturních pulzů na otáčku výstupní hřídele (změřeno), tedy rozlišení 0,18° | hotovo                         |
| Servo SG90                       | zvedání fixy, dvě polohy (nahoře, dole), PWM 50 Hz, napájení 5 V                                                                                                                                                     | hotovo                         |
| Síťový zdroj 12 V / 3 A          | napájení motorů, ze sítě 230 V (střídavý proud) na 12 V stejnosměrných                                                                                                                                               | hotovo                         |
| Pojistky motorů (2×)             | vratná (pravděpodobně tepelná) pojistka na nepájivém poli v jednom přívodu každého motoru, hodnota [doplnit]                                                                                                         | hotovo                         |
| 3D tištěné díly                  | stojan, konzole, ramena 150 mm, náboje, desky motorů, uchycení serva a fixy (A8)                                                                                                                                     | hotovo, uchycení fixy k úpravě |
| Pracovní deska 500 × 500 × 10 mm | pracovní plocha; robot je k ní přišroubován (nepřevrátí se, neklouže)                                                                                                                                                | hotovo                         |
| Fixa                             | kreslicí hrot                                                                                                                                                                                                        | hotovo, uložení má vůli        |

**Rozhraní mezi částmi**

| Signál (značka, jednotka, kladný směr, rozsah)                                                              | Odkud a kam                               | Perioda aktualizace          |
| ----------------------------------------------------------------------------------------------------------- | ----------------------------------------- | ---------------------------- |
| žádaný úhel kloubu $w_1$ (`REF`), °, kladný proti směru hodinových ručiček při pohledu shora, −140° až 140° | PC (inverzní kinematika) → deska          | při změně, 0,1 až 1,4 s (A9) |
| žádaný úhel kloubu $w_2$ (`REF_2`), °, kladný proti směru hodinových ručiček, −180° až 180°                 | PC → deska                                | při změně                    |
| profil žádané hodnoty $r_i$, °, a rychlost $v_i$, °/s                                                       | profil → kaskáda (na desce)               | 1 ms                         |
| naměřený úhel $\theta_i$, °, stejná konvence jako $w_i$, nula po vynulování (HOME)                          | enkodér (TIM1, TIM2) → regulátor, PC      | 1 ms (do PC po dávkách)      |
| odhad rychlosti $\omega_{c,i}$, °/s                                                                         | rozdíl úhlu za 10 vzorků → vnitřní smyčka | 1 ms                         |
| střída $u_i$, bez jednotky, kladná zvyšuje $\theta_i$, −0,6 až 0,6                                          | regulátor → budič (TIM4)                  | 1 ms                         |
| poloha fixy `PEN`, 1 = nahoře, 0 = dole                                                                     | PC → servo (TIM3)                         | při změně                    |

Kladné směry jsou sjednocené: kladná střída zvyšuje úhel kloubu a kladný úhel otáčí ramenem proti směru hodinových ručiček (při pohledu shora). Směry jsme ověřili v živé vizualizaci. Kinematika používá konvenci: $\theta_1 = \theta_2 = 0$ znamená natažená ramena podél osy $+x$.

## A4. Rozdělení práce

**Autor:** Ivakhniuk R., Hejna R.

| Oblast                                                               | Zodpovědný / spolupracující | Stav                         |
| -------------------------------------------------------------------- | --------------------------- | ---------------------------- |
| Model v Simulinku                                                    | Ivakhniuk R.                    | rozpracováno                 |
| Návrh řízení                                                         | Ivakhniuk R.                    | rozpracováno                 |
| Hardware a zapojení                                                  | Ivakhniuk R. / Hejna R.         | hotovo                       |
| Mechanika a CAD                                                      | Hejna R.                    | hotovo, úpravy uchycení fixy |
| Firmware, komunikace a vizualizace                                   | Hejna R. / Ivakhniuk R.         | rozpracováno                 |
| Generování dráhy pro kreslení obrazců, kreslení z obrázku (simulace) | Hejna R. / Ivakhniuk R.         | rozpracováno                 |
| Měření a porovnání se simulací                                       | Ivakhniuk R. / Hejna R.         | nezačato                     |
| Dokumentace, prezentace a záložní video                              | Ivakhniuk R., Hejna R.          | rozpracováno                 |

**Spolupráce:** sdílený repozitář git (kód, modely, CAD díly).

## A5. Model a simulace

**Autor:** Ivakhniuk R. (CAD data pro 3D model: Hejna R.)

**Nástroje:**
- MATLAB a Simulink R2026a;
- Simscape Multibody: 3D model robota z dílů z Inventoru;
- Embedded Coder s podporou pro STM32 (generování kódu pro desku, A9).

**Model kloubu.** Každý kloub je modelován jako motor ze cvičení CV3. Rychlost výstupní hřídele $\omega$ (°/s) odpovídá na efektivní střídu $u_e$ setrvačným článkem 1. řádu. Statické tření v převodovce se projevuje jako mrtvé pásmo $u_0$:

$$\tau \dot{\omega}(t) + \omega(t) = K\, u_e(t), \qquad u_e = \begin{cases} u - u_0 \operatorname{sign}(u), & |u| > u_0 \\ 0, & |u| \le u_0 \end{cases} \qquad (1)$$

$$\dot{\theta}(t) = \omega(t) \qquad (2)$$

Pro $|u| > u_0$ je přenos z efektivní střídy na úhel:

$$G(s) = \frac{\Theta(s)}{U_e(s)} = \frac{K}{s(\tau s + 1)}, \qquad G_1(s) = \frac{456}{s(0{,}096\, s + 1)}, \qquad G_2(s) = \frac{820}{s(0{,}050\, s + 1)} \qquad (3)$$

Simulační model (`scara_sw_test.slx`) dále obsahuje:
- kvantizaci enkodéru ($360°/1975 = 0{,}18°$ na pulz);
- odhad rychlosti z rozdílu úhlu za 10 vzorků;
- omezení střídy $\pm 0{,}6$;
- stejný profil, kaskádu a ochrany jako model pro desku.

**Kinematika.** Pro délky ramen $l_1 = l_2 = 0{,}15$ m platí přímá kinematika:

$$x = l_1 \cos\theta_1 + l_2 \cos(\theta_1 + \theta_2), \qquad y = l_1 \sin\theta_1 + l_2 \sin(\theta_1 + \theta_2) \qquad (4)$$

Inverzní kinematika:

$$\cos\theta_2 = \frac{x^2 + y^2 - l_1^2 - l_2^2}{2 l_1 l_2}, \qquad \theta_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(l_2 \sin\theta_2,\; l_1 + l_2 \cos\theta_2) \qquad (5)$$

Ze dvou řešení (loket vlevo a vpravo) funkce `scara_ik` vybere to, které leží v limitech kloubů a je nejblíž aktuální poloze. Dosah hrotu je mezikruží o poloměru 0 až 300 mm, omezené limitem kloubu 1. U natažených ramen ($\theta_2 = 0$) a u hrotu v ose kloubu 1 je soustava singulární. Plánovač dráhy proto odmítne dráhu, na které by se úhel kloubu skokově změnil.

**Parametry**

| Parametr                                           | Hodnota a jednotka                                | Původ                                           |
| -------------------------------------------------- | ------------------------------------------------- | ----------------------------------------------- |
| délky ramen $l_1$, $l_2$                           | 0,150 m                                           | CAD                                             |
| pulzy enkodéru na otáčku výstupní hřídele (M1, M2) | 1975, 1976                                        | změřeno (15 otáček rukou)                       |
| převodový poměr $i$                                | 44,9                                              | výpočet z pulzů; katalog přibližně 1:45         |
| zesílení rychlosti $K$ (M1, M2)                    | 456 °/s, 820 °/s na jednotku střídy               | změřeno s rameny, 8. 12. 2026 (`zmer_motory.m`) |
| časová konstanta $\tau$ (M1, M2)                   | 0,096 s, 0,050 s                                  | změřeno s rameny, 8. 12. 2026                   |
| mrtvé pásmo $u_0$ (M1)                             | +0,16 / −0,18                                     | změřeno                                         |
| mrtvé pásmo $u_0$ (M2)                             | ±0,08                                             | změřeno                                         |
| odpor vinutí motoru $R$                            | 6,7 Ω                                             | podklady cvičení CV3                            |
| napájecí napětí                                    | 12 V                                              | zdroj                                           |
| perioda vzorkování $T_s$                           | 1 ms                                              | volba                                           |
| moment setrvačnosti $J_1$, $J_2$                   | $J_1$ = 4,7 až 11,5 · 10⁻³ kg·m² (podle $\theta_2$), $J_2$ = 1,4 · 10⁻³ kg·m²; v modelu kloubu není zvlášť, jeho vliv je obsažen v $\tau$ | odhad z CAD (A8)                                |
| hmotnost motoru s převodovkou                      | 0,10 kg                                           | odhad, nezváženo                                |

Parametry jsme získali identifikací na robotu skriptem `zmer_motory.m`. Ten motor budí skoky střídy v otevřené smyčce:
- pomalým průchodem úrovní střídy se najde mrtvé pásmo $u_0$;
- dva skoky střídy dají $K$ z ustálených rychlostí a $\tau$ z doby náběhu na 63 %;
- druhý motor je během měření držen v poloze.

Pro srovnání: tentýž typ motoru bez ramen měl $K = 774$ °/s a $\tau = 0{,}034$ s (24. 11. 2026).
- U kloubu 1, který nese celé rameno 2 s motorem M2 a servem, vzrostla s rameny časová konstanta téměř třikrát (0,096 s).
- Pokles $K$ přisuzujeme většímu tření v převodovce, která nese rameno přímo na své výstupní hřídeli (klouby nemají vlastní ložiska, A8). To je domněnka, neověřili jsme ji.

![Identifikace motoru M1](obrazky/identifikace_motoru.png)

*Obr. 2: Identifikace motoru kloubu 1 s namontovanými rameny: skoky střídy v otevřené smyčce, změřená rychlost (šedě) a model 1. řádu s mrtvým pásmem (modře).*

**Stav modelu:**
- **Hotovo:**
  - model kloubu podle (1) a (2) s mrtvým pásmem, kvantizací enkodéru a omezením střídy;
  - simulace kaskády v uzavřené smyčce;
  - kinematika (4) a (5), ověřená zpětným dosazením na mřížce bodů pracovního prostoru (chyba pod $10^{-9}$ m);
  - 3D model robota z CAD v Simscape Multibody. Ten je zatím jen kinematický: klouby se natáčejí podle zadaných nebo naměřených úhlů, dynamiku nepočítá.
- **Zbývá:**
  - vůle převodovky;
  - vazba ramen (moment od ramene 2 jako porucha kloubu 1, závislost setrvačnosti kloubu 1 na $\theta_2$);
  - zpoždění komunikace s PC při kreslení dráhy;
  - simulace obou ramen najednou s generováním dráhy.


## A6. Návrh řízení

**Autor:** Ivakhniuk R.

- **Struktura smyčky:** dvě nezávislé kaskády, jedna pro každý kloub, převzaté ze cvičení CV4 (obr. 4). Vazbu mezi rameny regulátor nekompenzuje. Působí jako porucha.
- **Metoda:** kaskádní regulace, vnější P regulátor polohy a vnitřní PI regulátor rychlosti, doplněná o:
  - dopřednou vazbu z profilu;
  - kompenzaci mrtvého pásma;
  - lichoběžníkový profil žádané hodnoty.

  Kaskádu jsme zvolili proto, že vnitřní rychlostní smyčka potlačí tření a změnu zátěže dřív, než se projeví v poloze. Profil omezí zrychlení, takže se nezaplní akční veličina a nevznikne velký překmit.

![Kaskáda jednoho kloubu](diagramy/kaskada_kloubu.drawio.svg)

*Obr. 4: Kaskáda jednoho kloubu na desce.*

- **Zákon řízení** (pro každý kloub, $T_s = 1$ ms):

$$\omega_{ref} = \operatorname{sat}_{\pm V_{max}}\!\big(K_{pos}(r - \theta) + v\big), \qquad u = \operatorname{sat}_{\pm 0{,}6}\!\Big(K_V e_\omega + K_{IV} \textstyle\sum T_s e_\omega + \frac{v}{K} + u_0 \operatorname{sign}(v)\Big) \qquad (6)$$

  kde $e_\omega = \omega_{ref} - \omega_c$ a $\omega_c = (\theta_k - \theta_{k-10}) / (10\, T_s)$.

- **Postup návrhu:**
  - Vnitřní PI regulátor vykrátí pól motoru: $K_{IV}/K_V = 1/\tau$. Uzavřená rychlostní smyčka je pak setrvačná s časovou konstantou $\tau_{cl} = \tau/4$, takže $K_V = \tau / (K \tau_{cl}) = 4/K$.
  - Vnější P regulátor má $K_{pos} = 12$ 1/s, tedy alespoň 3,5krát pomalejší než vnitřní smyčka.
  - Profil má maximální rychlost $V_{max} = 0{,}6\,K(u_{max} - u_0)$ a zrychlení $A_{max} = V_{max}/(3\tau)$. Rezerva 40 % střídy zůstává pro regulátor.

| Kloub   | $K_V$  | $K_{IV}$ | šířka pásma rychlostní smyčky $1/\tau_{cl}$ | $V_{max}$ | $A_{max}$  |
| ------- | ------ | -------- | ------------------------------------------- | --------- | ---------- |
| Kloub 1 | 0,0088 | 0,091    | 42 rad/s                                    | 118 °/s   | 410 °/s²   |
| Kloub 2 | 0,0049 | 0,095    | 78 rad/s                                    | 256 °/s   | 1670 °/s²  |

- **Parametry** se počítají v `constants.m` z naměřených $K$, $\tau$ a $u_0$. Po nové identifikaci se tedy přepočítají samy.
- **Diskretizace a ochrany:**
  - $T_s = 1$ ms, integrační složka obdélníkovou (Eulerovou) metodou;
  - střída omezena na $\pm 0{,}6$;
  - anti-windup zastaví integraci, když je výstup v saturaci a odchylka ho tlačí dál;
  - softwarové limity úhlu s brzděním;
  - hlídač zaseknutí: při $|u| > 0{,}3$ a $|\omega| < 5$ °/s déle než 0,5 s odpojí motor.
- **Nad kaskádou: generování dráhy v PC (rozpracováno).** V PC běží inverzní kinematika a generování dráhy.
  - **Úsečka** (`kresli_primku.m`, `jed_primo.m`):
    - rozdělí se na body po 2 mm s lichoběžníkovým profilem rychlosti hrotu (výchozí 30 mm/s);
    - pro každý bod se spočítá inverzní kinematika;
    - před pohybem se zkontroluje celá dráha: dosah, limity kloubů, singularita a rychlost kloubů;
    - body se posílají na desku jako sled žádaných hodnot.
  - **Obecná dráha z bodů** (`jed_po_draze.m`):
    - dráha se převzorkuje podle délky oblouku;
    - kontroluje se navíc skoková změna úhlu kloubu a rychlost kloubů.
    - Na ní staví kreslení kružnice (`kresli_kruznici.m`) a později obrazců z obrázku.
  - **Výsledky na robotu:**
    - robot se pohybuje po správné dráze (podle živé vizualizace), přesnost nakreslené čáry je ale velmi špatná;
    - kružnice dopadá ještě hůř, protože klouby během ní mění směr otáčení a při každé změně se projeví vůle převodovky;
    - příčiny jsou vůle převodovek, vůle uložení fixy a pomalá aktualizace žádané hodnoty z PC (A9);
    - přesnost jsme zatím nezměřili.
- **Stav: rozpracováno.**
  - Kaskáda je navržená a odzkoušená v simulaci a na robotu běží na obou kloubech. Robot najíždí na zadané body.
  - Kritéria z A1 jsme na robotu zatím nezměřili.
  - Simulace ukazuje překmit 1,6 až 1,7 %. Doladíme ho, nejprve úpravou konce profilu nebo snížením $K_{pos}$, a ověříme měřením.
  - Srovnání více metod řízení neplánujeme.

## A7. Hardware a zapojení

**Autor:** Ivakhniuk R. (sestavení: Hejna R.)

**Schéma zapojení** (obr. 5):

![Schéma zapojení](diagramy/zapojeni.drawio.svg)

*Obr. 5: Zapojení. Země zdroje 12 V, budiče, Nuclea, enkodérů a serva jsou společné. Enkodéry jsou napájeny 3,3 V z Nuclea. Pojistky v přívodech motorů jsou na nepájivém poli.*

**Přiřazení pinů desky**

| Signál               | Pin (konektor)       | Funkce                                   |
| -------------------- | -------------------- | ---------------------------------------- |
| PWMA (M2)            | PB6 (D10)            | TIM4_CH1, PWM 20 kHz                     |
| AIN1, AIN2 (M2)      | PB10 (D6), PC7 (D9)  | digitální výstupy, směr                  |
| PWMB (M1)            | PB7 (CN7)            | TIM4_CH2, PWM 20 kHz                     |
| BIN1, BIN2 (M1)      | PB0 (A3), PB1 (CN10) | digitální výstupy, směr                  |
| STBY                 | PA10 (D2)            | digitální výstup, povolení budiče        |
| enkodér M1 A, B      | PA8 (D7), PA9 (D8)   | TIM1, režim enkodéru, 16bitový čítač     |
| enkodér M2 A, B      | PA0 (A0), PA1 (A1)   | TIM2, režim enkodéru, 32bitový čítač     |
| servo SG90           | PB4 (D5)             | TIM3_CH1, PWM 50 Hz                      |
| UART pro PC          | PA2, PA3             | USART2 přes ST-LINK (virtuální COM port) |
| tlačítko B1, LED LD2 | PC13, PA5            | vynulování polohy, indikace              |

Piny motoru a enkodéru M2 odpovídají stanici ze cvičení. Motor M1 používá volné piny (TIM1 a kanál B budiče), které se s piny stanice nekryjí.

16bitový čítač TIM1 by přetekl po přibližně 16,6 otáčky (32 767 pulzů). Proto je na TIM1 kloub 1, který má omezený rozsah. Kloub 2 je na 32bitovém TIM2.

**Napájení a ochrany:**
- **Motory:** síťový zdroj 12 V / 3 A.
  - Střída je omezena na 0,6. Proud jednoho motoru při zastavení (nejhorší případ) je pak přibližně $0{,}6 \cdot 12\ \text{V} / 7{,}2\ \Omega = 1{,}0$ A, kde 7,2 Ω je odpor vinutí 6,7 Ω a budiče 0,5 Ω.
  - To je pod trvalým proudem budiče 1,2 A na kanál. Oba motory dohromady odeberou nejvýše přibližně 2 A, tedy méně než 3 A zdroje.
  - Skutečný odběr jsme neměřili.
- **Servo:** napájeno 5 V z Nuclea, tedy z USB počítače.
- **Ochrany:** v jednom přívodu každého motoru je vratná (pravděpodobně tepelná) pojistka na nepájivém poli, hodnota [doplnit]. Dále chrání proudové omezení zdroje, omezení střídy a hlídač zaseknutí motoru. Ochranné diody navíc nemáme.

**Fotografie sestavy** (obr. 6):

![Fotografie sestavy](obrazky/scara_photo.jpg)

*Obr. 6: Sestava robota: stojan s konzolí a motorem M1, rameno 1 s motorem M2, rameno 2 se servem a fixou, budič a Nucleo, pracovní deska.*

**Provedené zkoušky:**
- **Čtení enkodérů a pulzy na otáčku:** 20 otáček výstupní hřídele rukou dalo 1975 a 1976 pulzů na otáčku.
- **Směr otáčení a polarita motorů:** skript identifikace směr kontroluje. Při oživování odhalil prohozené vodiče motoru a chybně připojený vstup BIN2. Obojí jsme opravili.
- **Přetečení 16bitového čítače:** po přibližně 17 otáčkách. Vedlo k přiřazení kloubů k časovačům (viz výše).
- **Identifikace obou motorů s namontovanými rameny** (A5).
- **Najetí na zadaný bod $(x, y)$:** funguje. Podle živé vizualizace robot dojede do správné polohy. Přesnost jsme zatím neměřili.
- **Kreslení úsečky fixou:** čára je trhaná a nepřesná. Příčiny jsou vůle převodovek, volné uložení fixy a pomalá aktualizace žádané hodnoty z PC (A9).
- **Kreslení kružnice fixou:** horší než úsečka, protože klouby během kružnice mění směr otáčení a projeví se vůle převodovek (A6).
- **Servo:** dvě polohy fixy (nahoře, dole) jsme nastavili ručně podle uchycení páčky serva.

**Stav: hotovo** (zapojení obou os, serva a komunikace). **Známé závady:**
- **Vůle převodovek:** zatím neměřená. Vůle 1° v kloubu posune hrot až o 2,6 mm (kloub 2) až 5,2 mm (kloub 1 při natažených ramenech).
- **Uložení fixy:** má vůli.
- **Hlídač zaseknutí:** po zásahu jde motor rozjet jen po restartu běhu modelu.
- **Nulová poloha:** zatím se nastavuje ručně tlačítkem HOME. Najetí na mechanický doraz (homing) je plánováno, viz A10.

## A8. Mechanika a CAD

**Autor:** Hejna R.

- **Konstrukční řešení** (obr. 7):
  - Robot stojí na stojanu přišroubovaném k pracovní desce 500 × 500 × 10 mm. Deska slouží jako pracovní plocha a zároveň brání převrácení a posunutí robota při rychlých pohybech.
  - Na stojanu je konzole. Na ní je shora upevněn motor M1, který přímo (bez řemenu) otáčí nábojem ramene 1.
  - Na konci ramene 1 (150 mm) je motor M2, který přímo pohání rameno 2 (150 mm). Na konci ramene 2 je fixa v kroužku a servo SG90 s páčkou, která fixu zvedá.
  - Motory jsou k dílům přišroubovány přes desky motorů. Do plastových dílů jsou zalisovány závitové vložky M3 a M5.
  - Uložení kloubů: klouby nemají vlastní ložiska, rameno je nasazené přímo na výstupní hřídeli převodovky.
  - Vůle převodovky se kvůli přímému náhonu přenáší přímo na hrot.

![Vizualizace sestavy z Inventoru](obrazky/scara_render.png)

*Obr. 7: CAD model sestavy (Autodesk Inventor).*

- **Návrh dílů:**

| Díl                              | Materiál, výroba | Počet | Odhad hmotnosti |
| -------------------------------- | ---------------- | ----- | --------------- |
| stojan                           | PETG, 3D tisk    | 1     | 860 g           |
| konzole (držák motoru M1)        | PETG, 3D tisk    | 1     | 180 g           |
| rameno 1, rameno 2 (150 mm)      | PETG, 3D tisk    | 2     | 126 g, 111 g    |
| náboje kloubů                    | PETG, 3D tisk    | 2     | 3 g každý       |
| desky motorů                     | PETG, 3D tisk    | 2     | 2 g každá       |
| půlkroužky pro uchopení fixy     | PETG, 3D tisk    | 2     | 1 g dohromady   |
| pracovní deska 500 × 500 × 10 mm | dřevo            | 1     | –               |

  Tištěné díly váží dohromady přibližně 1,3 kg, z toho většinu tvoří stojan. Hmotnost jsme odhadli z objemu dílů v CAD: $m = \rho\, V f$, kde $\rho = 1{,}27$ g/cm³ je hustota PETG a $f = 0{,}5$ efektivní zaplnění (výplň 40 % plus plné stěny a horní a spodní vrstvy). Skutečné zaplnění závisí na počtu stěn, proto hmotnosti berte s nejistotou asi ±20 % ($f = 0{,}4$ až $0{,}6$). Díly jsme nevážili. Stojan a konzole jsou spočítané z původního CAD modelu (před úpravou).

  Stojan a konzole se oproti prvnímu návrhu změnily: upravené spojení obou dílů a otvory pro přišroubování k pracovní desce.
- **Výpočty:**
  - Ramena se pohybují ve vodorovné rovině, takže tíha nevytváří moment v kloubech. Motor překonává jen tření a setrvačnost.
  - **Momenty setrvačnosti** kolem os kloubů jsme spočítali z dílů v CAD (objem, těžiště a setrvačnost každého dílu, Steinerova věta). Motor M2 (0,10 kg, odhad), servo (9 g) a fixa (10 g) jsou započteny jako hmotné body.
    - Rameno 2 i se servem a fixou má hmotnost $m_2 \approx 134$ g a těžiště $c_2 \approx 86$ mm od osy kloubu 2. Kolem osy kloubu 2: $J_2 \approx 1{,}4 \cdot 10^{-3}$ kg·m².
    - Kloub 1 nese rameno 1 s motorem M2 ($3{,}7 \cdot 10^{-3}$ kg·m²) a celé rameno 2, jehož těžiště je od osy kloubu 1 vzdálené $l_1 - c_2$ až $l_1 + c_2$ podle úhlu $\theta_2$. Proto se $J_1$ mění se složením ramen asi 2,5krát: od $4{,}7 \cdot 10^{-3}$ kg·m² (složená ramena, $\theta_2 = \pm 180°$) do $11{,}5 \cdot 10^{-3}$ kg·m² (natažená ramena, $\theta_2 = 0$).
    - Pro efektivní zaplnění 0,4 až 0,6 vychází $J_1$ při natažených ramenech $10{,}0$ až $13{,}1 \cdot 10^{-3}$ kg·m².
  - **Moment potřebný ke zrychlení** podle profilu žádané hodnoty z A6 (bez tření):
    - kloub 1: $M_1 = J_1 A_{max} = 11{,}5 \cdot 10^{-3} \cdot 7{,}2\ \text{rad/s}^2 \approx 0{,}08$ N·m (natažená ramena, $A_{max} = 410$ °/s²);
    - kloub 2: $M_2 = J_2 A_{max} = 1{,}4 \cdot 10^{-3} \cdot 29\ \text{rad/s}^2 \approx 0{,}04$ N·m ($A_{max} = 1670$ °/s²).
  - Změna $J_1$ se složením ramen je důvod, proč pohyb ramene 2 působí na kloub 1 jako porucha (A1). Identifikace v A5 zachytila $J_1$ jen v jedné poloze ramen: časová konstanta motoru kloubu 1 vzrostla z 0,034 s na 0,096 s.
  - Výpočet je ve skriptu `dokumentace/hmotnosti_cad.m`.
  - Rozlišení enkodéru 0,18° odpovídá posunu hrotu 0,5 mm (kloub 2) až 0,9 mm (kloub 1 při natažených ramenech).
  - Vůle 1° odpovídá 2,6 mm až 5,2 mm.
- **Stav výroby:** vyrobeno a sestaveno. Uchycení fixy má vůli a bude se upravovat.
- **Zdrojové soubory:** zatím nejsou součástí repozitáře.

## A9. Firmware, komunikace a vizualizace

**Autor:** Hejna R. (spolupráce Ivakhniuk R.)

- **Architektura programu:**
  - Firmware je kód vygenerovaný ze simulinkového modelu `scara_hw_2m.slx`. Konfiguraci pinů a časovačů určuje projekt STM32CubeMX `cv4.ioc`.
  - Celý model běží v jedné úloze s periodou $T_s = 1$ ms, kterou spouští přerušení časovače:
    - čtení čítačů enkodérů (TIM1, TIM2) a převod na úhel;
    - odhad rychlosti;
    - profil žádané hodnoty;
    - kaskády obou kloubů;
    - ochrany;
    - nastavení střídy (TIM4) a směrových výstupů;
    - šířka impulzu serva (TIM3, 50 Hz).
  - Komunikace s PC běží na pozadí.
- **Komunikace:**
  - Simulink External mode (protokol XCP) po sériové lince USART2 přes ST-LINK, 115 200 Bd.
  - PC mění parametry modelu (žádané úhly `REF`, `REF_2`, poloha fixy, povolení motorů) a deska posílá vybrané signály zpět.
  - Model posílá desítky signálů (28 při měření 25. 11. 2026) a linka je vytížená. Jedna změna parametru proto trvá 0,1 až 1,4 s (změřeno 25. 11. 2026). Při kreslení dráhy se tím mezi dvěma body dráhy hrot posune o několik milimetrů skokem, což je jedna z příčin trhané čáry.
  - Plánujeme zvýšit přenosovou rychlost a omezit počet posílaných signálů.
- **Vizualizace a záznam dat:**
  - **Panel v modelu:** zobrazení úhlů a střídy, grafy, přepínače a tlačítka.
  - **Simulation Data Inspector:** záznam všech běhů; data lze exportovat do MAT nebo CSV.
  - **Živá vizualizace:** okno v MATLABu kreslí robota z jednoduchých tvarů (kvádry, válec) podle naměřených úhlů během jízdy (`zrcadlo_jednoduche_live.m`). Kreslí i stopu hrotu.
  - **3D přehrávání záznamu:** záznam běhu se přehraje v 3D modelu z CAD v Simscape Multibody (`prehraj_beh.m`). Skript zároveň vyhodnotí odchylku hrotu od žádané dráhy.
  - Živá vizualizace přímo s 3D modelem z CAD je připravená (`zrcadlo_live.m`), ale MATLAB při jejím spuštění spolu s External mode padal. Zatím proto používáme zjednodušenou verzi.
- **Skripty v PC:**
  - `jed_na_bod.m`: najetí na bod;
  - `jed_primo.m`, `jed_po_draze.m`: pohyb hrotu po úsečce nebo dráze;
  - `kresli_primku.m`, `kresli_kruznici.m`: úsečka a kružnice se spuštěnou fixou;
  - `pero.m`, `servo_test.m`: ovládání serva;
  - `zmer_motory.m`: automatická identifikace motorů;
  - `scara_fk.m`, `scara_ik.m`: kinematika.
- **Nástroje:**
  - MATLAB a Simulink R2026a s Embedded Coder a podporou pro desky STM32F4;
  - STM32CubeMX (časovače jsou nastavené s ovladači LL);
  - Simscape Multibody;
  - Autodesk Inventor (CAD).
- **Stav: rozpracováno.**
  - Firmware i komunikace fungují pro obě osy a servo.
  - Zbývá:
    - zrychlit komunikaci;
    - homing na mechanický doraz;
    - živá vizualizace s CAD modelem;

## A10. Souhrn stavu, plán a rizika

**Autor:** Ivakhniuk R., Hejna R.

**Souhrn stavu**

| Oblast                                                               | Stav                         | Nejbližší krok                                       |
| -------------------------------------------------------------------- | ---------------------------- | ---------------------------------------------------- |
| Model v Simulinku                                                    | rozpracováno                 | simulace obou ramen s vůlí převodovky                |
| Návrh řízení                                                         | rozpracováno                 | změřit skok 45° na robotu, snížit překmit pod 1 %    |
| Hardware a zapojení                                                  | hotovo                       | homing na doraz                                      |
| Mechanika a CAD                                                      | hotovo, úpravy uchycení fixy | pevné uchycení fixy                                  |
| Firmware, komunikace a vizualizace                                   | rozpracováno                 | rychlejší komunikace, živá vizualizace s CAD modelem |
| Generování dráhy pro kreslení obrazců, kreslení z obrázku (simulace) | rozpracováno                 | dráha obrazce z černobílého obrázku v simulaci       |
| Měření a porovnání se simulací                                       | nezačato                     | odezva na skok a přesnost najetí na body             |
| Dokumentace, prezentace a záložní video                              | rozpracováno                 | část A (do 16. 12.), prezentace a záložní video      |

**Plán do kolokvia** (kolokvium přibližně 15. 1. 2027)

| Termín            | Výsledek na konci dne                                                            | Zodpovědný         |
| ----------------- | -------------------------------------------------------------------------------- | ------------------ |
| 16. 12. 2026      | odevzdaná část A zprávy                                                          | Ivakhniuk R., Hejna R. |
| po 4. 1. 2027     | homing na mechanický doraz, programová kompenzace vůle převodovky                | Ivakhniuk R.           |
|                   | návrh pevného uchycení fixy v CAD                                                | Hejna R.           |
| út 5. 1.          | naměřená odezva obou kloubů na skok 45° a graf porovnání se simulací             | Ivakhniuk R.           |
|                   | vytištěné a namontované nové uchycení fixy                                       | Hejna R.           |
| st 6. 1.          | upravený konec profilu nebo $K_{pos}$, překmit pod 1 % v simulaci i na robotu    | Ivakhniuk R.           |
|                   | převod černobílého obrázku na body dráhy (obrys obrazce)                         | Hejna R.           |
| čt 7. 1.          | změřená přesnost najetí na 5 bodů (mm)                                           | Ivakhniuk R.           |
|                   | dráha z obrázku projetá v simulaci s 3D modelem, kontrola dosahu a limitů kloubů | Hejna R.           |
| pá 8. 1.          | vůle převodovky v simulačním modelu obou ramen                                   | Ivakhniuk R.           |
|                   | rychlejší komunikace: vyšší přenosová rychlost, méně posílaných signálů          | Hejna R.           |
| so 9. – ne 10. 1. | rezerva na zpoždění                                                              | –                  |
| po 11. 1.         | nakreslený čtverec 100 × 100 mm, změřené odchylky rohů (cíl do 3 mm), fotografie | Ivakhniuk R.           |
| út 12. 1.         | podle výsledku kompenzace vůle (najíždění do rohů z jedné strany) a nový čtverec | Ivakhniuk R.           |
|                   | živá vizualizace s CAD modelem                                                   | Hejna R.           |
| st 13. 1.         | obrazec z obrázku nakreslený robotem                                             | Hejna R., Ivakhniuk R. |
|                   | natočené záložní video                                                           | Ivakhniuk R., Hejna R. |
| čt 14. 1.         | vyplněná část B zprávy a hotová prezentace                                       | Ivakhniuk R., Hejna R. |
| pá 15. 1.         | kolokvium (přibližný termín)                                                     | Ivakhniuk R., Hejna R. |

**Rizika**

| Riziko                                                    | Kritérium nastání rizika                                                             | Záložní varianta                                                                                                                                 |
| --------------------------------------------------------- | ------------------------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------ |
| Přesnost kreslení omezená vůlí převodovek a uložením fixy | odchylka rohů čtverce nad 3 mm i po úpravě uchycení fixy a snížení rychlosti (11. 1.) | kompenzace vůle (najíždění do rohů z jedné strany); při neúspěchu zjednodušená varianta D2: pohyb z bodu do bodu s vyhodnocením přesnosti najetí |
| Pomalá komunikace s PC dělá z kreslené čáry lomenou čáru  | posun hrotu mezi dvěma aktualizacemi nad 3 mm i po zrychlení linky                   | pomalejší kreslení, nebo generování dráhy (interpolace bodů) přímo na desce                                                                      |
| Nedostatek času (zkouškové období, Vánoce)                | do 11. 1. není nakreslený čtverec                                                    | vynechat kreslení z obrázku, dokončit základní variantu (body a čtverec)                                                                         |
