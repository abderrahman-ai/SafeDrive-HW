<div align="center">

# SafeDrive-HW : Superviseur Matériel Fail-Safe & Firmware C

**Protection matérielle déterministe contre les courts-circuits de pont en H (*Shoot-Through*), les défaillances isolées de capteurs (TMR 2/3) et le gel logiciel du microcontrôleur (*Watchdog* synchrone)**

[![Langage C99](https://img.shields.io/badge/Langage-ISO_C99_(AVR_%26_GCC)-00599C?style=for-the-badge&logo=c&logoColor=white)](./src/safedrive.c)
[![Logisim-Evolution](https://img.shields.io/badge/Logisim--Evolution-v5.1.0-15803D?style=for-the-badge)](./logisim/SafeDrive_HW.circ)
[![Wokwi](https://img.shields.io/badge/Co--Simulation-Wokwi-C2410C?style=for-the-badge)](./wokwi/diagram.json)
[![Test Vectors](https://img.shields.io/badge/Test_Vectors-19%2F19_Passed-0F766E?style=for-the-badge)](./logisim/SafeDrive_TestVectors.txt)
[![License: MIT](https://img.shields.io/badge/License-MIT-334155?style=for-the-badge)](./LICENSE)

</div>

---

## 1. Contexte et problématique matérielle

En commande d'actionneurs et robotique mobile, confier la sécurité de l'étage de puissance uniquement à des conditions logicielles (`if / else` en C) laisse le système vulnérable à trois défaillances matérielles classiques :

1. **Court-circuit de bras de pont (*H-Bridge Shoot-Through*) :** Si un bug logiciel active simultanément la Marche Avant (`CMD_FWD = 1`) et la Marche Arrière (`CMD_REV = 1`), l'alimentation est court-circuitée à travers les transistors MOSFET de puissance, qui détruisent l'étage en quelques millisecondes.
2. **Gel du microcontrôleur (*CPU Freeze*) :** Si le programme C reste bloqué dans une boucle infinie (`while(1)`), les registres GPIO conservent leur dernier état logique et le moteur continue de tourner sans contrôle.
3. **Défaut ou bruit sur un capteur d'obstacle :** Un capteur unique perturbé par les parasites du moteur déclenche des arrêts intempestifs, tandis qu'un capteur collé à `0` provoque une collision.

**Principe de `SafeDrive-HW` :** Intercaler physiquement, entre les sorties GPIO du microcontrôleur C et les grilles des MOSFET du pont en H, un **circuit numérique câblé indépendant** (portes combinatoires synthétisées par tableaux de Karnaugh, compteur synchrone 2 bits à bascules D et verrou RS). Ce circuit agit en quelques nanosecondes et coupe l'actionneur même lorsque le processeur est figé.

![Schéma logique complet SafeDrive-HW (Logisim-evolution)](./docs/images/safedrive_gate_schematic.svg)

---

## 2. Architecture système (Firmware C + Superviseur logique)

```mermaid
flowchart LR
    subgraph SENSORS ["Capteurs redondants"]
        S1["S1"]
        S2["S2"]
        S3["S3"]
    end

    subgraph MCU ["Microcontrôleur (Firmware C)"]
        FSM["Machine à états finis<br/>IDLE / FWD / REV / SHORT_TEST"]
        HB["Générateur Heartbeat<br/>15 ms / 150 ms"]
        UART["Diagnostic série UART<br/>115200 bauds"]
    end

    subgraph HW ["Superviseur matériel câblé (SafeDrive-HW)"]
        B1["Bloc 1 : Voteur TMR 2/3<br/>et diagnostic XOR"]
        B2["Bloc 2 : Compteur synchrone 2 bits<br/>(2 bascules D) + verrou RS"]
        B3["Bloc 3 : Interlock Karnaugh<br/>anti-court-circuit"]
    end

    subgraph POWER ["Étage pont en H"]
        MFWD["MOSFET_FWD"]
        MREV["MOSFET_REV"]
        ALM["SYS_ALARM"]
    end

    S1 & S2 & S3 --> B1
    S1 & S2 & S3 -. "Lecture GPIO" .-> UART
    HB -- "HEARTBEAT_MCU" --> B2
    FSM -- "CMD_FWD (F), CMD_REV (R)" --> B3
    B1 -- "OBS_VALID (O)" --> B3
    B1 -- "SENSOR_FAULT" --> ALM
    B2 -- "WDT_FAULT (W)" --> B3
    B2 -- "WDT_FAULT (W)" --> ALM
    B3 --> MFWD & MREV & ALM
    MFWD & MREV & ALM -. "Relecture matérielle" .-> UART
```

---

## 3. Synthèse logique et séquentielle

Le détail complet des tables de vérité, des tableaux de Karnaugh en code Gray et des tables de transition est disponible dans [`docs/CONCEPTION_LOGIQUE_KARNAUGH.md`](./docs/CONCEPTION_LOGIQUE_KARNAUGH.md).

### 3.1 Bloc 1 — Voteur majoritaire TMR (2-sur-3) et diagnostic capteurs

Trois capteurs binaires frontaux $(S_1, S_2, S_3) \in \{0, 1\}^3$ surveillent la présence d'un obstacle (`1` = obstacle détecté) :

* **Validation d'obstacle `OBS_VALID` (notée $O$) :** Vaut `1` si au moins 2 capteurs sur 3 détectent un obstacle. Un bruit isolé (`1,0,0` $\rightarrow O = 0$) est filtré sans arrêt brusque, et un capteur défaillant à `0` devant un obstacle réel (`1,1,0` $\rightarrow O = 1$) n'empêche pas l'arrêt.
  $$O = S_1 S_2 + S_2 S_3 + S_1 S_3$$
* **Détection de capteur discordant `SENSOR_FAULT` (notée $E_{\mathrm{cap}}$) :** Compare les capteurs par paires via deux portes `XOR`. Par transitivité de l'égalité ($S_1 = S_2 \land S_2 = S_3 \Rightarrow S_1 = S_3$), le terme $(S_1 \oplus S_3)$ est redondant ; sa suppression économise une porte `XOR` et une porte `OR` :
  $$E_{\mathrm{cap}} = (S_1 \oplus S_2) + (S_2 \oplus S_3)$$

| $S_1 \backslash S_2 S_3$ | `00` | `01` | `11` | `10` |
| :---: | :---: | :---: | :---: | :---: |
| **`0`** | 0 | 0 | **1** | 0 |
| **`1`** | 0 | **1** | **1** | **1** |

---

### 3.2 Bloc 2 — Watchdog matériel synchrone (compteur 2 bits et bascule RS)

Pour détecter un blocage du programme C, deux bascules D forment un compteur synchrone modulo 4 (`00` $\rightarrow$ `01` $\rightarrow$ `10` $\rightarrow$ `11`) cadencé par l'horloge indépendante `WDT_CLK` :

* En fonctionnement normal, le microcontrôleur émet toutes les `150 ms` une impulsion `HEARTBEAT_MCU` ($H_{\mathrm{MCU}} = 1$) sur l'entrée `Reset` des bascules D, ce qui maintient le compteur à `00`.
* Si le CPU fige, `HEARTBEAT_MCU` reste à `0`. Au 3e front montant de `WDT_CLK`, le compteur atteint `11` et active le signal de dépassement $T_{\mathrm{out}} = Q_1 \cdot Q_0 = 1$.
* Comme un compteur 2 bits repasse naturellement à `00` au front suivant, $T_{\mathrm{out}}$ attaque l'entrée `S` (*Set*) d'une **bascule RS** : la sortie `WDT_FAULT` (notée $W$) reste ainsi verrouillée à `1` jusqu'à une action physique de l'opérateur sur `MANUAL_RESET` ($R_{\mathrm{man}} = 1$).

| État présent $Q_1 Q_0$ | État suivant $Q_1^+ Q_0^+$ | Entrée $D_1$ | Entrée $D_0$ | Sortie $T_{\mathrm{out}}$ | Équations retenues |
| :---: | :---: | :---: | :---: | :---: | :--- |
| `0 0` | `0 1` | 0 | 1 | 0 | $D_0 = \overline{Q_0}$ |
| `0 1` | `1 0` | 1 | 0 | 0 | $D_1 = Q_1 \oplus Q_0$ |
| `1 0` | `1 1` | 1 | 1 | 0 | $T_{\mathrm{out}} = Q_1 \cdot Q_0 \rightarrow S_{\mathrm{RS}}$ |
| `1 1` | `0 0` | 0 | 0 | **1** | $R_{\mathrm{DFF}} = H_{\mathrm{MCU}} + R_{\mathrm{man}}$ |

![Chronogramme du Watchdog matériel et de la bascule RS](./docs/images/safedrive_timing_watchdog.svg)

---

### 3.3 Bloc 3 — Verrouillage du pont en H (tableaux de Karnaugh à 4 variables)

À partir des consignes Marche Avant ($F$ = `CMD_FWD`) et Marche Arrière ($R$ = `CMD_REV`), de l'obstacle validé ($O$ = `OBS_VALID`) et de l'état du Watchdog ($W$ = `WDT_FAULT`), la synthèse de Karnaugh donne les commandes autorisées `MOSFET_FWD` ($M_{\mathrm{FWD}}$), `MOSFET_REV` ($M_{\mathrm{REV}}$) et `SYS_ALARM` ($A_{\mathrm{sys}}$) :

* **Marche Avant sécurisée (`MOSFET_FWD`) :** Un seul minterme actif sur 16 $(F=1, R=0, O=0, W=0)$ :
  $$M_{\mathrm{FWD}} = F \cdot \overline{R} \cdot \overline{O} \cdot \overline{W}$$
* **Marche Arrière avec dégagement autorisé (`MOSFET_REV`) :** Lorsqu'un obstacle frontal bloque le robot ($O = 1$), le recul reste autorisé pour dégager l'actionneur. Le regroupement par adjacence des colonnes `00` et `10` sur la ligne $FR = 01$ élimine la variable $O$ :
  $$M_{\mathrm{REV}} = \overline{F} \cdot R \cdot \overline{W}$$
* **Alarme matérielle globale (`SYS_ALARM`) :**
  $$A_{\mathrm{sys}} = (F \cdot R) + W + E_{\mathrm{cap}}$$

#### Preuve algébrique d'absence de court-circuit (*Zero Shoot-Through*)

$$M_{\mathrm{FWD}} \cdot M_{\mathrm{REV}} = \left(F \cdot \overline{R} \cdot \overline{O} \cdot \overline{W}\right) \cdot \left(\overline{F} \cdot R \cdot \overline{W}\right) = \underbrace{(F \cdot \overline{F})}_{0} \cdot \underbrace{(R \cdot \overline{R})}_{0} \cdot \overline{O} \cdot \overline{W} \equiv 0 \quad \forall (F, R, O, W) \in \{0, 1\}^4$$

La conduction simultanée des deux branches du pont en H est impossible, indépendamment de tout bug dans le programme C.

---

## 4. Implémentation 100 % Langage C (ISO C99) et brochage matériel

L'ensemble de la couche logicielle est écrit exclusivement en **C standard (ISO C99)**, sans aucune dépendance C++ ni bibliothèque `Arduino.h` :

* **Modèle numérique portable et banc de test ([`src/safedrive.h`](./src/safedrive.h), [`src/safedrive.c`](./src/safedrive.c), [`src/testbench.c`](./src/testbench.c)) :** Implémente en C99 la machine à états finis du contrôleur ainsi que le modèle bit-à-bit et synchrone des trois blocs matériels, vérifié sur PC avec `gcc -std=c99 -Wall -Wextra -Werror -pedantic`.
* **Firmware embarqué bare-metal AVR ([`wokwi/firmware.c`](./wokwi/firmware.c)) :** Point d'entrée standard `int main(void)` accédant directement aux registres matériels de l'ATmega328P (`DDRx / PORTx / PINx`), cadencé par l'interruption `TIMER0_COMPA_vect` à `1 kHz` et transmettant la télémétrie sur le registre `UDR0` (`115200 bauds`) via `vsnprintf` (`<stdio.h>`).

```mermaid
stateDiagram-v2
    [*] --> STATE_DRIVE_FWD
    STATE_DRIVE_FWD --> STATE_DRIVE_REV : Bouton MODE (Bleu)
    STATE_DRIVE_REV --> STATE_IDLE : Bouton MODE (Bleu)
    STATE_IDLE --> STATE_DRIVE_FWD : Bouton MODE (Bleu)

    STATE_DRIVE_FWD --> STATE_FAULT_SHORT_TEST : Bouton BUG C 1,1 (Orange)
    STATE_DRIVE_REV --> STATE_FAULT_SHORT_TEST : Bouton BUG C 1,1 (Orange)
    STATE_IDLE --> STATE_FAULT_SHORT_TEST : Bouton BUG C 1,1 (Orange)
    STATE_FAULT_SHORT_TEST --> STATE_DRIVE_FWD : Bouton BUG C 1,1 (Fin test)

    STATE_DRIVE_FWD --> CPU_FREEZE_LOOP : Bouton CRASH CPU while(1) (Rouge)
    CPU_FREEZE_LOOP --> STATE_IDLE : Bouton MANUAL_RESET (Vert)
```

| Broche ATmega328P | Registre AVR | Signal | Direction | Fonction |
| :---: | :---: | :--- | :---: | :--- |
| `D2, D3, D4` | `PD2..PD4` | `S1, S2, S3` | Entrée | Lecture diagnostic des 3 capteurs (câblés en parallèle sur le Bloc 1) |
| `D5` | `PD5` | `BTN_MODE` (Bleu) | Entrée | Cycle de fonctionnement normal : `DRIVE_FWD` $\rightarrow$ `DRIVE_REV` $\rightarrow$ `IDLE` |
| `D6` | `PD6` | `BTN_BUG_SHORT` (Orange) | Entrée | Injection de faute #1 : envoi simultané `CMD_FWD = 1` et `CMD_REV = 1` |
| `D7` | `PD7` | `BTN_BUG_FREEZE` (Rouge) | Entrée | Injection de faute #2 : blocage du CPU dans `while(1)` sans `HEARTBEAT` |
| `D8` | `PB0` | `MANUAL_RESET` (Vert) | Entrée | Réarmement physique de la bascule RS du Watchdog et retour à `STATE_IDLE` |
| `D9` | `PB1` | `HEARTBEAT_MCU` | Sortie | Impulsion de vie (`15 ms` toutes les `150 ms`) vers le `Reset` du compteur 2 bits |
| `D10, D11` | `PB2, PB3` | `CMD_FWD, CMD_REV` | Sortie | Consignes logicielles envoyées au Bloc 3 |
| `D12, D13` | `PB4, PB5` | `OBS_VALID, SENSOR_FAULT` | Entrée | Relecture des sorties matérielles du Bloc 1 (identification du capteur en défaut) |
| `A0..A3` | `PC0..PC3` | `WDT_FAULT, MOSFET_*, ALARM` | Entrée | Relecture de l'état réel des sorties du superviseur matériel |

---

## 5. Procédure de manipulation et de test

### 5.1 Exécution du banc de test en C99 sur PC (`gcc`)

Compiler et exécuter le modèle numérique de référence et ses 19 vecteurs séquentiels avec n'importe quel compilateur C standard :

```powershell
gcc -std=c99 -Wall -Wextra -Werror -pedantic src/safedrive.c src/testbench.c -o safedrive_test
./safedrive_test
# Resultat : Passed = 19 / 19, Failed = 0 (Invariant Shoot-Through : VERIFIE)
```

### 5.2 Simulation logique et vecteurs de test (Logisim-evolution v5.1+)

1. Ouvrir [`logisim/SafeDrive_HW.circ`](./logisim/SafeDrive_HW.circ) dans **Logisim-evolution**.
2. Activer l'outil **Main (`Poke Tool`)** en haut à gauche pour modifier l'état des broches d'entrée :

| Essai | Manipulation dans Logisim (`Poke Tool`) | Résultat attendu en sortie |
| :--- | :--- | :--- |
| **1. Marche normale** | `CMD_FWD = 1`, `CMD_REV = 0`, capteurs à `0` | `MOSFET_FWD = 1`, `MOSFET_REV = 0`, `SYS_ALARM = 0`. |
| **2. Voteur TMR 2/3 et recul** | • Passer `S1_Capteur1 = 1` seul<br/>• Ajouter `S2_Capteur2 = 1`<br/>• Passer `CMD_FWD = 0, CMD_REV = 1` | • `SENSOR_FAULT = 1`, `OBS_VALID = 0` : `MOSFET_FWD` reste à `1`.<br/>• `OBS_VALID = 1` : coupure immédiate `MOSFET_FWD = 0`.<br/>• `MOSFET_REV = 1` : recul de dégagement autorisé. |
| **3. Anti-court-circuit** | Forcer `CMD_FWD = 1` et `CMD_REV = 1` | `MOSFET_FWD = 0`, `MOSFET_REV = 0` et `SYS_ALARM = 1`. |
| **4. Expiration Watchdog** | Avec `CMD_FWD = 1`, appliquer 3 fronts montants sur `WDT_CLK` (`0→1→0`) sans `HEARTBEAT_MCU` | `CNT_Q1 Q0` compte `01` $\rightarrow$ `10` $\rightarrow$ `11`, verrouille `WDT_FAULT = 1` et coupe `MOSFET_FWD = 0` jusqu'à `MANUAL_RESET = 1`. |

3. **Lancer le banc de vérification automatique (19 vecteurs séquentiels) :**
   * Interface graphique : **`Simulate` $\rightarrow$ `Test Vector...` $\rightarrow$ `Load Vector`** puis charger [`logisim/SafeDrive_TestVectors.txt`](./logisim/SafeDrive_TestVectors.txt) (`Passed: 19, Failed: 0`).
   * Ligne de commande :
     ```powershell
     & "C:\Program Files\Logisim-evolution\logisim-evolution.exe" --test-vector main logisim/SafeDrive_TestVectors.txt logisim/SafeDrive_HW.circ
     ```

### 5.3 Co-simulation Firmware C99 + Portes logiques (Wokwi)

1. Créer un projet Arduino Uno sur [Wokwi](https://wokwi.com/projects/new/arduino-uno).
2. Vider l'onglet par défaut `sketch.ino` (0 ligne), créer un nouvel onglet nommé **`firmware.c`** (compilation stricte via `avr-gcc` en mode C) et y coller [`wokwi/firmware.c`](./wokwi/firmware.c).
3. Coller [`wokwi/diagram.json`](./wokwi/diagram.json) dans l'onglet `diagram.json`.
3. Lancer la simulation :
   * Basculer les interrupteurs **`S1..S3`** pour tester le masquage d'un défaut isolé puis l'arrêt sur majorité 2/3.
   * Appuyer sur le **bouton Orange** pour injecter la commande `(1, 1)` en C et vérifier le blocage du court-circuit sur les LEDs et le moniteur série.
   * Appuyer sur le **bouton Rouge** pour figer le programme dans `while(1)`, observer le comptage `01 -> 10 -> 11` (horloge 2 Hz) et la coupure par la bascule RS, puis réarmer avec le **bouton Vert (`MANUAL_RESET`)**.

```text
[INJECTION PANNE #1] Bug C critique : envoi simultane CMD_FWD=1 et CMD_REV=1 !
 -> Verification de l'Interlock Materiel Karnaugh (doit forcer MOSFET=(0,0))...
[TELEMETRIE] FSM=BUG_SHORT_CIRCUIT (1,1)! | S=(0,0,0) -> OBS=0 FAULT=0 | WDT=0 | MOSFET_HW=(FWD:0, REV:0) | ALARM=1
 >> [PROTECTION ACTIVE] Pont en H sauve par les portes Karnaugh (Shoot-Through bloque) !
```

---

## 6. Arborescence du dépôt

```text
SafeDrive-HW/
├── README.md                                  # Présentation, synthèse logique et guide de test
├── LICENSE                                    # Licence MIT
├── src/
│   ├── safedrive.h                            # Types et prototypes ISO C99 (FSM + modèle matériel)
│   ├── safedrive.c                            # Implémentation C99 des équations Karnaugh et bascules D/RS
│   └── testbench.c                            # Banc de vérification unitaire C99 (19 vecteurs séquentiels)
├── docs/
│   ├── CONCEPTION_LOGIQUE_KARNAUGH.md         # Tables de vérité, Karnaugh, bascules D/RS et preuve formelle
│   └── images/
│       ├── safedrive_gate_schematic.svg       # Schéma logique extrait de SafeDrive_HW.circ (ANSI/IEEE)
│       └── safedrive_timing_watchdog.svg      # Chronogramme logique du Watchdog et du verrouillage RS
├── logisim/
│   ├── SafeDrive_HW.circ                      # Circuit simulable sous Logisim-evolution v5.1+
│   └── SafeDrive_TestVectors.txt              # 19 vecteurs de test séquentiels automatisés
└── wokwi/
    ├── firmware.c                             # Firmware embarqué 100% C (AVR ATmega328P, registres & UART)
    └── diagram.json                           # Schéma mixte ATmega328P + 43 composants logiques/E-S
```

---

## Auteur

**Abderrahman Azzik** : Élève-ingénieur à l'ENSA Berrechid  
GitHub : [github.com/abderrahman-ai](https://github.com/abderrahman-ai)
