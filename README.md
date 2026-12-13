<div align="center">

# 🛡️ SafeDrive-HW — Superviseur Matériel Fail-Safe & Firmware C

**Barrière électronique déterministe contre les courts-circuits de pont en H (*Shoot-Through*), les défaillances isolées de capteurs (TMR 2/3) et le gel logiciel du microcontrôleur (*Watchdog* synchrone)**

[![Firmware: C (ATmega328P)](https://img.shields.io/badge/Firmware-C_(FSM_Temps_R%C3%A9el)-00599C?style=for-the-badge&logo=c&logoColor=white)](./wokwi/sketch.ino)
[![Logique Numérique: Logisim v5.1](https://img.shields.io/badge/Logisim--Evolution-v5.1.0-16A34A?style=for-the-badge)](./logisim/SafeDrive_HW.circ)
[![Simulation Mixte: Wokwi](https://img.shields.io/badge/Simulation_Mixte-Wokwi_(43_Composants)-EA580C?style=for-the-badge)](./wokwi/diagram.json)
[![Test Vectors: 19/19 Passed](https://img.shields.io/badge/Test_Vectors-19%2F19_Passed-10B981?style=for-the-badge)](./logisim/SafeDrive_TestVectors.txt)
[![License: MIT](https://img.shields.io/badge/License-MIT-2563EB?style=for-the-badge)](./LICENSE)

</div>

---

## 1. Résumé Exécutif & Problématique d'Ingénierie

En robotique mobile, mécatronique et commande d'actionneurs critiques, confier la sécurité de l'étage de puissance uniquement à des vérifications logicielles (`if / else` en C) expose le système à **trois modes de défaillance physiques majeurs** :

1. **Court-circuit franc de bras de pont (*H-Bridge Shoot-Through*) :** Si un bug logiciel ou une corruption mémoire active simultanément les consignes Marche Avant (`CMD_FWD = 1`) et Marche Arrière (`CMD_REV = 1`), l'alimentation est court-circuitée directement à travers les transistors MOSFET de puissance, entraînant leur destruction thermique en quelques millisecondes.
2. **Gel du microcontrôleur (*CPU Freeze*) :** Si le programme C entre dans une boucle infinie (`while(1)`) ou subit un blocage d'interruption alors que le moteur tourne, les registres GPIO conservent leur dernier état logique (`1`) et l'actionneur continue à pleine puissance sans aucune supervision.
3. **Défaillance ou bruit sur un capteur d'obstacle :** Un capteur unique perturbé par le bruit électromagnétique (CEM moteur) provoque des arrêts brusques intempestifs, tandis qu'un capteur collé à `0` entraîne une collision frontale.

> [!IMPORTANT]
> **Philosophie de conception `SafeDrive-HW` :** Ne jamais laisser le logiciel seul maître des transistors de puissance. Un **superviseur numérique câblé indépendant** — synthétisé à partir de portes logiques combinatoires (tableaux de Karnaugh), d'un compteur synchrone 2 bits à bascules D et d'un verrou RS — s'intercale physiquement entre les broches du microcontrôleur C et le pont en H. Il réagit en **quelques nanosecondes** et reste opérant même lorsque le CPU est totalement figé.

![Logigramme matériel complet SafeDrive-HW](./docs/images/safedrive_gate_schematic.svg)

---

## 2. Architecture Mixte (Firmware C + Superviseur Logique Câblé)

Le système associe une **commande logicielle haut niveau** (machine à états finis en C, diagnostic série UART et banc d'injection de pannes) à **trois blocs matériels numériques** travaillant en parallèle :

```mermaid
flowchart LR
    subgraph SENSORS ["1. Acquisition Redondante"]
        S1["Capteur S1"]
        S2["Capteur S2"]
        S3["Capteur S3"]
    end

    subgraph MCU ["2. Microcontrôleur (Firmware C)"]
        FSM["Machine à États Finis<br/>IDLE / FWD / REV / SHORT_TEST"]
        HB["Générateur Heartbeat<br/>Impulsion 15 ms / 150 ms"]
        UART["Télémétrie & Diagnostic Croisé<br/>UART 115200 bauds"]
    end

    subgraph HW ["3. Superviseur Matériel Câblé (SafeDrive-HW)"]
        B1["BLOC 1 : Voteur TMR 2/3<br/>& Diagnostic XOR"]
        B2["BLOC 2 : Watchdog Synchrone<br/>Compteur 2-bits (Bascules D) + Latch RS"]
        B3["BLOC 3 : Interlock Karnaugh<br/>Anti-Shoot-Through Pont en H"]
    end

    subgraph POWER ["4. Étage de Puissance"]
        MFWD["MOSFET_FWD (Marche Avant)"]
        MREV["MOSFET_REV (Marche Arrière)"]
        ALM["SYS_ALARM (Alerte Globale)"]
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

## 3. Fonctionnement Détaillé & Synthèse Numérique des 3 Blocs

L'ensemble des tables de vérité, tableaux de Karnaugh en code Gray et équations d'excitation est documenté en détail dans [`docs/CONCEPTION_LOGIQUE_KARNAUGH.md`](./docs/CONCEPTION_LOGIQUE_KARNAUGH.md).

### 3.1 Bloc 1 — Voteur Majoritaire TMR (2-sur-3) & Diagnostic Capteurs

Trois capteurs binaires frontaux $(S_1, S_2, S_3) \in \{0, 1\}^3$ surveillent la présence d'un obstacle (`1` = obstacle détecté) :

* **Décision majoritaire (`OBS_VALID`, notée $O$) :** Un obstacle est validé si et seulement si **au moins 2 capteurs sur 3** sont à l'état `1` (*Triple Modular Redundancy*). Un parasite isolé (`1,0,0` $\rightarrow O=0$) est masqué sans arrêt intempestif, et un capteur cassé à `0` devant un obstacle réel (`1,1,0` $\rightarrow O=1$) n'empêche pas le freinage d'urgence.
* **Détection temps réel de discordance (`SENSOR_FAULT`) :** Compare les capteurs par paires via deux portes `XOR`. Par transitivité de l'égalité ($S_1 = S_2 \land S_2 = S_3 \Rightarrow S_1 = S_3$), le troisième terme $(S_1 \oplus S_3)$ est un terme booléen superflu dont l'élimination économise une porte `XOR` et une porte `OR`.

| $S_1 \backslash S_2 S_3$ | `00` | `01` | `11` | `10` | Équations Booléennes Minimisées |
| :---: | :---: | :---: | :---: | :---: | :--- |
| **`0`** | 0 | 0 | **1** | 0 | **Voteur 2/3 :** $\text{OBS\_VALID} = S_1 S_2 + S_2 S_3 + S_1 S_3$ |
| **`1`** | 0 | **1** | **1** | **1** | **Diagnostic :** $\text{SENSOR\_FAULT} = (S_1 \oplus S_2) + (S_2 \oplus S_3)$ |

---

### 3.2 Bloc 2 — Watchdog Matériel Synchrone (Compteur 2 bits + Verrou RS)

Un circuit purement combinatoire ne possédant pas de mémoire, la détection d'un gel logiciel du microcontrôleur repose sur une architecture séquentielle à **2 Bascules D** et **1 Bascule RS** :

1. **Compteur synchrone modulo 4 (`00` $\rightarrow$ `01` $\rightarrow$ `10` $\rightarrow$ `11`) :** Cadencé par une horloge matérielle externe indépendante `WDT_CLK` (2 Hz sous Wokwi). Tant que le firmware C s'exécute normalement, il émet toutes les `150 ms` une impulsion `HEARTBEAT_MCU = 1` sur le `Reset` des bascules D, maintenant le compteur à `00`.
2. **Détection d'expiration (`TIMEOUT`) :** Si le CPU fige dans une boucle infinie, `HEARTBEAT_MCU` cesse. Au 3e front montant d'horloge, le compteur atteint l'état `11` ($\text{TIMEOUT} = Q_1 \cdot Q_0 = 1$).
3. **Pourquoi la Bascule RS est indispensable :** Au 4e front d'horloge, le compteur binaire repasse naturellement de `11` à `00`. Sans mémorisation, le moteur redémarrerait tout seul un cycle plus tard ! Le signal `TIMEOUT` attaque donc l'entrée `S` (*Set*) d'une **Bascule RS**, qui verrouille définitivement **`WDT_FAULT = 1`** jusqu'à une intervention physique de l'opérateur sur le bouton **`MANUAL_RESET`** (`R = 1`).

| État présent $Q_1 Q_0$ | État suivant $Q_1^+ Q_0^+$ | Excitation $D_1$ | Excitation $D_0$ | Sortie `TIMEOUT` | Synthèse Séquentielle |
| :---: | :---: | :---: | :---: | :---: | :--- |
| `0 0` | `0 1` | 0 | 1 | 0 | $D_0 = \overline{Q_0}$ |
| `0 1` | `1 0` | 1 | 0 | 0 | $D_1 = Q_1 \oplus Q_0$ |
| `1 0` | `1 1` | 1 | 1 | 0 | $\text{TIMEOUT} = Q_1 \cdot Q_0 \rightarrow S_{\text{Latch}}$ |
| `1 1` | `0 0` | 0 | 0 | **1** | $\text{DFF\_RST} = \text{HEARTBEAT} + \text{MANUAL\_RESET}$ |

![Chronogramme du Watchdog Matériel](./docs/images/safedrive_timing_watchdog.svg)

---

### 3.3 Bloc 3 — Verrouillage Pont en H Anti-Court-Circuit (Karnaugh à 4 Variables)

Le bloc d'interlock filtre les demandes logicielles Marche Avant ($F$ = `CMD_FWD`) et Marche Arrière ($R$ = `CMD_REV`) en fonction de l'obstacle validé ($O$ = `OBS_VALID`) et de l'état du Watchdog ($W$ = `WDT_FAULT`) :

* **Marche Avant (`MOSFET_FWD`) :** Autorisée pour un unique minterme sur 16 $(F=1, R=0, O=0, W=0)$ :
  $$\text{MOSFET\_FWD} = F \cdot \overline{R} \cdot \overline{O} \cdot \overline{W}$$
* **Marche Arrière (`MOSFET_REV`) avec manœuvre de dégagement :** Lorsqu'un obstacle frontal bloque le robot ($O = 1$), la marche arrière doit **rester autorisée** pour permettre au robot de reculer et se dégager. Dans le tableau de Karnaugh de `MOSFET_REV`, les mintermes $(FR=01, OW=00)$ et $(FR=01, OW=10)$ se regroupent par **adjacence torique** (colonnes extrêmes), éliminant la variable $O$ tout en économisant une porte logique :
  $$\text{MOSFET\_REV} = \overline{F} \cdot R \cdot \overline{W}$$
* **Alarme Système Globale (`SYS_ALARM`) :** S'active dès qu'une tentative de court-circuit logiciel ($F \cdot R$), un crash CPU ($W$) ou une panne capteur est détectée :
  $$\text{SYS\_ALARM} = (F \cdot R) + W + \text{SENSOR\_FAULT}$$

#### Preuve Algébrique d'Invariance (*Zéro Shoot-Through*)

$$\text{MOSFET\_FWD} \cdot \text{MOSFET\_REV} = \left(F \cdot \overline{R} \cdot \overline{O} \cdot \overline{W}\right) \cdot \left(\overline{F} \cdot R \cdot \overline{W}\right) = \underbrace{(F \cdot \overline{F})}_{0} \cdot \underbrace{(R \cdot \overline{R})}_{0} \cdot \overline{O} \cdot \overline{W} \equiv 0 \quad \forall (F, R, O, W) \in \{0, 1\}^4$$

La conduction simultanée des deux branches du pont en H est **mathématiquement et physiquement impossible**, quel que soit l'état du code C.

---

## 4. Architecture du Firmware C & Brochage Matériel

Le firmware embarqué [`wokwi/sketch.ino`](./wokwi/sketch.ino) implémente une machine à états finis non-bloquante (`millis()`), génère le signal de vie `HEARTBEAT_MCU`, permet d'**injecter volontairement des pannes logicielles critiques** à l'aide de boutons dédiés, et relit en retour les sorties réelles des portes logiques pour afficher un diagnostic croisé sur le moniteur série (`115200 bauds`).

```mermaid
stateDiagram-v2
    [*] --> STATE_DRIVE_FWD
    STATE_DRIVE_FWD --> STATE_DRIVE_REV : Bouton BLEU (MODE)
    STATE_DRIVE_REV --> STATE_IDLE : Bouton BLEU (MODE)
    STATE_IDLE --> STATE_DRIVE_FWD : Bouton BLEU (MODE)

    STATE_DRIVE_FWD --> STATE_FAULT_SHORT_TEST : Bouton ORANGE (Injection Bug C 1,1)
    STATE_DRIVE_REV --> STATE_FAULT_SHORT_TEST : Bouton ORANGE (Injection Bug C 1,1)
    STATE_IDLE --> STATE_FAULT_SHORT_TEST : Bouton ORANGE (Injection Bug C 1,1)
    STATE_FAULT_SHORT_TEST --> STATE_DRIVE_FWD : Bouton ORANGE (Fin test)

    STATE_DRIVE_FWD --> CPU_FREEZE_WHILE1 : Bouton ROUGE (Injection Crash while(1))
    CPU_FREEZE_WHILE1 --> STATE_IDLE : Bouton VERT (MANUAL_RESET matériel)
```

| Broche Arduino | Signal | Direction | Rôle dans l'architecture mixte |
| :---: | :--- | :---: | :--- |
| `D2, D3, D4` | `S1, S2, S3` | Entrée | Lecture diagnostic des 3 capteurs (câblés en direct sur le Bloc 1 matériel) |
| `D5` | `BTN_MODE` (Bleu) | Entrée | Changement normal de mode : `DRIVE_FWD` $\rightarrow$ `DRIVE_REV` $\rightarrow$ `IDLE` |
| `D6` | `BTN_BUG_SHORT` (Orange) | Entrée | **Injection Panne #1 :** force `CMD_FWD = 1` et `CMD_REV = 1` simultanément |
| `D7` | `BTN_BUG_FREEZE` (Rouge) | Entrée | **Injection Panne #2 :** enferme le CPU dans un `while(1)` sans `HEARTBEAT` |
| `D8` | `MANUAL_RESET` (Vert) | Entrée | Réarmement physique de la bascule RS du Watchdog et retour à `STATE_IDLE` |
| `D9` | `HEARTBEAT_MCU` | Sortie | Impulsion de vie (`15 ms` toutes les `150 ms`) remettant le compteur 2 bits à `00` |
| `D10, D11` | `CMD_FWD, CMD_REV` | Sortie | Consignes logicielles envoyées à l'entrée du Bloc 3 Karnaugh |
| `D12, D13` | `OBS_VALID, SENSOR_FAULT` | Entrée | Relecture par le MCU des sorties matérielles du Bloc 1 (identification du capteur HS) |
| `A0..A3` | `WDT_FAULT, MOSFET_*, ALARM` | Entrée | Relecture par le MCU des décisions réelles prises par le superviseur matériel |

---

## 5. Guide Pratique : Comment Manipuler et Tester le Projet

Vous pouvez reproduire et manipuler l'intégralité du système selon **deux modes complémentaires** : en logique numérique pure sous **Logisim-evolution**, ou en co-simulation C + Portes Logiques sous **Wokwi**.

### Mode A — Manipulation Interactive & Banc de Test sous Logisim-evolution (v5.1+)

1. Ouvrir le fichier [`logisim/SafeDrive_HW.circ`](./logisim/SafeDrive_HW.circ) dans **Logisim-evolution**.
2. Sélectionner l'outil **Main (`Poke Tool`)** en haut à gauche pour basculer les entrées entre `0` (vert foncé) et `1` (vert clair), puis réaliser les **4 expériences suivantes** :

| Scénario à tester | Manipulation à la souris (`Poke Tool`) | Réaction matérielle observée en sortie |
| :--- | :--- | :--- |
| **1. Marche avant nominale** | Mettre `CMD_FWD = 1`, `CMD_REV = 0` (capteurs à `0`) | `MOSFET_FWD = 1`, `MOSFET_REV = 0`, `SYS_ALARM = 0`. |
| **2. Tolérance aux pannes TMR 2/3 & Dégagement** | • Passer `S1_Capteur1 = 1` seul<br/>• Passer ensuite `S2_Capteur2 = 1`<br/>• Basculer `CMD_FWD = 0, CMD_REV = 1` | • `SENSOR_FAULT = 1` mais `OBS_VALID = 0` : **le moteur continue (`MOSFET_FWD = 1`)**.<br/>• Majorité atteinte (`OBS_VALID = 1`) : **coupure immédiate (`MOSFET_FWD = 0`)**.<br/>• **`MOSFET_REV = 1`** : recul de dégagement autorisé malgré l'obstacle frontal ! |
| **3. Protection Anti-Shoot-Through** | Forcer simultanément **`CMD_FWD = 1` et `CMD_REV = 1`** | **`MOSFET_FWD = 0` et `MOSFET_REV = 0`** + `SYS_ALARM = 1` (court-circuit bloqué). |
| **4. Crash CPU & Verrouillage Watchdog** | Avec `CMD_FWD = 1`, générer **3 fronts montants** sur `WDT_CLK` (`0→1→0`) sans activer `HEARTBEAT_MCU` | `CNT_Q1 Q0` compte `01` $\rightarrow$ `10` $\rightarrow$ `11` : **`WDT_FAULT` se verrouille à `1`** et coupe `MOSFET_FWD = 0` (reste coupé même après retour à `00` jusqu'au clic sur `MANUAL_RESET`). |

#### Exécution automatisée des 19 vecteurs de test séquentiels
* **Depuis l'interface graphique :** Menu **`Simulate` $\rightarrow$ `Test Vector...` $\rightarrow$ `Load Vector`** puis sélectionner [`logisim/SafeDrive_TestVectors.txt`](./logisim/SafeDrive_TestVectors.txt) $\rightarrow$ **`19 Passed, 0 Failed`**.
* **En ligne de commande :**
  ```powershell
  & "C:\Program Files\Logisim-evolution\logisim-evolution.exe" --test-vector main logisim/SafeDrive_TestVectors.txt logisim/SafeDrive_HW.circ
  ```

---

### Mode B — Co-Simulation Temps Réel Firmware C + Portes Logiques sous Wokwi

1. Ouvrir un nouveau projet Arduino Uno sur **[Wokwi Arduino Simulator](https://wokwi.com/projects/new/arduino-uno)**.
2. Copier le code de [`wokwi/sketch.ino`](./wokwi/sketch.ino) dans l'onglet **`sketch.ino`**.
3. Copier la netlist matérielle de [`wokwi/diagram.json`](./wokwi/diagram.json) (Arduino Uno + 43 composants logiques, horloge 2 Hz, LEDs et boutons) dans l'onglet **`diagram.json`**.
4. Cliquer sur **Play (`Start the simulation`)** et interagir avec le banc de test :
   * **Interrupteurs `S1, S2, S3` :** Basculer un seul interrupteur pour voir le moniteur série identifier exactement le capteur discordant tout en maintenant la marche avant, puis basculer un deuxième interrupteur pour observer l'arrêt matériel.
   * **Bouton Bleu (`MODE`) :** Alterner normalement entre `DRIVE_FWD`, `DRIVE_REV` et `IDLE`.
   * **Bouton Orange (`BUG C 1,1`) :** Injecter volontairement le bug logiciel de court-circuit et observer les LEDs moteur s'éteindre (`0, 0`) tandis que `SYS_ALARM` s'allume et que la télémétrie confirme le sauvetage par le Bloc 3.
   * **Bouton Rouge (`CRASH CPU`) :** Figer réellement le microcontrôleur dans un `while(1)` infini ; observer les deux LEDs jaunes du compteur 2 bits compter `01 -> 10 -> 11` en `1,5 s`, verrouiller `WDT_FAULT` en rouge et couper le moteur. Appuyer enfin sur le **Bouton Vert (`MANUAL_RESET`)** pour réarmer le système.

> [!TIP]
> **Exemple de trace UART générée lors de l'injection d'un court-circuit logiciel (Bouton Orange) :**
> ```text
> [INJECTION PANNE #1] Bug C critique : envoi simultane CMD_FWD=1 et CMD_REV=1 !
>  -> Verification de l'Interlock Materiel Karnaugh (doit forcer MOSFET=(0,0))...
> [TELEMETRIE] FSM=BUG_SHORT_CIRCUIT (1,1)! | S=(0,0,0) -> OBS=0 FAULT=0 | WDT=0 | MOSFET_HW=(FWD:0, REV:0) | ALARM=1
>  >> [PROTECTION ACTIVE] Pont en H sauve par les portes Karnaugh (Shoot-Through bloque) !
> ```

---

## 6. Structure du Dépôt

```text
SafeDrive-HW/
├── README.md                                  # Présentation, architecture, synthèse et guide de manipulation
├── LICENSE                                    # Licence Open-Source MIT
├── docs/
│   ├── CONCEPTION_LOGIQUE_KARNAUGH.md         # Tables de vérité, Karnaugh, bascules D/RS et preuve formelle
│   └── images/
│       ├── safedrive_gate_schematic.svg       # Logigramme vectoriel complet des 3 blocs matériels
│       └── safedrive_timing_watchdog.svg      # Chronogramme temps réel du Watchdog et de la bascule RS
├── logisim/
│   ├── SafeDrive_HW.circ                      # Circuit numérique complet simulable (Logisim-evolution v5.1+)
│   └── SafeDrive_TestVectors.txt              # Suite automatisée de 19 vecteurs de test séquentiels
└── wokwi/
    ├── sketch.ino                             # Firmware C embarqué (FSM, Heartbeat, Injection de pannes, UART)
    └── diagram.json                           # Schéma matériel mixte Wokwi (ATmega328P + portes & bascules)
```

---

## 7. Auteur

**Abderrahman Azzik** — Élève-ingénieur en cycle préparatoire intégré à l'**ENSA Berrechid**  
GitHub : [@abderrahman-ai](https://github.com/abderrahman-ai)
